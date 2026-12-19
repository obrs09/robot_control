#!/usr/bin/env python3
"""Run the Lab 7 state machine against headless MuJoCo. No ROS or robot network."""
import argparse
from collections import deque
from dataclasses import dataclass, field
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for directory in ('src/lab7_competition','src/lab6_pick_place','src/lab6_pick_place/scripts','src/lab6_fk/scripts'):
    sys.path.insert(0,str(ROOT/directory))

import mujoco as mj
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from grasp_geometry import Pose, plan_vacuum
from lab7_competition.course import Course, default_course
from lab7_competition.mission import BaseSample, Mission
from lab7_competition.stereo import source_cleared, station_target, table_observations
from lab6_vacuum.stack import can_divert, diversion_tail, stack_layer, unstack_settings
from scene import BIN_FLOOR, BIN_HALF, arm_frame, build_scene, chute_end_in_arm
from tag_odometry import TagOdometry


def ids(model, kind, names):
    return np.array([mj.mj_name2id(model,kind,n) for n in names],dtype=int)


def mask_blind_area(image, K, H, st):
    """Cover fixed volumes around the stack and chute before image processing."""
    base = np.asarray(st['stack_base_m'])
    mouth = np.asarray(st['chute_tcp_m'])
    end = chute_end_in_arm(st)
    points = []
    # The fixed mask covers a whole four-cube stack even when no blocks are present.
    for center,half,z0,z1 in [(base,st['cube_height_m']*.87,base[2]-.005,base[2]+4*st['cube_height_m']+.015),
                               (mouth,.052,mouth[2]-.045,mouth[2]+.025),
                               (end,.052,end[2]-.045,end[2]+.025)]:
        for dx in (-half,half):
            for dy in (-half,half):
                for z in (z0,z1):
                    pixel = K @ (H[:3,:3] @ [center[0]+dx,center[1]+dy,z] + H[:3,3])
                    if pixel[2]>0:
                        points.append(pixel[:2]/pixel[2])
    if len(points)>=3:
        polygon = cv2.convexHull(np.rint(points).astype(np.int32))
        cv2.fillConvexPoly(image,polygon,(211,211,211))


def render_stereo_pair(model, data, renderer, name, arm_frame_world, station_config=None):
    """Return raw BGR views and calibrated cameras in the workstation base frame."""
    origin, rotation = arm_frame_world
    images, cameras = [], []
    for eye in ('L', 'R'):
        camera = model.camera(f'{name}_{eye}').id
        renderer.update_scene(data, camera=camera)
        image = renderer.render()[:, :, ::-1].copy()
        images.append(image)
        height, width = image.shape[:2]
        focal = (height / 2) / math.tan(math.radians(model.cam_fovy[camera] / 2))
        K = np.array([[focal, 0, (width-1)/2], [0, focal, (height-1)/2], [0, 0, 1.]])
        optical_axes = data.cam_xmat[camera].reshape(3, 3) @ np.diag([1., -1., -1.])
        H = np.eye(4)
        H[:3, :3] = optical_axes.T @ rotation.as_matrix()
        H[:3, 3] = optical_axes.T @ (origin - data.cam_xpos[camera])
        if station_config is not None and station_config.get('stage_at_start'):
            mask_blind_area(image,K,H,station_config)
        cameras.append((K, np.zeros(5), np.eye(3), np.column_stack((K, np.zeros(3))), H))
    return images, cameras


@dataclass
class ArmMotion:
    mode: str = 'idle'
    steps: list = field(default_factory=list)
    index: int = 0
    step_name: str = 'idle'
    step_start: float = 0.
    duration: float = 0.
    q_start: object = None
    q_goal: object = None
    held: str = None
    outcome: str = None
    alternate: list = None
    diverted: bool = False


class Simulation:
    def __init__(self,course,seed,fault,debug_dir=None,hidden_tags=(),cpu_vision=False):
        self.course,self.seed,self.fault = course,seed,fault
        self.debug_dir = debug_dir
        self.model=mj.MjModel.from_xml_string(build_scene(course,seed))
        self.data=mj.MjData(self.model)
        self.ik=mj.MjData(self.model)
        self.cpu_vision=cpu_vision
        if course.base_only:
            self.vision = None
        elif cpu_vision:
            from cpu_camera import RayCamera
            self.vision=RayCamera(self.model)
        else:
            self.vision=mj.Renderer(self.model,height=480,width=640)
        self.frames={name:deque(maxlen=4) for name in course.order}
        self.last_camera={name:-10. for name in course.order}
        self.vision_frames=0
        self.max_stereo={name:0 for name in course.order}
        self.cart=self.model.body('cart').id
        self.cart_q=self.model.jnt_qposadr[ids(self.model,mj.mjtObj.mjOBJ_JOINT,[f'cart{i}' for i in range(3)])]
        self.cart_d=self.model.jnt_dofadr[ids(self.model,mj.mjtObj.mjOBJ_JOINT,[f'cart{i}' for i in range(3)])]
        self.cart_u=ids(self.model,mj.mjtObj.mjOBJ_ACTUATOR,[f'v{i}' for i in range(3)])
        self.arms={}
        self.cubes={}
        self.jobs = {} if course.base_only else {name:ArmMotion() for name in course.order}
        self.delivered=set()
        self.eligible=set()
        self.inside_since={}
        self.touches=set()
        self.records=[]
        self.seals=0
        self.releases=0
        self.bin_members=set()
        self.miss_injected=False
        self.motion_log=[]
        self.stage_seals = 0
        self.stage_releases = 0
        self.physical_stacks = {}
        self.unstack_camera_reads = {name:0 for name in course.order}
        self.mobile_sensor = (TagOdometry(course,drop_tags=fault=='no_tags')
                              if course.mobile['localization']=='odom_tags' else None)
        self.hidden_tags = sorted(set(hidden_tags))
        for tag in self.hidden_tags:
            if self.mobile_sensor is None or tag not in self.mobile_sensor.scene_tags:
                raise ValueError(f'Unknown mobile tag frame to hide: {tag}')
            del self.mobile_sensor.scene_tags[tag]
        self.data.qpos[self.cart_q]=course.start
        for name in self.jobs:
            st=course.stations[name]
            joints=ids(self.model,mj.mjtObj.mjOBJ_JOINT,[f'{name}_j{j}' for j in range(6)])
            self.arms[name]={'q':self.model.jnt_qposadr[joints],
                             'u':ids(self.model,mj.mjtObj.mjOBJ_ACTUATOR,[f'{name}_drive{j}' for j in range(6)]),
                             'site':self.model.site(name+'_tcp').id,'frame':arm_frame(st)}
            for i in range(4):
                label=f'{name}_{i}'
                self.cubes[label]=self.model.body(label).id
            self.set_initial_arm(name,st)
        mj.mj_forward(self.model,self.data)
        for _ in range(80):
            mj.mj_step(self.model,self.data)

    @property
    def now(self):
        return float(self.data.time)

    def tcp(self,name,data=None):
        data=self.data if data is None else data
        arm=self.arms[name]
        origin,rot=arm['frame']
        p=rot.inv().apply(data.site_xpos[arm['site']]-origin)
        r=rot.inv()*Rotation.from_matrix(data.site_xmat[arm['site']].reshape(3,3))
        return p,r

    def solve(self,name,xyz,rotation,initial):
        arm=self.arms[name]
        self.ik.qpos[:]=self.data.qpos
        def residual(q):
            self.ik.qpos[arm['q']]=q
            mj.mj_kinematics(self.model,self.ik)
            p,r=self.tcp(name,self.ik)
            return np.r_[(p-xyz)*5,(rotation.inv()*r).as_rotvec()]
        answer=least_squares(residual,initial,xtol=1e-9,gtol=1e-9,ftol=1e-9,max_nfev=80)
        if np.linalg.norm(answer.fun)>.003:
            raise ValueError(f'{name}: unreachable nominal D-H TCP {xyz.round(4)}')
        return answer.x

    def set_initial_arm(self,name,st):
        arm=self.arms[name]
        pose=np.array(st['observation_tcp_m'])
        rot=Rotation.from_euler('xyz',st['tcp_rpy_rad'])
        seeds=[[0,0,.5,0,1,0],[0,.4,1.2,0,-1,0],[0,-.5,-1.,0,1,0]]
        for seed in seeds:
            try:
                q=self.solve(name,pose,rot,seed)
                self.data.qpos[arm['q']]=q
                self.data.ctrl[arm['u']]=q
                return
            except ValueError:
                pass
        raise ValueError('Cannot initialize arm at park position')

    def base(self):
        v=self.data.qvel[self.cart_d]
        stationary = bool(np.linalg.norm(v[:2])<.012 and abs(v[2])<.045)
        pose = self.data.qpos[self.cart_q].copy()
        if self.mobile_sensor:
            return self.mobile_sensor.sample(self.now,pose,stationary)
        return BaseSample(pose,stationary,self.now,odom_pose=pose.copy())

    def drive(self,v,w,enabled):
        yaw=self.data.qpos[self.cart_q[2]]
        self.data.ctrl[self.cart_u]=[v*math.cos(yaw),v*math.sin(yaw),w] if enabled else 0.

    def counter(self):
        return len(self.delivered)

    def stereo_pair(self,name):
        st=self.course.stations[name]
        if name in self.physical_stacks:
            self.unstack_camera_reads[name] += 1
        images, calibrations = render_stereo_pair(
            self.model, self.data, self.vision, name, self.arms[name]['frame'], st)
        points=table_observations(*images,calibrations,st)
        if self.debug_dir and (not self.frames[name] or self.vision_frames%35==0):
            from PIL import Image
            Image.fromarray(np.hstack(images)[:,:,::-1]).save(self.debug_dir/f'eyes_{name}.jpg')
        self.vision_frames+=1
        self.max_stereo[name]=max(self.max_stereo[name],len(points))
        return points

    def source_frames(self,name):
        st = self.course.stations[name]
        if st['target_mode']=='stereo' and self.now-self.last_camera[name]>=.15:
            self.frames[name].append((self.now,self.stereo_pair(name)))
            self.last_camera[name]=self.now
        return self.frames[name]

    def target(self,name,excluded,after):
        return station_target(self.course.stations[name],self.source_frames(name),excluded,after)

    def source_cleared(self,name,source,after):
        return source_cleared(self.course.stations[name],self.source_frames(name),source,after)

    def start_pick(self,name,target,item=None,next_from_stack=False):
        if item is not None and name not in self.physical_stacks:
            # Audit only: the controller takes its target exclusively from its own memory.
            origin,rotation = self.arms[name]['frame']
            bodies = [{'body':key,'center_m':rotation.inv().apply(self.data.xpos[body]-origin).tolist()}
                      for key,body in self.cubes.items() if key.startswith(name+'_')]
            support = np.asarray(self.course.stations[name]['stack_base_m'][:2])
            self.physical_stacks[name] = sorted((b for b in bodies
                if np.linalg.norm(b['center_m'][:2]-support)<.018), key=lambda b:b['center_m'][2])
        return self.start_motion(name,target,self.course.stations[name]['chute_tcp_m'],'load',item,next_from_stack)

    def start_stage(self,name,target,slot):
        dest = stack_layer(self.course.stations[name],slot+1)['release_tcp_m']
        return self.start_motion(name,target,dest,'stage')

    def start_motion(self,name,target,dest,mode,item=None,next_from_stack=False):
        job = self.jobs[name]
        if job.steps or job.held:
            raise RuntimeError(f'{name}: cannot overlap two arm motions')
        st = self.course.stations[name]
        pos,orientation = self.tcp(name)
        settings = {**st,'place_z_mode':'chute_tcp'}
        if item is not None:
            settings = unstack_settings(settings,item)
        elif next_from_stack and not st.get('park_between_drops', True):
            settings['observation_tcp_m'] = []
        tool_orientation = Rotation.from_euler('xyz',st['tcp_rpy_rad'])
        job.steps,_ = plan_vacuum(target,np.array(dest),tool_orientation,settings,
                                  Pose(pos,orientation.as_euler('xyz')),
                                  (np.array(st['workspace_min_m']),np.array(st['workspace_max_m'])))
        job.alternate, job.diverted = None, False
        if mode == 'stage' and st.get('stage_until_docked'):
            job.alternate = diversion_tail(plan_vacuum(target,np.asarray(st['chute_tcp_m']),
                tool_orientation,settings,bounds=(np.asarray(st['workspace_min_m']),np.asarray(st['workspace_max_m'])))[0])
        job.mode,job.index,job.outcome = mode,0,None
        self.enter_step(name)
        return True

    def enter_step(self,name):
        job,arm,st = self.jobs[name],self.arms[name],self.course.stations[name]
        step = job.steps[job.index]
        if job.alternate is not None and can_divert(step.name) and self.mission.loading_lease(name):
            self.motion_log.append(dict(t=round(self.now,3),station=name,mode='load',
                                        step='divert_to_chute',held=job.held,tcp=None))
            job.steps[job.index:] = job.alternate
            step, job.mode, job.alternate, job.diverted = job.steps[job.index], 'load', None, True
        job.step_name,job.step_start = step.name,self.now
        self.motion_log.append(dict(t=round(self.now,3),station=name,mode=job.mode,step=step.name,
                                    held=job.held,tcp=None if step.target is None else step.target.xyz.tolist()))
        if step.target is not None:
            pos,_ = self.tcp(name)
            job.q_start = self.data.qpos[arm['q']].copy()
            job.q_goal = self.solve(name,step.target.xyz,Rotation.from_euler('xyz',step.target.rpy),job.q_start)
            speed = st['descent_speed_mm_s'] if step.name in ('descend_to_cube','at_release') else st['travel_speed_mm_s']
            job.duration = max(.12,float(np.linalg.norm(step.target.xyz-pos))/(.001*speed))
        else:
            job.duration = st['hold_s'] if step.gripper=='hold' else st['gripper_settle_s']
            if step.gripper=='close':
                self.attach(name,job)
            elif step.gripper=='open' and job.held:
                self.data.eq_active[self.model.equality(job.held+'_seal').id]=0
                self.eligible.add(job.held)
                job.held=None
                self.releases+=1
                self.stage_releases+=int(job.mode=='stage')

    def attach(self,station,job):
        if job.mode=='load' and (self.fault=='vacuum_miss' or (self.fault=='miss_once' and not self.miss_injected)):
            self.miss_injected=True
            return
        if job.mode=='stage' and self.fault=='stage_miss' and station==self.course.order[0]:
            return
        tool=self.model.body(station+'_tool').id
        pos=self.data.xpos[tool]
        half = self.course.stations[station]['cube_height_m'] / 2
        for name,body in self.cubes.items():
            if not name.startswith(station+'_') or name in self.delivered:
                continue
            diff=pos-self.data.xpos[body]
            if np.linalg.norm(diff[:2])>min(.012,half) or abs(diff[2]-half)>.009:
                continue
            seal=self.model.equality(name+'_seal').id
            rotation=Rotation.from_matrix(self.data.xmat[tool].reshape(3,3))
            delta=rotation.inv()*Rotation.from_matrix(self.data.xmat[body].reshape(3,3))
            self.model.eq_data[seal,3:6]=rotation.inv().apply(-diff)
            self.model.eq_data[seal,6:10]=delta.as_quat()[[3,0,1,2]]
            self.data.eq_active[seal]=1
            job.held=name
            self.seals+=1
            self.stage_seals+=int(job.mode=='stage')
            return

    def result(self,name):
        return self.jobs[name].outcome

    def cancel(self):
        for name,job in self.jobs.items():
            arm=self.arms[name]
            self.data.ctrl[arm['u']]=self.data.qpos[arm['q']]
            job.steps=[]
            job.step_name='stopped'

    def advance_arm(self,name,job):
        if not job.steps:
            return
        step=job.steps[job.index]
        elapsed=self.now-job.step_start
        if step.target is not None:
            alpha=min(elapsed/job.duration,1.)
            arm=self.arms[name]
            self.data.ctrl[arm['u']]=job.q_start+alpha*(job.q_goal-job.q_start)
            if elapsed>=job.duration:
                pos,rot=self.tcp(name)
                if np.linalg.norm(pos-step.target.xyz)>.003 or (rot.inv()*Rotation.from_euler('xyz',step.target.rpy)).magnitude()>.035:
                    if elapsed>job.duration+3:
                        job.outcome='Simulated arm failed to settle at '+step.name
                        job.steps=[]
                    return
        if elapsed<job.duration:
            return
        job.index+=1
        if job.index==len(job.steps):
            job.steps=[]
            job.step_name='idle'
            job.outcome='diverted' if job.diverted else 'ok'
        else:
            self.enter_step(name)

    def observe_bin(self):
        r=self.data.xmat[self.cart].reshape(3,3)
        origin=self.data.xpos[self.cart]
        inside=set()
        for key in self.eligible:
            local=r.T@(self.data.xpos[self.cubes[key]]-origin)
            if (np.all(np.abs(local[:2])<BIN_HALF-.004) and
                    BIN_FLOOR-.002 < local[2] < BIN_FLOOR+.080):
                inside.add(key)
                self.inside_since.setdefault(key,self.now)
                if self.now-self.inside_since[key]>=.30:
                    self.delivered.add(key)
            else:
                self.inside_since.pop(key,None)
        self.bin_members=inside

    def check_contacts(self):
        for c in self.data.contact[:self.data.ncon]:
            if self.model.geom_bodyid[c.geom1]!=self.cart and self.model.geom_bodyid[c.geom2]!=self.cart:
                continue
            other=c.geom2 if self.model.geom_bodyid[c.geom1]==self.cart else c.geom1
            label=self.model.geom(other).name
            if label and label.startswith('wall'):
                self.touches.add(label)

    def run(self,folder,timeout):
        self.mission = mission = Mission(self.course,self,receipt_mode='sensor')
        mission.start(self.now)
        snapshot,states,stages,stations,cargo,times,vacuums=[],[],[],[],[],[],[]
        arm_steps, arm_held = [], []
        tick=0
        while self.now-mission.start_time<timeout:
            if tick%10==0:
                if not self.course.base_only:
                    self.observe_bin()
                elif self.fault=='estop' and self.now-mission.start_time >= 2.0:
                    mission.abort(self.now,'Injected base E-stop')
                if self.fault=='estop' and any(job.step_name=='lift_cube' for job in self.jobs.values()):
                    mission.abort(self.now,'Injected station E-stop')
                mission.tick(self.now)
            current = self.jobs.get(mission.station)
            detailed = current and current.mode=='load' and current.step_name=='release_cube' and self.now-current.step_start<1.25
            if tick%24==0 or (detailed and tick%4==0) or mission.phase in ('FINISHED','ABORTED'):
                snapshot.append(self.data.qpos.copy())
                states.append(mission.phase)
                stations.append(mission.station or '')
                stages.append(current.step_name if current else 'idle')
                arm_steps.append([job.step_name for job in self.jobs.values()])
                arm_held.append([job.held or '' for job in self.jobs.values()])
                cargo.append(len(self.bin_members))
                vacuums.append((current.held or '') if current and current.mode=='load' else '')
                times.append(self.now)
            if mission.phase in ('FINISHED','ABORTED'):
                break
            if tick%4==0:
                for name, job in self.jobs.items():
                    self.advance_arm(name,job)
            mj.mj_step(self.model,self.data)
            self.check_contacts()
            tick+=1
        else:
            mission.abort(self.now,'Overall simulation timeout')
        finish=mission.phase=='FINISHED'
        received=len(self.bin_members)
        elapsed=self.now-mission.start_time
        measured=next((e['t']-mission.start_time for e in mission.events if e['event']=='crossed_finish_line'),None)
        scored = finish and not self.course.base_only
        result=dict(engine='MuJoCo '+mj.__version__,seed=self.seed,fault=self.fault,base_only=self.course.base_only,
                    stereo_renderer='off' if self.course.base_only else ('cpu_rays' if self.cpu_vision else 'opengl'),
                    status=mission.phase,reason=mission.reason,elapsed_s=round(elapsed,3),
                    dispatched=mission.dispatched,confirmed=mission.received,cargo_at_end=sorted(self.bin_members),
                    seal_count=self.seals,release_count=self.releases,wall_contacts=sorted(self.touches),
                    stage_seals=self.stage_seals,stage_releases=self.stage_releases,
                    staged={name:s.count for name,s in mission.staging.items()},
                    physical_stacks_before_loading=self.physical_stacks,
                    stereo_pairs_after_unstack_start=self.unstack_camera_reads,
                    stack_remaining={name:[i['item_id'] for i in s.layers] for name,s in mission.staging.items()},
                    finish_line_crossed=mission.crossed,penalty_s=(12-received)*30 if scored else None,
                    measured_s=round(measured,3) if finish else None,
                    final_s=round(measured+(12-received)*30,3) if scored else None,
                    stereo_pairs_processed=self.vision_frames,max_objects_seen=self.max_stereo,
                    course_sha256=hashlib.sha256(self.course.snapshot).hexdigest())
        if self.mobile_sensor:
            result['mobile_apriltag'] = self.mobile_sensor.stats()
        if self.hidden_tags:
            result['hidden_mobile_tags'] = self.hidden_tags
        if mission.crossed and self.course.finish_clearance:
            result['final_center_beyond_tape_m'] = round(self.course.finish_progress(self.data.qpos[self.cart_q][:2]),4)
        np.savez_compressed(folder/'trace.npz',qpos=np.array(snapshot,dtype=np.float32),time=times,
                            phase=states,station=stations,step=stages,cargo=cargo,held=vacuums,
                            arm_order=list(self.jobs),arm_step=arm_steps,arm_held=arm_held)
        for fn,value in [('result',result),('events',mission.events),('arm_steps',self.motion_log)]:
            (folder/(fn+'.json')).write_text(json.dumps(value,indent=2),encoding='utf-8')
        (folder/'course.yaml').write_bytes(self.course.snapshot)
        return result


def main():
    a=argparse.ArgumentParser()
    a.add_argument('--config',type=Path,default=default_course(ROOT/'src/lab7_competition/config/course.yaml'))
    a.add_argument('--out',type=Path,default=ROOT/'runs/example')
    a.add_argument('--seed',type=int,default=7)
    a.add_argument('--fault',choices=('none','estop','vacuum_miss','miss_once','stage_miss','no_tags'),default='none')
    a.add_argument('--hide-tag', action='append',default=[],metavar='FRAME', help='make this mobile landmark invisible in simulation')
    a.add_argument('--timeout',type=float,default=900)
    a.add_argument('--debug-images',action='store_true')
    a.add_argument('--cpu-vision',action='store_true',help='render calibrated stereo with CPU rays and no graphics context')
    a.add_argument('--base-only',action='store_true',help='run the mobile route with a timed stop at each dock')
    args=a.parse_args()
    if args.base_only and args.fault not in ('none','estop','no_tags'):
        a.error('A base-only test supports the estop and no_tags faults')
    args.out.mkdir(exist_ok=True,parents=True)
    sim=Simulation(Course(args.config,base_only=args.base_only),args.seed,args.fault,args.out if args.debug_images else None,args.hide_tag,args.cpu_vision)
    try:
        result=sim.run(args.out,args.timeout)
    finally:
        if sim.vision is not None:
            sim.vision.close()
    print(json.dumps(result,indent=2),flush=True)
    expected_cargo = 0 if args.base_only else 12
    return 0 if result['status']=='FINISHED' and len(result['cargo_at_end'])==expected_cargo and not result['wall_contacts'] else 2


if __name__=='__main__':
    raise SystemExit(main())
