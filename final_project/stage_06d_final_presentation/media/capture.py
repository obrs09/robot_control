"""Record Fortress sensor pixels and ROS feedback in isolated, GUI-free servers."""
import argparse
import json
import math
import os
from pathlib import Path
import pty
import shutil
import signal
import subprocess
import tempfile
import time
import uuid

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String
from lifecycle_msgs.srv import GetState
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from lighting_aim_interfaces.msg import AimStatus
from lighting_aim_interfaces.srv import MoveLift
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_orbit_interfaces.srv import RunOrbit
from lighting_tracking_interfaces.msg import TargetEstimate, TagDetectionArray
from lighting_evaluation.processes import cleanup, tree_refs

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
STAGES = {
    '01': ('environment_setup', 'lighting_setup_test'),
    '02': ('stage_02_robot_control', 'stage2'),
    '03': ('stage_03_target_tracking', 'stage3'),
    '04A': ('stage_04_orbit_and_aim', 'stage4'),
    '04B': ('stage_04_orbit_and_aim', 'stage4'),
    '05A': ('stage_05_navigation', 'stage5'),
    '05B': ('stage_05b_nav2', 'stage5b'),
    '06B': ('stage_06b_illumination', 'stage5b'),
}
# Eye, look-at point, and horizontal field of view of observation-only cameras.
CAMERAS = {
    '02': ((1.8,-2.0,1.28),(.17,.03,.73),.88),
    '04A': ((-.56,-3.,1.54),(1.04,.18,.86),1.12),
    '04B': ((-.65,-3.80,2.95),(1.35,-.06,.62),1.02),
    '05A': ((-.60,-3.05,2.10),(1.12,-.14,.75),1.12),
    '05B': ((-1.95,-4.20,3.95),(1.36,-1.11,.48),.90),
    '06B': ((-.55,-3.15,1.92),(1.13,-.52,.81),1.16),
}


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def fields(msg, names):
    return {name: getattr(msg,name) for name in names.split()}


class Recording(Node):
    def __init__(self, stage, directory):
        super().__init__('gif_observer')
        self.stage, self.out = stage, directory
        self.package, self.world = STAGES[stage]
        self.log = (directory/'simulation.log').open('w')
        self.frames, self.events, self.processes, self.tty_fds = [], [], [], []
        self.writers = {}
        self.segment, self.sim, self.last_frame = None, 0., -1.
        self.debug, self.debug_time = None, -1.
        self.observer_pose = None
        self.target = self.orbit = self.nav = self.aim = None
        self.beam = {}
        self.odom = self.joints = self.detections = None
        self.clock_count = self.primary_count = 0
        self.chatter = ''
        self.primary = {'01':'/test_camera', '03':'/tags/debug_image'}.get(stage,'/gif/observer')
        self.create_subscription(Image,self.primary,self.on_primary,qos_profile_sensor_data)
        self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
        if stage=='01':
            self.create_subscription(String,'/chatter',lambda m:setattr(self,'chatter',m.data),10)
            return
        self.create_subscription(JointState,'/joint_states',self.on_joints,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/base_controller/odom',self.on_odom,qos_profile_sensor_data)
        self.teleop = self.create_publisher(Twist, '/teleop/cmd_vel', 1)
        retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if stage!='02':
            self.create_subscription(TargetEstimate,'/target/status',self.on_target,retained)
            self.create_subscription(TagDetectionArray,'/tags/detections',self.on_detections,10)
        if stage in ('04A','04B','05A','05B','06B'):
            self.create_subscription(AimStatus,'/aim/status',self.on_aim,retained)
            self.create_subscription(Image,'/tags/debug_image',self.on_debug,qos_profile_sensor_data)
            self.lift_service=self.create_client(MoveLift,'/mast/move_lift')
        if stage in ('04B','05A','05B','06B'):
            self.create_subscription(OrbitStatus,'/orbit/status',self.on_orbit,retained)
            self.orbit_service=self.create_client(RunOrbit,'/orbit/run')
        if stage in ('05A','05B','06B'):
            self.create_subscription(ObstacleStatus,'/navigation/status',self.on_guard,retained)
        if stage=='05B':
            self.localized=False
            self.create_subscription(Bool,'/tag_localization/ready',lambda m:setattr(self,'localized',m.data),retained)
        if stage=='06B':
            self.create_subscription(String,'/lighting/beam_status',self.on_beam,retained)

    def on_clock(self,m):
        self.sim=seconds(m.clock)
        self.clock_count+=1

    def on_joints(self,m):
        self.joints={k:v for k,v in zip(m.name,m.position) if k in ('lift_joint','pan_joint','tilt_joint')}

    def on_odom(self,m):
        p,q=m.pose.pose.position,m.pose.pose.orientation
        self.odom=dict(x=p.x,y=p.y,z=p.z,yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                       v=m.twist.twist.linear.x,w=m.twist.twist.angular.z,t=seconds(m.header.stamp))

    def on_target(self,m):
        self.target=fields(m,'valid reason tag_id range_m bearing_rad reprojection_error_px')
        self.target['t']=seconds(m.header.stamp)

    def on_detections(self,m):
        self.detections={'t':seconds(m.header.stamp),'ids':[d.id for d in m.detections],
                         'corners':[list(d.corners_px) for d in m.detections]}

    def on_aim(self,m):
        self.aim=fields(m,'valid pointing_error_rad mode')

    def on_orbit(self,m):
        self.orbit=fields(m,'state reason active complete success request_id progress_rad front_angle_rad measured_radius_m')

    def on_guard(self,m):
        self.nav=fields(m,'state stop_latched scan_valid motion_permitted clearance_m speed_scale output_linear_mps')
        if not math.isfinite(self.nav['clearance_m']): self.nav['clearance_m']=None

    def on_beam(self,m):
        self.beam=json.loads(m.data)

    @staticmethod
    def bgr(m):
        if m.encoding not in ('bgr8','rgb8'): raise ValueError('Unsupported image encoding '+m.encoding)
        img=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:3*m.width].reshape(m.height,m.width,3)
        return cv2.cvtColor(img,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else img

    def on_debug(self,m):
        self.debug=self.bgr(m).copy()
        self.debug_time=seconds(m.header.stamp)

    def video(self,key,frame):
        if key not in self.writers:
            shape=(frame.shape[1],frame.shape[0])
            writer=cv2.VideoWriter(str(self.out/(key+'.avi')),cv2.VideoWriter_fourcc(*'MJPG'),8.,shape)
            if not writer.isOpened(): raise RuntimeError('Cannot record '+key)
            self.writers[key]=writer
        self.writers[key].write(frame)

    def on_primary(self,m):
        self.primary_count+=1
        stamp=seconds(m.header.stamp)
        if not self.segment or stamp<=self.last_frame+.055: return
        self.last_frame=stamp
        self.video('camera',self.bgr(m))
        debug_ok=self.debug is not None and abs(stamp-self.debug_time)<.36
        if self.stage in ('04A','04B','05A','05B','06B'):
            self.video('tag_view',self.debug if debug_ok else np.zeros((480,640,3),np.uint8))
        self.frames.append(dict(i=len(self.frames),t=stamp,part=self.segment,clock=self.sim,clock_count=self.clock_count,
            chatter=self.chatter,joints=self.joints,odom=self.odom,target=self.target,aim=self.aim,orbit=self.orbit,
            guard=self.nav,beam=self.beam if self.beam.get('valid') else {},detections=self.detections,
            debug_ok=debug_ok,debug_time=self.debug_time if debug_ok else None))

    def wait(self,condition,wall,description):
        deadline=time.monotonic()+wall
        while time.monotonic()<deadline:
            if condition(): return
            if self.processes and self.processes[0].poll() is not None: raise RuntimeError('Simulator exited: '+description)
            rclpy.spin_once(self,timeout_sec=.04)
        raise RuntimeError('Timeout: '+description)

    def hold(self,duration):
        end=self.sim+duration
        self.wait(lambda:self.sim>=end,max(12.,duration*5.),'hold '+str(duration))

    def part(self,key):
        self.segment=key
        self.events.append(dict(t=self.sim,part=key))
        print(self.stage,key,round(self.sim,1),flush=True)

    def spawn(self,args,stdin=subprocess.DEVNULL):
        process=subprocess.Popen(args,stdin=stdin,stdout=self.log,stderr=self.log,start_new_session=True)
        self.processes.append(process)
        return process

    def command(self,args,timeout=30):
        process=self.spawn(args)
        self.wait(lambda:process.poll() is not None,timeout,'command '+str(args[:3]))
        if process.returncode: raise RuntimeError('Command failed: '+str(args))

    def service(self,op,kind,request):
        with tempfile.TemporaryFile(mode='w+') as reply:
            cmd=['ign','service','-s',f'/world/{self.world}/{op}','--reqtype','ignition.msgs.'+kind,
                 '--reptype','ignition.msgs.Boolean','--timeout','5000','--req',request]
            process=subprocess.Popen(cmd,stdout=reply,stderr=self.log,start_new_session=True)
            self.processes.append(process)
            self.wait(lambda:process.poll() is not None,8,'world service '+op)
            reply.seek(0)
            if process.returncode or 'true' not in reply.read(): raise RuntimeError('Gazebo refused '+op)

    def move_prop(self,name,x,y,z):
        self.service('set_pose','Pose',f'name: "{name}" position: {{x: {x} y: {y} z: {z}}} orientation: {{w: 1}}')

    def add_camera(self):
        eye,target,hfov=CAMERAS[self.stage]
        dx,dy,dz=np.subtract(target,eye)
        yaw,pitch=math.atan2(dy,dx),-math.atan2(dz,math.hypot(dx,dy))
        self.observer_pose=dict(eye=eye,pitch=pitch,yaw=yaw,hfov=hfov,width=768,height=512)
        pose=' '.join(map(str,(*eye,0,pitch,yaw)))
        sdf=f'''<sdf version="1.8"><model name="gif_camera"><static>true</static><pose>{pose}</pose>
        <link name="eye"><sensor name="observer" type="camera"><always_on>true</always_on>
        <update_rate>8</update_rate><topic>/gif/observer</topic><camera><horizontal_fov>{hfov}</horizontal_fov>
        <image><width>768</width><height>512</height><format>R8G8B8</format></image>
        <clip><near>0.04</near><far>25</far></clip></camera></sensor></link></model></sdf>'''
        path=self.out/'observer.sdf'; path.write_text(sdf)
        self.service('create','EntityFactory',f'sdf_filename: "{path}" name: "gif_camera"')
        self.bridge(['/gif/observer@sensor_msgs/msg/Image[ignition.msgs.Image'])

    def bridge(self,topics):
        self.spawn(['ros2','run','ros_gz_bridge','parameter_bridge',*topics,'--ros-args','-r','__node:=gif_image_bridge'])

    def start(self):
        if self.stage=='01':
            self.spawn(['ign','gazebo','-s','-r','--render-engine','ogre',str(ROOT/self.package/'smoke_test.sdf')])
            self.bridge(['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock','/test_camera@sensor_msgs/msg/Image[ignition.msgs.Image'])
            self.spawn(['ros2','run','demo_nodes_cpp','talker'])
            self.wait(lambda:self.primary_count>=3 and self.chatter and self.sim>0,80,'clock, camera, talker')
            return
        script='run_orbit_sim.sh' if self.stage=='04B' else 'run_sim.sh'
        self.spawn(['bash',str(ROOT/self.package/'scripts'/script),'gui:=false','rviz:=false'])
        self.wait(lambda:self.joints and self.odom,90,'active controllers')
        if self.stage!='03': self.add_camera()
        self.wait(lambda:self.primary_count>=3,45,'observation camera')
        if self.stage!='02':
            self.wait(lambda:self.target and self.target['valid'],40,'tag acquisition')
        if self.stage in ('04A','04B','05A','05B','06B'):
            self.wait(lambda:self.aim and self.aim['valid'] and self.aim['pointing_error_rad']<.035,40,'settled aiming')
        if self.stage in ('05A','05B','06B'):
            self.wait(lambda:self.nav and self.nav['scan_valid'],30,'lidar')
        if self.stage=='05B':
            self.wait(lambda:self.localized and self.nav['motion_permitted'],70,'localization and obstacle guard')
            for name in ('planner_server','controller_server','behavior_server'):
                client=self.create_client(GetState,'/'+name+'/get_state')
                self.wait(client.service_is_ready,30,name)
                deadline=time.monotonic()+30
                while time.monotonic()<deadline:
                    future=client.call_async(GetState.Request())
                    self.wait(future.done,5,name+' state reply')
                    if future.result().current_state.id==3: break
                    self.hold(.2)
                else: raise RuntimeError(name+' is not active')
                self.destroy_client(client)
        if self.stage=='06B':
            self.wait(lambda:self.beam.get('valid'),30,'valid geometric beam')

    def stage01(self):
        self.part('ready'); self.hold(.6)
        self.part('drop'); self.move_prop('falling_blue_box',0,0,2.); self.hold(1.25)
        self.part('received'); self.hold(.8)

    def key_control(self,master,key,duration):
        start=self.sim
        while self.sim<start+duration:
            os.write(master,key); self.hold(.11)
        os.write(master,b' '); self.hold(.3)

    def stage02(self):
        master,slave=pty.openpty(); self.tty_fds=[master,slave]
        self.spawn(['bash',str(ROOT/self.package/'scripts/run_keyboard.sh')],stdin=slave)
        self.hold(1.)
        self.part('forward'); self.key_control(master,b'w',2.5)
        self.part('turn'); self.key_control(master,b'a',1.45)
        self.part('joints')
        self.command(['ros2','run','lighting_control','joints','--lift','.30','--pan-deg','50','--tilt-deg','24','--duration','3.5'])
        self.hold(.6)
        self.part('home')
        self.command(['ros2','run','lighting_control','joints','--lift','0','--pan-deg','0','--tilt-deg','0','--duration','3.5'])
        os.write(master,b'\x1b'); self.hold(.6)

    def stage03(self):
        self.part('acquire'); self.hold(1.3)
        self.part('offset'); self.move_prop('apriltag_target',2.05,.48,1.12); self.hold(1.8)
        self.part('lost'); self.move_prop('apriltag_target',2.05,2.65,1.12)
        self.wait(lambda:self.target and not self.target['valid'],8,'lost target'); self.hold(.9)
        self.part('recover'); self.move_prop('apriltag_target',3.,0.,1.)
        self.wait(lambda:self.target and self.target['valid'],9,'reacquisition'); self.hold(1.4)

    def ros_call(self,client,request):
        self.wait(client.service_is_ready,35,'ROS service ready')
        future=client.call_async(request)
        self.wait(future.done,7,'ROS service response')
        reply=future.result()
        if not reply.accepted: raise RuntimeError('Request refused: '+reply.message)
        return reply

    def lift(self,height):
        self.ros_call(self.lift_service,MoveLift.Request(lift_m=height,duration_sec=3.5))

    def stage04a(self):
        self.part('track'); self.hold(.8)
        self.part('lift'); self.lift(.30); self.hold(4.2)
        self.part('drive')
        start=self.sim
        while self.sim<start+3.5:
            cmd=Twist(); cmd.linear.x=.15; cmd.angular.z=.15
            self.teleop.publish(cmd); self.hold(.08)
        self.teleop.publish(Twist())
        self.part('lower'); self.lift(.06); self.hold(4.)

    def run_orbit(self):
        self.part('ready'); self.hold(1.5)
        angle=50 if self.stage=='05B' else 20
        request=RunOrbit.Request(start=True,radius_m=2.,speed_mps=.15,angle_rad=math.radians(angle),direction=1)
        accepted=self.ros_call(self.orbit_service,request)
        self.part('move')
        self.wait(lambda:self.orbit and self.orbit['request_id']==accepted.request_id and self.orbit['complete'],200,'finite orbit outcome')
        if self.stage=='05A':
            if not self.nav['stop_latched']: raise RuntimeError('Obstacle stop not observed')
        elif not self.orbit['success']: raise RuntimeError('Orbit failed: '+self.orbit['reason'])
        self.part('stop'); self.hold(1.)

    def stage06b(self):
        for name,right,up in [('center',0.,0.),('right_up',.15,.10),('left_down',-.12,-.08),('restore',.15,.10)]:
            self.part(name)
            self.command(['/usr/bin/python3','-s','-m','lighting_illumination.point_cli','--right',str(right),'--up',str(up)])
            self.hold(1.35)
        self.part('lift'); self.lift(.26); self.hold(4.)

    def run(self):
        self.start()
        {'01':self.stage01,'02':self.stage02,'03':self.stage03,'04A':self.stage04a,
         '04B':self.run_orbit,'05A':self.run_orbit,'05B':self.run_orbit,'06B':self.stage06b}[self.stage]()
        if len(self.frames)<10: raise RuntimeError('Too few recorded frames')
        return dict(stage=self.stage,ros_domain=os.environ['ROS_DOMAIN_ID'],partition=os.environ['IGN_PARTITION'],
                    topic=self.primary,observer=self.observer_pose,headless=True,frames=self.frames,events=self.events)

    def close(self):
        self.segment=None
        for fd in self.tty_fds: os.close(fd)
        for writer in self.writers.values(): writer.release()
        survivors=[]
        for process in reversed(self.processes):
            if process.poll() is None: survivors.extend(cleanup(process,tree_refs(process.pid)))
        self.log.close()
        if survivors: raise RuntimeError('Owned processes did not exit: '+str(survivors))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=STAGES)
    stage=parser.parse_args().stage
    dest=HERE/'recordings'/stage
    if (dest/'record.json').exists():
        print('Using completed camera capture',stage,flush=True); return
    dest.parent.mkdir(parents=True,exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID=str(78+list(STAGES).index(stage)),IGN_PARTITION='lighting_gif_'+uuid.uuid4().hex[:12],
                      CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex>'
                                     '<MaxAutoParticipantIndex>70</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>',
                      LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='4')
    def interrupt(*_): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    rclpy.init(args=[])
    try:
        with tempfile.TemporaryDirectory(prefix='lighting-gif-') as tmp:
            record=Recording(stage,Path(tmp))
            try:
                try: result=record.run()
                finally:
                    record.close(); record.destroy_node()
            except BaseException:
                logs=HERE/'diagnostics'; logs.mkdir(exist_ok=True)
                shutil.copyfile(Path(tmp)/'simulation.log',logs/(stage+'-last-error.log'))
                raise
            result['cleanup_survivors']=[]
            (Path(tmp)/'record.json').write_text(json.dumps(result,allow_nan=False))
            shutil.copytree(tmp,dest)
            print(stage,'saved',len(result['frames']),'camera samples',flush=True)
    finally:
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
