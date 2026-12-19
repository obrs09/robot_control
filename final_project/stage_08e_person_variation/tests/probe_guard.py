"""Exercise the unmodified 8E follower against one physical obstacle, without a viewer."""
import json
import math
import os
import signal
import subprocess
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from lighting_evaluation.processes import atomic_json
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_person_variation.people import STAGE
from lighting_person_variation.scoring import frozen_inputs
from run_matrix import TransferTrial


def gazebo(action, request_type, request):
    result = subprocess.run(['ign','service','-s','/world/orbit_room/'+action,
        '--reqtype','ignition.msgs.'+request_type,'--reptype','ignition.msgs.Boolean',
        '--timeout','4000','--req',request],capture_output=True,text=True,timeout=7)
    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError(f'{action}: {result.stdout} {result.stderr}')


def probe(trial):
    n = trial.node
    nav = []
    qos = QoSProfile(depth=30,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def guard(m):
        stamp = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
        nav.append(dict(t=stamp,state=m.state,reason=m.reason,latched=m.stop_latched,
                        requested=m.requested_linear_mps,output=m.output_linear_mps,
                        output_yaw=m.output_angular_rps,scale=m.speed_scale,clearance=m.clearance_m))
    n.create_subscription(ObstacleStatus,'/navigation/status',guard,qos)
    reset = n.create_client(Trigger,'/navigation/reset_stop')
    def call(client):
        trial.wait(client.service_is_ready,10,'service available')
        fut=client.call_async(Trigger.Request())
        trial.wait(fut.done,8,'service response')
        return fut.result()

    def status():
        return dict(guard=nav[-1],follower=n.status['phase'],camera_tracking=n.aim.valid,
                    camera_reason=n.aim.reason,lamp_tracking=n.lamp.valid,lamp_reason=n.lamp.reason,
                    latest_depth_valid=n.rgbd[max(n.rgbd)]['valid'])

    trial.start_simulation()
    trial.wait(lambda:nav and nav[-1]['state']=='clear' and n.lamp and n.lamp.valid
               and n.fixture.get('phase')=='waiting',25,'clear starting conditions')
    trial.hold(1.)
    start_xy=n.base[max(n.base)][:2,3]
    name='follow_guard_probe_box'
    # Slightly off the camera's line of sight, inside the swept footprint and laser plane.
    dims='<geometry><box><size>.16 .14 .52</size></box></geometry>'
    x,y=float(start_xy[0]+1.47),float(start_xy[1]-.20)
    sdf=(f'<sdf version="1.8"><model name="{name}"><static>true</static>'
         f'<pose>{x} {y} .26 0 0 0</pose><link name="body"><collision name="shape">{dims}</collision>'
         f'<visual name="skin">{dims}</visual></link></model></sdf>')
    gazebo('create','EntityFactory','sdf: '+json.dumps(sdf))
    trial.result['box_xy_m']=[x,y]
    trial.check('person_began_walking',call(trial.walk).success)
    trial.wait(lambda:any(s['state']=='slowing' and .005<s['output']<.95*s['requested'] for s in nav),
               55,'physical scan reduces positive follow speed')
    print('LiDAR slowed a moving follower',flush=True)
    trial.result['moving_before_stop']=next(s for s in reversed(nav) if s['state']=='clear' and s['output']>.04)
    trial.result['while_slowing']=status()
    trial.wait(lambda:nav[-1]['latched'] and nav[-1]['reason']=='obstacle_stop',65,'obstacle stop')
    trial.result['first_stop']=next(s for s in nav if s['latched'] and s['reason']=='obstacle_stop')
    trial.hold(.55)
    settled=n.get_clock().now().nanoseconds
    trial.hold(1.)
    trial.result['while_locked']=status()
    track=[p[:2,3] for t,p in sorted(n.base.items()) if t>=settled]
    trial.check('physical_base_stays_still',len(track)>5 and max(math.dist(track[0],p) for p in track)<.01)
    trial.result['held_position_change_m']=max(math.dist(track[0],p) for p in track)
    held=[s for s in nav if s['t']>=settled/1e9]
    trial.check('latched_zero_output',len(held)>3 and all(s['latched'] and s['output']==s['output_yaw']==0. for s in held))
    trial.result['valid_depth_frames_while_held']=sum(o['valid'] for t,o in n.rgbd.items() if t>=settled)
    trial.result['reset_while_blocked']=call(reset).success
    trial.check('obstruction_prevents_reset',not trial.result['reset_while_blocked'])
    gazebo('set_pose','Pose',f'name: "{name}" position: {{x: 4.0 y: -2.3 z: .26}} orientation: {{w: 1}}')
    trial.hold(1.1)
    trial.result['after_removing_obstacle']=status()
    trial.check('clearing_path_leaves_stop_latched',nav[-1]['latched'])
    trial.check('explicit_reset_succeeds',call(reset).success)
    trial.wait(lambda:nav[-1]['state']=='clear' and nav[-1]['output']>.05 and n.status.get('ready')
               and n.lamp.valid and n.aim.valid,25,'follow and aim resume')
    trial.result['after_reset']=status()
    trial.result['nav2_servers']=sorted(set(n.get_node_names()) & {'planner_server','controller_server','bt_navigator'})
    trial.result['follower_services']=[name for name,_ in n.get_service_names_and_types_by_node('rgbd_person_follower','/')
                                       if name.startswith('/person/')]
    trial.check('follow_mode',set(trial.result['follower_services'])=={'/person/start_follow','/person/stop_follow'}
                and n.status['orbit_center'] is None and not trial.result['nav2_servers'])
    print('Stop, blocked reset, clearing and explicit reset observed',flush=True)


if __name__=='__main__':
    os.environ['ROS_LOCALHOST_ONLY']='1'
    os.environ['ROS_DOMAIN_ID']='98'
    os.environ['IGN_PARTITION']='lighting_8e_guard_'+uuid.uuid4().hex
    os.environ['LIBGL_ALWAYS_SOFTWARE']='1'
    out=STAGE/'artifacts/guard_probe'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    out.mkdir(parents=True)
    print(out,flush=True)
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    rclpy.init(args=[])
    trial=TransferTrial(out,'straight','reference',frozen_inputs())
    try:
        try:
            probe(trial)
        finally:
            trial.close()
        trial.result['success']=True
    except BaseException as exc:
        trial.result['error']=str(exc) or type(exc).__name__
        raise
    finally:
        atomic_json(out/'result.json',trial.result)
        if rclpy.ok(): rclpy.shutdown()
