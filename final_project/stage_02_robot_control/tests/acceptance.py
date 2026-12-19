"""Integration acceptance against real Gazebo physics, ROS controllers, and terminal input."""
import json
import math
import os
import pty
import signal
import subprocess
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Image
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from controller_manager_msgs.srv import ListControllers

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'artifacts';OUT.mkdir(exist_ok=True)
os.environ.setdefault('ROS_DOMAIN_ID','75')
os.environ['IGN_PARTITION']='lighting_stage2_acceptance_'+str(os.getpid())
processes=[];handles=[];results={'checks':{},'measurements':{}}

def launch(name,args,**kwargs):
    file=open(OUT/(name+'.log'),'w');handles.append(file)
    proc=subprocess.Popen(args,stdout=file,stderr=subprocess.STDOUT,start_new_session=True,**kwargs)
    processes.append(proc);return proc

def stop(proc):
    if proc.poll() is None:
        # ros2 launch forwards SIGINT itself; avoid interrupting children twice.
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def angle(a,b):return math.atan2(math.sin(a-b),math.cos(a-b))

rclpy.init();node=rclpy.create_node('stage2_acceptance')
data={'joints':{},'odom':None,'truth':None,'camera':None,'stop':None,'output':None}
def joints(m):
    data['joints'].update(zip(m.name,m.position))
    for name,velocity in zip(m.name,m.velocity):
        if name=='lift_joint':data['lift_peak_speed']=max(data.get('lift_peak_speed',0),abs(velocity))
def truth(m):
    data['truth_frames']=[t.child_frame_id for t in m.transforms]
    for t in m.transforms:
        if t.child_frame_id=='lighting_robot':data['truth']=t.transform
def assign(key):return lambda m:data.__setitem__(key,m)
node.create_subscription(JointState,'/joint_states',joints,10)
node.create_subscription(Odometry,'/base_controller/odom',assign('odom'),10)
node.create_subscription(TFMessage,'/sim/ground_truth',truth,qos_profile_sensor_data)
node.create_subscription(Image,'/camera/image_raw',assign('camera'),qos_profile_sensor_data)
node.create_subscription(Twist,'/base_controller/cmd_vel_unstamped',assign('output'),10)
node.create_subscription(Bool,'/control/emergency_stopped',lambda m:data.__setitem__('stop',m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
cmd=node.create_publisher(Twist,'/teleop/cmd_vel',1)
emergency=node.create_publisher(Bool,'/emergency_stop',1)
reset=node.create_client(Trigger,'/reset_emergency_stop')
controllers=node.create_client(ListControllers,'/controller_manager/list_controllers')

def pump(seconds,action=None):
    end=time.monotonic()+seconds;next_action=0
    while time.monotonic()<end:
        if action and time.monotonic()>=next_action:action();next_action=time.monotonic()+.05
        rclpy.spin_once(node,timeout_sec=.01)

def until(condition,seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end and not condition():rclpy.spin_once(node,timeout_sec=.05)
    return condition()

def check(name,condition,detail=None):
    results['checks'][name]=bool(condition)
    if detail is not None:results['measurements'][name]=detail
    print(name+': '+('PASS' if condition else 'FAIL')+(' '+str(detail) if detail is not None else ''),flush=True)
    if not condition:raise RuntimeError(name)

def drive(v,w):
    message=Twist();message.linear.x=float(v);message.angular.z=float(w);cmd.publish(message)

def xy():return (data['truth'].translation.x,data['truth'].translation.y)
def dist(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])

def run_joints(name,args,expected=None,expect_success=True):
    proc=launch(name,['ros2','run','lighting_control','joints']+args)
    check(name+'_exited',until(lambda:proc.poll() is not None,20))
    check(name+'_status',(proc.returncode==0)==expect_success,proc.returncode)
    pump(.3)
    if expected:
        errors={j:abs(data['joints'][j]-v) for j,v in expected.items()}
        check(name+'_feedback',all(e<(.02 if j=='lift_joint' else .04) for j,e in errors.items()),errors)

try:
    sim_command=(['bash',str(ROOT/'scripts/run_sim.sh')]
                 if os.environ.get('LIGHTING_ACCEPTANCE_GUI')=='1'
                 else ['ros2','launch','lighting_bringup','stage2.launch.py','gui:=false','rviz:=false'])
    sim=launch('simulation',sim_command)
    check('startup',until(lambda:data['odom'] is not None and data['truth'] is not None and len(data['joints'])>=5 and data['stop'] is not None,60),data.get('truth_frames'))
    check('controller_service',controllers.wait_for_service(timeout_sec=5))
    active={};deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        future=controllers.call_async(ListControllers.Request())
        if until(future.done,3):active={c.name:c.state for c in future.result().controller}
        if all(active.get(c)=='active' for c in ['base_controller','mast_controller','joint_state_broadcaster']):break
        pump(.2)
    check('controllers_active',all(active.get(c)=='active' for c in ['base_controller','mast_controller','joint_state_broadcaster']),active)
    pump(1)
    # Measure controlled operation, after the initial gravity settling and activation.
    data['lift_peak_speed']=0
    check('stable_base_height',.16<data['truth'].translation.z<.3,data['truth'].translation.z)
    check('camera_stream',until(lambda:data['camera'] is not None,10))

    start=xy();heading=yaw(data['truth'].rotation)
    pump(2.5,lambda:drive(.15,0));moved=xy()
    projected=(moved[0]-start[0])*math.cos(heading)+(moved[1]-start[1])*math.sin(heading)
    check('forward_physical_motion',projected>.12,projected)
    pump(1.2)
    check('input_timeout_stops_base',abs(data['odom'].twist.twist.linear.x)<.015,data['odom'].twist.twist.linear.x)
    stop_pos=xy();pump(.5)
    check('stationary_after_timeout',dist(stop_pos,xy())<.02,dist(stop_pos,xy()))

    start_yaw=yaw(data['truth'].rotation);pump(2.0,lambda:drive(0,.5));pump(.8)
    turned=angle(yaw(data['truth'].rotation),start_yaw)
    check('turn_physical_motion',turned>.35,turned)
    start=xy();heading=yaw(data['truth'].rotation);pump(1.8,lambda:drive(-.15,0));pump(.8)
    reverse=(xy()[0]-start[0])*math.cos(heading)+(xy()[1]-start[1])*math.sin(heading)
    check('reverse_physical_motion',reverse<-.1,reverse)

    pump(.9,lambda:drive(9,0))
    check('speed_limit',abs(data['output'].linear.x)<=.25 and abs(data['odom'].twist.twist.linear.x)<.28,{'command':data['output'].linear.x,'measured':data['odom'].twist.twist.linear.x})
    drive(float('nan'),0);pump(.8)
    check('nonfinite_command_stops',data['output'].linear.x==0 and abs(data['odom'].twist.twist.linear.x)<.015)

    # Real terminal input through a pseudo-terminal exercises the keyboard program.
    master,slave=pty.openpty()
    keyboard=launch('keyboard',['ros2','run','lighting_control','keyboard'],stdin=slave)
    os.close(slave);pump(1)
    start=xy();pump(1.6,lambda:os.write(master,b'w'));os.write(master,b' ');pump(.8)
    check('keyboard_drives_and_stops',dist(start,xy())>.08 and abs(data['odom'].twist.twist.linear.x)<.015,dist(start,xy()))
    os.write(master,b'\x1b');check('keyboard_exits',until(lambda:keyboard.poll() is not None,5));os.close(master)

    run_joints('lift',['--lift','0.15'],{'lift_joint':.15})
    run_joints('pan',['--pan-deg','30'],{'pan_joint':math.radians(30)})
    run_joints('tilt',['--tilt-deg','15'],{'tilt_joint':math.radians(15)})
    run_joints('reject_joint_limit',['--lift','9'],expect_success=False)
    check('limits_preserve_pose',abs(data['joints']['lift_joint']-.15)<.02)

    initial_pan=data['joints']['pan_joint']
    moving_mast=launch('mast_during_stop',['ros2','run','lighting_control','joints','--pan-deg','-50','--duration','6'])
    deadline=time.monotonic()+10
    while time.monotonic()<deadline and abs(data['joints']['pan_joint']-initial_pan)<.04 and moving_mast.poll() is None:
        pump(.1,lambda:drive(.15,0))
    check('mast_is_moving_before_stop',moving_mast.poll() is None and abs(data['joints']['pan_joint']-initial_pan)>.03)
    emergency.publish(Bool(data=True));pump(.8,lambda:drive(.15,0))
    check('emergency_latched',data['stop'] is True)
    position=xy();joint_position=data['joints']['pan_joint']
    pump(.7,lambda:drive(.15,0))
    check('emergency_holds_base',dist(position,xy())<.02 and abs(data['odom'].twist.twist.linear.x)<.015,dist(position,xy()))
    check('emergency_holds_mast',abs(data['joints']['pan_joint']-joint_position)<.025,abs(data['joints']['pan_joint']-joint_position))
    check('interrupted_mast_action_exits',until(lambda:moving_mast.poll() is not None,5))
    check('interrupted_mast_action_reports_failure',moving_mast.returncode!=0,moving_mast.returncode)
    run_joints('reject_during_stop',['--tilt-deg','-10'],expect_success=False)
    reset_future=reset.call_async(Trigger.Request());check('reset_service',until(reset_future.done,5) and reset_future.result().success)
    pump(.6);check('reset_does_not_resume_old_command',data['output'].linear.x==0)
    pump(.6,lambda:drive(.1,0));check('fresh_command_after_reset',data['odom'].twist.twist.linear.x>.04)
    drive(0,0);pump(.6)
    run_joints('home',['--lift','0','--pan-deg','0','--tilt-deg','0'],{j:0 for j in ['lift_joint','pan_joint','tilt_joint']})
    run_joints('lift_after_home',['--lift','0.1'],{'lift_joint':.1})
    run_joints('lift_final_home',['--lift','0'],{'lift_joint':0})
    check('lift_measured_speed',data['lift_peak_speed']<=.17,data['lift_peak_speed'])
    results['passed']=True
except Exception as exc:
    results['passed']=False;results['error']=repr(exc);print('FAILED:',exc,flush=True)
finally:
    if rclpy.ok():cmd.publish(Twist())
    for proc in reversed(processes):stop(proc)
    for file in handles:file.close()
    node.destroy_node();rclpy.shutdown()
    (OUT/'acceptance_results.json').write_text(json.dumps(results,indent=2))
raise SystemExit(0 if results.get('passed') else 1)
