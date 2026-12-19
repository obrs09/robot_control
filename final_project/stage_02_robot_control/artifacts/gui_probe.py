"""Bounded GUI responsiveness diagnosis; controls only its own launch process."""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState

root=Path(__file__).resolve().parent
os.environ['ROS_DOMAIN_ID']='79'
os.environ['IGN_PARTITION']='lighting_gui_probe_'+str(os.getpid())
log=open(root/'gui_probe.log','w')
proc=subprocess.Popen(['ros2','launch','lighting_bringup','stage2.launch.py',*sys.argv[1:]],stdout=log,stderr=log,start_new_session=True)
rclpy.init(args=[]);node=rclpy.create_node('gui_runtime_probe')
data={'clock':0.0,'images':0,'joint_messages':0}
def clock(msg):data['clock']=msg.clock.sec+msg.clock.nanosec/1e9
def image(msg):data['images']+=1
def joints(msg):data['joint_messages']+=1
node.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data)
node.create_subscription(Image,'/camera/image_raw',image,qos_profile_sensor_data)
node.create_subscription(JointState,'/joint_states',joints,qos_profile_sensor_data)
samples=[];start=time.monotonic();last=start;previous=dict(data)
try:
    while time.monotonic()-start<180 and proc.poll() is None and not (root/'gui_probe.stop').exists():
        rclpy.spin_once(node,timeout_sec=.1)
        now=time.monotonic()
        if now-last>=10:
            sample={'wall_elapsed':round(now-start,2),'sim_time':round(data['clock'],3),'real_time_factor':round((data['clock']-previous['clock'])/(now-last),3),'camera_hz':round((data['images']-previous['images'])/(now-last),2),'joint_state_hz':round((data['joint_messages']-previous['joint_messages'])/(now-last),2)}
            samples.append(sample);print(json.dumps(sample),flush=True)
            previous=dict(data);last=now
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    (root/'gui_probe_results.json').write_text(json.dumps({'samples':samples,'launch_exit_code':proc.returncode},indent=2))
    log.close();node.destroy_node();rclpy.shutdown()
