"""Bounded real-process smoke tests for ROS 2, Gazebo, and the camera bridge."""
import json
import os
import signal
import subprocess
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image

root=Path(__file__).resolve().parent
logs=root/'logs'
processes=[]
handles=[]
results={}

def start(name,cmd):
    handle=open(logs/(name+'.log'),'w');handles.append(handle)
    proc=subprocess.Popen(cmd,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
    processes.append(proc);return proc

def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()

def spin_until(node,condition,seconds):
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline and not condition():
        rclpy.spin_once(node,timeout_sec=.2)
    return condition()

rclpy.init()
node=rclpy.create_node('lighting_environment_test')
try:
    received=[]
    sub=node.create_subscription(String,'/chatter',lambda m:received.append(m.data),10)
    talker=start('ros_cpp_talker',['ros2','run','demo_nodes_cpp','talker'])
    results['cpp_to_python_ros_messages']=spin_until(node,lambda:len(received)>=3,20)
    results['sample_ros_message']=received[-1] if received else None
    stop(talker);node.destroy_subscription(sub)
    print('ROS communication:',results['cpp_to_python_ros_messages'],flush=True)

    clocks=[];images=[]
    def on_clock(msg):clocks.append(msg.clock.sec+msg.clock.nanosec/1e9)
    def on_image(msg):
        if len(images)<10:images.append(msg)
    clock_sub=node.create_subscription(Clock,'/clock',on_clock,qos_profile_sensor_data)
    image_sub=node.create_subscription(Image,'/test_camera',on_image,qos_profile_sensor_data)
    gazebo=start('gazebo_server',['ign','gazebo','--render-engine','ogre','-s','-r','-v','3',str(root/'smoke_test.sdf')])
    bridge=start('ros_gazebo_bridge',['ros2','run','ros_gz_bridge','parameter_bridge',
        '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        '/test_camera@sensor_msgs/msg/Image[ignition.msgs.Image'])
    spin_until(node,lambda:len(clocks)>5 and clocks[-1]>clocks[0]+1 and len(images)>=3,65)
    results['gazebo_process_alive']=gazebo.poll() is None
    results['simulation_clock_advances']=len(clocks)>5 and clocks[-1]>clocks[0]+1
    results['clock_samples']=len(clocks)
    results['simulation_time_seconds']=clocks[-1] if clocks else None
    results['camera_received']=len(images)>=3
    if images:
        msg=images[-1]
        results['camera']={'width':msg.width,'height':msg.height,'encoding':msg.encoding,'bytes':len(msg.data),'pixel_range':[min(msg.data),max(msg.data)]}
        results['camera_nonuniform']=min(msg.data)<max(msg.data)
        if msg.encoding=='rgb8':
            from PIL import Image as PillowImage
            PillowImage.frombytes('RGB',(msg.width,msg.height),bytes(msg.data),'raw','RGB',msg.step).save(root/'camera_test.png')
    checks=['cpp_to_python_ros_messages','gazebo_process_alive','simulation_clock_advances','camera_received','camera_nonuniform']
    results['passed']=all(results.get(k,False) for k in checks)
    (root/'test_results.json').write_text(json.dumps(results,indent=2))
    print(json.dumps(results,indent=2),flush=True)
finally:
    for proc in reversed(processes):stop(proc)
    for handle in handles:handle.close()
    node.destroy_node();rclpy.shutdown()
if not results.get('passed'):raise SystemExit(1)
