from pathlib import Path
import os
import time
for path in Path('/proc').glob('[0-9]*'):
    try:
        if any(a.endswith('/stage_05b_nav2/tests/acceptance.py') for a in (path/'cmdline').read_bytes().decode().split('\0')):
            os.environ['ROS_DOMAIN_ID'] = str(20+int(path.name)%60)
            break
    except (OSError, UnicodeError): pass
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_aim_interfaces.msg import AimStatus
from lighting_navigation_interfaces.msg import ObstacleStatus
from sensor_msgs.msg import JointState
from nav_msgs.msg import Path as NavPath
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
import math
rclpy.init(); node=rclpy.create_node('nav2_diagnostic')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
data={}; q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
for key, typ, topic in [('orbit',OrbitStatus,'/orbit/status'),('aim',AimStatus,'/aim/status'),('nav',ObstacleStatus,'/navigation/status'),('path',NavPath,'/nav2_orbit/path')]:
    node.create_subscription(typ,topic,lambda m,key=key:data.update({key:m}),q)
node.create_subscription(JointState,'/joint_states',lambda m:data.update(joints=dict(zip(m.name,m.position))),10)
buffer=Buffer(); listener=TransformListener(buffer,node)
end=time.monotonic()+3
while time.monotonic()<end: rclpy.spin_once(node,timeout_sec=.02)
for key,value in data.items():
    if key=='path': print(key,len(value.poses),[(round(p.pose.position.x,2),round(p.pose.position.y,2)) for p in value.poses[::max(1,len(value.poses)//8)]])
    else: print(key,value)
try:
    tf=buffer.lookup_transform('tag_map','base_link',Time()).transform
    print('pose',tf.translation.x,tf.translation.y,'yaw',2*math.atan2(tf.rotation.z,tf.rotation.w))
except Exception as error: print(error)
node.destroy_node(); rclpy.shutdown()
