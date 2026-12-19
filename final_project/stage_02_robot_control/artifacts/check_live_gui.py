"""Read-only health sample of the already running simulation."""
import json
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState

rclpy.init(args=[])
node = rclpy.create_node('gui_health_check')
data = {'sim_time': 0.0, 'images': 0, 'joints': 0}

def clock(msg):
    data['sim_time'] = msg.clock.sec + msg.clock.nanosec / 1e9

def image(msg):
    data['images'] += 1

def joints(msg):
    data['joints'] += 1

subscriptions = [
    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data),
    node.create_subscription(Image, '/camera/image_raw', image, qos_profile_sensor_data),
    node.create_subscription(JointState, '/joint_states', joints, qos_profile_sensor_data),
]
start = time.monotonic()
while time.monotonic() - start < 3:
    rclpy.spin_once(node, timeout_sec=.1)
before = dict(data)
start = time.monotonic()
while time.monotonic() - start < 15:
    rclpy.spin_once(node, timeout_sec=.1)
elapsed = time.monotonic() - start
result = {
    'duration_seconds': round(elapsed, 2),
    'real_time_factor': round((data['sim_time'] - before['sim_time']) / elapsed, 3),
    'camera_hz': round((data['images'] - before['images']) / elapsed, 2),
    'joint_state_hz': round((data['joints'] - before['joints']) / elapsed, 2),
}
print(json.dumps(result, indent=2))
Path(__file__).with_name('gui_ogre2_health.json').write_text(json.dumps(result, indent=2))
node.destroy_node()
rclpy.shutdown()
