"""Inspect the scan of this stage's currently running acceptance test."""
import os
from pathlib import Path
import math
import time
for proc in Path('/proc').glob('[0-9]*'):
    try:
        args = (proc/'cmdline').read_bytes().decode().split('\0')
        if any(a.endswith('stage_05_navigation/tests/acceptance.py') for a in args):
            domain = str(20+int(proc.name) % 60)
            os.environ['ROS_DOMAIN_ID'] = domain
            print('Test PID', proc.name, 'domain', domain, flush=True)
            break
    except (OSError, UnicodeError):
        pass
else:
    raise RuntimeError('No stage-5 acceptance test')
import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node = rclpy.create_node('scan_diagnostic')
received = []
node.create_subscription(LaserScan, '/scan', received.append, qos_profile_sensor_data)
end = time.monotonic()+8
while not received and time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=.1)
if received:
    s = received[-1]
    print(s.header, s.angle_min, s.angle_max, s.range_min, s.range_max)
    print('Finite', sum(math.isfinite(v) for v in s.ranges), 'near minimum', sum(v < .15 for v in s.ranges))
    print([(i, round(s.ranges[i], 3)) for i in range(0, len(s.ranges), 30)])
node.destroy_node()
rclpy.shutdown()
