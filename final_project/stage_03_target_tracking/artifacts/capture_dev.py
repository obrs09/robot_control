import time
from pathlib import Path
import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
rclpy.init()
node=rclpy.create_node('stage3_capture')
data=[]
node.create_subscription(Image, '/camera/image_raw', data.append, qos_profile_sensor_data)
end=time.monotonic()+10
while not data and time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.1)
if data:
    msg=data[-1]
    print(msg.width,msg.height,msg.header)
    cv2.imwrite(str(Path(__file__).with_name('camera_dev.png')),CvBridge().imgmsg_to_cv2(msg,'bgr8'))
else:
    raise RuntimeError('No image')
node.destroy_node();rclpy.shutdown()
