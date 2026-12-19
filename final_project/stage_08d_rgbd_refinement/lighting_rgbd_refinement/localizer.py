"""Use a fixed calibration profile with live registered RGB-D measurements."""
import json
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from lighting_person_rgbd.localizer import Localizer
from .config import PROFILE_FILE
from .profiles import TorsoProfiles


class ProfileLocalizer(Localizer):
    def __init__(self):
        self.profile=TorsoProfiles(json.loads(PROFILE_FILE.read_text()))
        super().__init__()

    def estimate(self,depth,box,k,transform):
        return self.profile.estimate(depth,box,k,transform)


def spin(factory):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=factory()
    stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    for sig in (signal.SIGINT,signal.SIGTERM): signal.signal(sig,stop)
    try:
        while rclpy.ok() and not stopping: rclpy.spin_once(node,timeout_sec=.1)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': spin(ProfileLocalizer)
