"""Use the same world point for both gimbals. Navigation keeps the original 7B circle."""
import math
import time
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from lighting_aim_interfaces.msg import AimStatus
from lighting_memory_orbit.controller import Coordinator


class DualGimbalOrbit(Coordinator):
    def __init__(self):
        super().__init__('dual_gimbal_orbit')
        self.camera_aim = None
        self.idle_anchor = None
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(AimStatus, '/camera_gimbal/status',
                                 lambda m: self.feedback('camera_aim', m), retained)

    def reference(self, now, point, source=None):
        if not self.active:
            if self.phase in ('idle', 'complete') and not self.stopped:
                if point is not None:
                    self.idle_anchor = point.copy()
                    return super().reference(now, point, source='vision')
                # A fresh negative detection differs from a frozen camera or lost localization.
                # Reuse the last verified stationary point only with healthy input streams.
                if not super().readiness(now, check_aim=False):
                    return super().reference(now, self.idle_anchor, source='memory')
            self.idle_anchor = None
            # Allow fresh visual re-alignment after a cancellation/fault. Starting
            # another lap still requires an explicit request and a fresh visual batch.
            if point is not None and not self.stopped:
                return super().reference(now, point, source='vision')
            return super().reference(now, None)
        if point is None:
            return super().reference(now, None)
        # batch() uses image-time TF, five distinct observations and a scatter gate.
        # Navigation and the end-of-lap correction retain their own frozen landmark.
        visual = self.batch(now)
        if visual is not None and np.linalg.norm(visual - point) <= .12:
            return super().reference(now, visual, source='vision')
        return super().reference(now, point, source='memory')

    def readiness(self, now, check_aim=True):
        reason = super().readiness(now, check_aim)
        if reason:
            return reason
        msg = self.camera_aim
        if msg is None or not msg.valid or msg.limited:
            return 'camera_gimbal_unavailable'
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if not -.05 <= (now-stamp)/1e9 <= .30 or time.monotonic()-self.arrivals['camera_aim'] > .40:
            return 'camera_gimbal_feedback_stale'
        if not self.active and msg.pointing_error_rad > math.radians(2.):
            return 'waiting_for_camera_alignment'
        return ''

    def aligned_after_return(self):
        return super().aligned_after_return() and self.camera_aim.pointing_error_rad < math.radians(1.5)

    def abort(self, reason):
        self.idle_anchor = None
        super().abort(reason)


def main():
    rclpy.init()
    node = DualGimbalOrbit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.velocity.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
