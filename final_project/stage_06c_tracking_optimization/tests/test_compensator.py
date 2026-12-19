"""Callback regressions with real ROS messages and deterministic time/TF.

No ROS graph, simulator or window is started by these tests.
"""
from copy import deepcopy
import json
import math
from types import SimpleNamespace, MethodType
import unittest
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.time import Time
from lighting_aim_interfaces.msg import AimCommand, AimStatus
from lighting_illumination.target_math import FreshSample
from lighting_tracking_optimization.compensator_node import TrackingCompensator


class CompensatorCallbackTests(unittest.TestCase):
    def setUp(self):
        self.now, self.wall = 1_000_000_000, 10.
        self.tf_age = 0
        self.outputs, self.diagnostics = [], []
        self.wall_patch = patch('lighting_tracking_optimization.compensator_node.time.monotonic',
                                side_effect=lambda:self.wall)
        self.wall_patch.start()
        self.addCleanup(self.wall_patch.stop)
        cfg = {'prediction_horizon':.16, 'max_lead_rad':.15,
               'motion_timeout':.15, 'reference_timeout':.20,
               'target_timeout':.40, 'transform_timeout':.15,
               'min_target_distance':.35}
        self.node = SimpleNamespace(cfg=cfg, pan_limits=(-2.6,2.6), tilt_limits=(-.8,.8),
            reference=None, status=None, odom=None, joints=None,
            reference_at=0., status_at=0., last_reference=-1, last_status=-1,
            last_sent=-1, last_ros=self.now, invalid_sent=False,
            odom_gate=FreshSample(.15), joint_gate=FreshSample(.15),
            get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=self.now)),
            buffer=SimpleNamespace(lookup_transform=self.transform),
            output=SimpleNamespace(publish=lambda m:self.outputs.append(deepcopy(m))),
            diagnostics=SimpleNamespace(publish=lambda m:self.diagnostics.append(json.loads(m.data))))
        for name in ('clocks','receive_reference','receive_status','receive_odom','receive_joints',
                     'base_diagnostics','publish','invalid','reference_reason','process','watchdog',
                     'validate_parameters'):
            setattr(self.node,name,MethodType(getattr(TrackingCompensator,name),self.node))

    def transform(self,target,source,stamp):
        self.assertEqual((target,source),('base_link','lamp_link'))
        tf = TransformStamped()
        tf.header.stamp = Time(nanoseconds=self.now-self.tf_age).to_msg()
        tf.header.frame_id,tf.child_frame_id = target,source
        tf.transform.translation.z,tf.transform.rotation.w = 1.,1.
        return tf

    def reference(self, stamp=None, target_stamp=None):
        msg = AimCommand()
        msg.header.stamp = Time(nanoseconds=self.now if stamp is None else stamp).to_msg()
        msg.target_stamp = Time(nanoseconds=self.now-50_000_000 if target_stamp is None else target_stamp).to_msg()
        msg.header.frame_id, msg.valid, msg.reason = 'base_link',True,'tracking'
        msg.pan_rad, msg.tilt_rad = 0.,0.
        return msg

    def status(self,stamp=None):
        msg = AimStatus()
        msg.header.stamp = Time(nanoseconds=self.now if stamp is None else stamp).to_msg()
        msg.header.frame_id, msg.valid = 'base_link',True
        msg.target_base.x,msg.target_base.z = 2.,1.
        msg.pointing_error_rad = .037
        return msg

    def motion(self, yaw=-.2, lift=0., stamp=None):
        stamp = self.now if stamp is None else stamp
        odom = Odometry()
        odom.header.stamp = Time(nanoseconds=stamp).to_msg()
        odom.child_frame_id = 'base_link'
        odom.twist.twist.angular.z = yaw
        joint = JointState(name=['lift_joint','pan_joint','tilt_joint'],
                           position=[0.,0.,0.], velocity=[lift,0.,0.])
        joint.header.stamp = Time(nanoseconds=stamp).to_msg()
        self.node.receive_odom(odom)
        self.node.receive_joints(joint)
        return odom,joint

    def pair(self,ref=None,status=None):
        ref,status = ref or self.reference(),status or self.status()
        self.node.receive_reference(ref)
        self.node.receive_status(status)
        return ref,status

    def latest(self):
        return self.outputs[-1],self.diagnostics[-1]

    def test_reference_and_status_must_have_exact_same_stamp(self):
        self.motion()
        self.node.receive_reference(self.reference())
        self.node.receive_status(self.status(stamp=self.now-1))
        self.assertEqual(len(self.outputs),0)
        self.node.receive_status(self.status())
        self.assertTrue(self.outputs[-1].valid)

    def test_fresh_yaw_feedforward_and_original_messages_are_unchanged(self):
        self.motion(yaw=-.2)
        ref,status = self.reference(),self.status()
        saved_ref,saved_status = deepcopy(ref),deepcopy(status)
        self.pair(ref,status)
        output,diag = self.latest()
        # Static target ahead; base turns -0.2 rad/s for 0.16 s, so +0.032
        # pan compensation is the independent exact kinematic solution.
        self.assertAlmostEqual(output.pan_rad,.032,places=9)
        self.assertAlmostEqual(output.tilt_rad,0.,places=9)
        self.assertEqual(output.header,saved_ref.header)
        self.assertEqual(output.target_stamp,saved_ref.target_stamp)
        self.assertEqual(ref,saved_ref)
        self.assertEqual(status,saved_status)
        self.assertEqual(diag['mode'],'predictive')
        self.assertAlmostEqual(status.pointing_error_rad,.037)

    def test_lift_feedforward_uses_measured_velocity(self):
        self.motion(yaw=0.,lift=.1)
        self.pair()
        output,diag = self.latest()
        self.assertAlmostEqual(output.tilt_rad,math.atan2(-.016,2.),places=9)
        self.assertEqual(diag['lift_velocity_mps'],.1)

    def test_stale_velocity_falls_back_without_retimestamping(self):
        self.motion()
        self.now += 160_000_000
        self.wall += .16
        ref,_ = self.pair()
        output,diag = self.latest()
        self.assertEqual(output,ref)
        self.assertTrue(output.valid)
        self.assertEqual(diag['mode'],'fallback')
        self.assertEqual(diag['reason'],'stale_odometry')

    def test_stale_joint_velocity_falls_back(self):
        self.motion()
        self.node.joint_gate.received_wall = 9.
        ref,_ = self.pair()
        output,diag = self.latest()
        self.assertEqual(output,ref)
        self.assertEqual(diag['reason'],'stale_joint_velocity')

    def test_nonfinite_and_out_of_envelope_motion_never_reaches_command(self):
        for yaw,lift in [(math.nan,0.),(math.inf,0.),(3.,0.),(0.,math.nan),(0.,.3)]:
            with self.subTest(yaw=yaw,lift=lift):
                self.now += 20_000_000
                self.wall += .02
                self.motion(yaw=yaw,lift=lift)
                ref,_ = self.pair()
                output,diag = self.latest()
                self.assertEqual(output,ref)
                self.assertEqual(diag['mode'],'fallback')
                self.assertTrue(math.isfinite(output.pan_rad) and math.isfinite(output.tilt_rad))

    def test_stale_reference_is_invalid_even_with_fresh_motion(self):
        self.motion()
        self.pair(self.reference(stamp=self.now-250_000_000),
                  self.status(stamp=self.now-250_000_000))
        output,diag = self.latest()
        self.assertFalse(output.valid)
        self.assertEqual(output.reason,'stale_reference')
        self.assertEqual(diag['mode'],'invalid')

    def test_future_target_stamp_is_invalid(self):
        self.motion()
        self.pair(self.reference(target_stamp=self.now+200_000_000))
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].reason,'stale_target')

    def test_future_reference_header_does_not_poison_normal_recovery(self):
        self.motion()
        self.pair()
        accepted = self.node.last_reference
        self.node.receive_reference(self.reference(stamp=self.now+10_000_000_000))
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].reason,'future_reference_header')
        self.assertEqual(self.node.last_reference,accepted)
        self.now += 20_000_000
        self.wall += .02
        self.motion()
        ref,_ = self.pair()
        self.assertTrue(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].header,ref.header)
        self.assertEqual(self.node.last_reference,self.now)

    def test_future_status_header_does_not_poison_normal_recovery(self):
        self.motion()
        self.pair()
        accepted = self.node.last_status
        self.node.receive_status(self.status(stamp=self.now+10_000_000_000))
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].reason,'future_status_header')
        self.assertEqual(self.node.last_status,accepted)
        self.now += 20_000_000
        self.wall += .02
        self.motion()
        self.pair()
        self.assertTrue(self.outputs[-1].valid)
        self.assertEqual(self.node.last_status,self.now)

    def test_raw_out_of_bounds_is_invalid_even_without_motion_feedback(self):
        # Missing motion feedback must not make fallback pass an impossible
        # raw reference through as a valid command, regardless of limited flag.
        for pan,tilt,limited in [(2.61,0.,False),(-2.61,0.,True),
                                 (0.,.81,False),(0.,-.81,True)]:
            with self.subTest(pan=pan,tilt=tilt,limited=limited):
                self.now += 20_000_000
                self.wall += .02
                ref = self.reference()
                ref.pan_rad,ref.tilt_rad,ref.limited = pan,tilt,limited
                self.pair(ref)
                output,diag = self.latest()
                self.assertFalse(output.valid)
                self.assertEqual(output.reason,'reference_joint_bounds')
                self.assertEqual(diag['mode'],'invalid')

    def test_repeated_references_cannot_extend_wall_lifetime(self):
        self.motion()
        ref,status = self.pair()
        self.wall += .19
        self.pair(deepcopy(ref),deepcopy(status))
        self.wall += .03
        self.node.watchdog()
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].reason,'stale_reference')

    def test_paused_sim_clock_expires_and_does_not_republish_invalid_forever(self):
        self.motion()
        self.pair()
        self.wall += .21
        self.node.watchdog()
        self.assertFalse(self.outputs[-1].valid)
        count = len(self.outputs)
        self.node.watchdog()
        self.assertEqual(len(self.outputs),count)

    def test_out_of_order_reference_cannot_replace_newer_target(self):
        self.motion()
        self.pair()
        count = len(self.outputs)
        old = self.reference(stamp=self.now-10_000_000)
        old.pan_rad = -.5
        self.node.receive_reference(old)
        self.node.receive_status(self.status(stamp=self.now-10_000_000))
        self.assertEqual(len(self.outputs),count)
        self.assertAlmostEqual(self.node.reference.pan_rad,0.)

    def test_current_joint_limit_flag_passes_through_without_compensation(self):
        self.motion()
        ref = self.reference()
        ref.pan_rad,ref.limited,ref.reason = 2.6,True,'joint_limit'
        self.pair(ref)
        output,diag = self.latest()
        self.assertEqual(output,ref)
        self.assertEqual(diag['reason'],'reference_joint_limit')

    def test_predicted_joint_bound_is_clamped_and_flagged(self):
        self.motion(yaw=-.5)
        angle = 2.59
        ref,status = self.reference(),self.status()
        ref.pan_rad = angle
        status.target_base.x,status.target_base.y = 2.*math.cos(angle),2.*math.sin(angle)
        self.pair(ref,status)
        output,diag = self.latest()
        self.assertTrue(output.limited)
        self.assertEqual(output.pan_rad,2.6)
        self.assertEqual(output.reason,'predictive_joint_limit')
        self.assertTrue(-.8 <= output.tilt_rad <= .8)

    def test_invalid_status_cancels_fresh_reference(self):
        self.motion()
        status = self.status()
        status.valid,status.reason = False,'target_lost'
        self.pair(status=status)
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].reason,'target_lost')

    def test_stale_transform_falls_back_to_original_reference(self):
        self.motion()
        self.tf_age = 160_000_000
        ref,_ = self.pair()
        output,diag = self.latest()
        self.assertEqual(output,ref)
        self.assertEqual(diag['reason'],'stale_pivot_transform')

    def test_clock_reset_clears_motion_and_all_old_references(self):
        self.motion()
        self.pair()
        self.now = 500_000_000
        self.node.watchdog()
        self.assertFalse(self.outputs[-1].valid)
        self.assertEqual(self.outputs[-1].reason,'clock_reset')
        self.assertIsNone(self.node.reference)
        self.assertIsNone(self.node.status)
        self.assertIsNone(self.node.odom)
        self.assertIsNone(self.node.joints)
        self.motion()
        self.pair()
        self.assertTrue(self.outputs[-1].valid)


if __name__=='__main__': unittest.main()
