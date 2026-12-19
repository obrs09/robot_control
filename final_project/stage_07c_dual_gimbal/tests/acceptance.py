"""Exercise the normal launch and service interfaces in a private headless simulation."""
import argparse
from collections import OrderedDict
import importlib.util
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback
import uuid

import numpy as np
import psutil
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import TransformException

from lighting_aim_interfaces.msg import AimStatus
from lighting_aim_interfaces.srv import MoveLift
from lighting_base_camera.recorder import independent_ray, put, stamp
from lighting_dual_gimbal.camera_servo import JOINTS
from lighting_evaluation.processes import atomic_json
from lighting_tag_perception.geometry import transform_matrix
from lighting_tracking_interfaces.msg import TargetEstimate

STAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('stage7b_acceptance', STAGE.parent/'stage_07b_memory_orbit/tests/acceptance.py')
prior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)


class DualRecorder(prior.LapRecorder):
    def __init__(self, out):
        super().__init__(out)
        self.sources, self.camera_states = OrderedDict(), OrderedDict()
        self.camera = None
        self.description = ''
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(AimStatus, '/camera_gimbal/status', self.on_camera, retained)
        self.create_subscription(TargetEstimate, '/orbit360/reference', self.on_reference, retained)
        self.create_subscription(String, '/robot_description', lambda m: setattr(self, 'description', m.data), retained)

    def on_camera(self, msg):
        self.camera = msg
        put(self.camera_states, stamp(msg), bool(msg.valid and not msg.limited))

    def on_reference(self, msg):
        put(self.sources, self.get_clock().now().nanoseconds, msg.reason if msg.valid else 'unavailable')

    def on_joints(self, msg):
        super().on_joints(msg)
        self.joints[stamp(msg)].update({j: float(q) for j, q in zip(msg.name, msg.position) if j in JOINTS})

    def sample(self, at):
        row = super().sample(at)
        row['exercise'] = self.images['base'][at][0]
        for cache, name in ((self.sources, 'source'), (self.camera_states, 'camera_valid')):
            index = next((t for t in reversed(cache) if 0 <= at-t <= 250_000_000), None)
            row[name] = cache.get(index)
        base = self.world_base_at(at)
        if base is not None:
            try:
                tf = self.tf.lookup_transform('base_link', 'base_camera_optical_frame', Time(nanoseconds=at))
                optical = base @ transform_matrix(tf.transform)
                # optical +Z is forward. independent_ray expects +X in column zero.
                ray = optical[:, [2, 0, 1, 3]]
                row['camera_deg'] = independent_ray(ray, self.world_target)[0]
                row['camera_origin_world'] = optical[:3, 3].tolist()
                row['camera_axis_world'] = optical[:3, 2].tolist()
            except TransformException:
                pass
        if row['base_visible']:
            k = self.info['base'].k
            row['center_error_px'] = float(np.linalg.norm(np.subtract(row['base_center_px'], [k[2], k[5]])))
        return row


class Trial(prior.Trial):
    def __init__(self, out, mode):
        super().__init__(out, mode, DualRecorder)
        self.lift = self.n.create_client(MoveLift, '/mast/move_lift')

    def move_lift(self, label, height):
        n = self.n
        n.phase = label
        self.wait(self.lift.service_is_ready, 10, 'lift service')
        future = self.lift.call_async(MoveLift.Request(lift_m=height, duration_sec=3.5))
        self.wait(future.done, 5, 'lift response')
        reply = future.result()
        self.check(label+'_accepted', reply.accepted, reply.message)
        self.wait(lambda: n.mast.request_id == reply.request_id and n.mast.request_complete, 20, label)
        self.check(label+'_complete', n.mast.request_success, n.mast.request_message)
        self.hold(.55)
        print(label, 'at', round(n.now, 2), 's', flush=True)

    def turn_board(self, backside):
        # The observer rotates the single board in place. Its centre stays fixed.
        x, y, z = self.n.world_target
        qz, qw = (1, 0) if backside else (0, 1)
        pose = (f'name: "apriltag_target" position: {{x: {x} y: {y} z: {z}}} '
                f'orientation: {{z: {qz} w: {qw}}}')
        args = ['ign', 'service', '-s', '/world/orbit_room/set_pose', '--reqtype', 'ignition.msgs.Pose',
                '--reptype', 'ignition.msgs.Boolean', '--timeout', '4000', '--req', pose]
        with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=self.log, text=True) as proc:
            try:
                self.wait(lambda: proc.poll() is not None, 8, 'rotate calibration board')
                if proc.returncode or 'true' not in proc.stdout.read():
                    raise RuntimeError('Could not rotate calibration board')
            finally:
                if proc.poll() is None: proc.kill()

    def stationary_blind(self):
        n = self.n
        n.phase = 'front'
        self.hold(1.3)
        self.turn_board(True)
        self.wait(lambda: not n.target.valid and n.target.reason == 'target_not_found' and
                  n.camera.valid and n.camera.reason == 'memory', 8, 'switch to memory at rest')
        self.move_lift('blind_up', .30)
        self.move_lift('blind_down', .045)
        self.turn_board(False)
        self.wait(lambda: n.target.valid and n.camera.valid and n.camera.reason == 'vision', 8, 'restored front view')
        n.phase = 'recovered'
        self.hold(1.4)
        n.phase = None
        self.hold(.4)
        from assessment import axis_metrics, span
        blind = [r for r in n.rows if r['exercise'] in ('blind_up', 'blind_down') and not r['base_visible']]
        m = self.result['metrics'] = dict(blind_samples=len(blind), lift_cm=100*span(blind, 'lift_joint'),
                                        camera=axis_metrics(blind, 'camera_deg'), lamp=axis_metrics(blind, 'beam_deg'))
        self.check('blind_lift_at_rest', len(blind) > 65 and m['lift_cm'] > 25 and span(blind, 'x') < .01 and
                   all(r['phase'] == 'idle' and not r['head_visible'] and r['source'] == 'memory' for r in blind))
        self.check('both_point_while_stationary_blind', all(m[k]['n'] >= .98*len(blind) and m[k]['peak_deg'] < 2
                   for k in ('camera', 'lamp')))
        self.check('live_vision_restored', sum(r['exercise'] == 'recovered' and r['base_visible'] and
                   r['source'] == 'vision' for r in n.rows) >= 7)

    def run(self):
        n = self.n
        args = [] if self.mode == 'default' else ['camera_mode:=dual_gimbal']
        self.launch = subprocess.Popen(['bash', str(STAGE/'scripts/run_sim.sh'), *args],
                                       stdin=subprocess.DEVNULL, stdout=self.log, stderr=self.log, start_new_session=True)
        if self.mode == 'default':
            self.wait(lambda: n.description and n.target is not None and n.target.valid
                      and n.aim is not None and n.aim.valid and n.mast and n.mast.state == 'auto_tracking',
                      110, 'default head-camera lock')
            pubs = [p.node_name for p in n.get_publishers_info_by_topic('/target/status')]
            self.check('default_head_camera_detection', pubs == ['target_tracker'] and
                       'camera_link' in n.description and 'base_camera_link' not in n.description, pubs)
            self.check('default_has_no_extra_actuator', not n.get_publishers_info_by_topic('/camera_gimbal_controller/joint_trajectory')
                       and 'camera_pan_joint' not in n.description)
            return
        self.wait(lambda: n.status.get('pose_map') is not None and n.target and n.target.valid and n.aim and n.aim.valid
                  and n.aim.pointing_error_rad < .025 and n.camera and n.camera.valid and n.camera.pointing_error_rad < .025
                  and n.mast and n.mast.state == 'auto_tracking' and n.scene, 110, 'both gimbals aligned')
        self.graph()
        if self.mode == 'stationary_blind':
            self.stationary_blind()
            return
        n.phase = 'front'
        self.hold(1.2)
        self.move_lift('front_up', .30)
        self.move_lift('front_down', .045)
        n.phase = 'lap'
        reply = self.call(self.start_service)
        self.check('start_from_vision', reply.success, reply.message)
        self.wait(lambda: n.status['phase'] == 'stopped' or n.status['progress_rad'] > 2.60, 140, 'reach far side')
        self.check('reach_back', n.status['phase'] == 'orbit', n.status['reason'])
        self.move_lift('rear_up', .29)
        self.move_lift('rear_down', .055)
        n.phase = 'lap'
        self.wait(lambda: n.status['phase'] in ('complete', 'stopped'), 155, 'return and verify tag')
        self.check('completed_with_reacquisition', n.status['phase'] == 'complete', n.status['reason'])
        self.hold(1.5)
        n.phase = None
        self.hold(.4)
        from assessment import assess
        assess(self)

    def graph(self):
        n = self.n
        subs = lambda t: {p.node_name for p in n.get_subscriptions_info_by_topic(t)}
        pubs = lambda t: {p.node_name for p in n.get_publishers_info_by_topic(t)}
        self.check('base_camera_drives_detection', pubs('/target/status') == {'base_camera_target_tracker'} and
                   'base_camera_target_tracker' in subs('/base_camera/tags/detections') and
                   subs('/head_camera/tags/detections') == {n.get_name()})
        self.check('same_target_for_independent_axes', pubs('/orbit360/reference') == {'dual_gimbal_orbit'} and
                   {'aim_controller', 'camera_gimbal_servo'} <= subs('/orbit360/reference'))
        self.check('separate_actuator_ownership', pubs('/camera_gimbal_controller/joint_trajectory') == {'camera_gimbal_servo'}
                   and pubs('/mast_controller/joint_trajectory') == {'mast_manager'})
        self.check('truth_only_for_measurement', subs('/sim/ground_truth') == {n.get_name()} and
                   subs('/orbit360/scene') == {n.get_name()} and pubs('/orbit360/map_pose') == {'room_localizer'})
        self.check('guarded_drive', pubs('/base/selected_cmd_vel') == {'dual_gimbal_orbit'} and
                   'obstacle_guard' in subs('/base/selected_cmd_vel'))
        self.check('no_viewer', not any(p.name() in ('rviz2', 'gzclient', 'Xephyr') for p in
                   psutil.Process(self.launch.pid).children(recursive=True)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--case', choices=['lap', 'default', 'stationary_blind'], default='lap')
    case = parser.parse_args().case
    out = STAGE/'artifacts/runs'/(time.strftime('%Y%m%d-%H%M%S')+'-'+case+'-'+uuid.uuid4().hex[:5])
    out.mkdir(parents=True)
    print(out, flush=True)
    rclpy.init(args=[])
    trial = Trial(out, case)
    def interrupt(*args):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupt)
    try:
        try:
            trial.run()
        finally:
            trial.close()
        trial.result['success'] = True
    except BaseException as exc:
        traceback.print_exc()
        trial.result['error'] = str(exc) or type(exc).__name__
    finally:
        atomic_json(out/'result.json', trial.result)
        if rclpy.ok():
            rclpy.shutdown()
    if not trial.result['success']:
        return 1
    print('Passed', case, len(trial.result['checks']), 'checks', flush=True)
    if case == 'lap':
        from lighting_dual_gimbal.render import render
        render(out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
