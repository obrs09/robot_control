"""Owned, headless Stage 6B integration trial with independent ray measurements.

The production beam calculator is deliberately not imported here. Ground-truth
base poses and joint TF at the same timestamp determine the emitted ray, whose
intersection with the known world x=3 target plane is measured independently.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import traceback
import uuid

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from lifecycle_msgs.srv import GetState
from std_msgs.msg import String, Bool
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformException
from lighting_aim_interfaces.srv import MoveLift
from lighting_orbit_interfaces.srv import RunOrbit
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_tag_perception.geometry import transform_matrix
from lighting_evaluation.config import PROJECT
from lighting_evaluation.metrics import box_gap, stats, summarize
from lighting_evaluation.processes import atomic_json, cleanup, signal_owned, tree_refs
from lighting_evaluation.recorder import Recorder
from lighting_evaluation.trial import Trial, Cancelled


class IlluminationRecorder(Recorder):
    def __init__(self, out):
        super().__init__(out)
        self.offset = (.15, .10)
        self.beam, self.target_info = {}, {}
        self.markers = None
        self.marker_adds = self.marker_deletes = 0
        self.marker_types = set()
        self.marker_problems = []
        self.next_beam_log = 0.
        self.beam_file = (out/'beam_status.jsonl').open('w')
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TargetEstimate, '/lighting/target',
                                 lambda msg:self.assign('lighting_target', msg), retained)
        self.create_subscription(String, '/lighting/beam_status', self.receive_beam, retained)
        self.create_subscription(String, '/lighting/target_status', self.receive_target_info, retained)
        self.create_subscription(MarkerArray, '/lighting/markers', self.receive_markers, 10)

    def receive_beam(self, msg):
        self.beam = json.loads(msg.data)
        self.received['beam'] = time.monotonic()
        if self.received['beam'] >= self.next_beam_log:
            self.beam_file.write(json.dumps({'phase':self.phase, 'wall':self.received['beam'],
                                            **self.beam}, allow_nan=False)+'\n')
            self.next_beam_log = self.received['beam']+.2

    def receive_target_info(self, msg):
        self.target_info = json.loads(msg.data)
        self.received['lighting_target_info'] = time.monotonic()

    def receive_markers(self, msg):
        self.markers = msg
        for marker in msg.markers:
            if marker.action == Marker.DELETEALL:
                self.marker_deletes += 1
                continue
            if marker.action != Marker.ADD:
                continue
            self.marker_adds += 1
            self.marker_types.add(marker.type)
            if marker.header.frame_id != 'odom':
                self.marker_problems.append('unexpected_frame:'+marker.header.frame_id)
            values = [marker.pose.position.x, marker.pose.position.y, marker.pose.position.z,
                      marker.scale.x, marker.scale.y, marker.scale.z]
            values += [v for p in marker.points for v in (p.x,p.y,p.z)]
            if not all(math.isfinite(v) for v in values):
                self.marker_problems.append('nonfinite_geometry')

    def snapshot(self):
        wall, now = time.monotonic(), self.get_clock().now().nanoseconds
        orbit, target, command = (self.data.get(k) for k in ('orbit','target','command'))
        right, up = self.offset
        desired = np.array([3., -1.4-right, 1.25+up])
        row = {'wall':wall, 'sim':now/1e9, 'phase':self.phase, 'arc_started':self.arc_started,
               'truth_sim':None, 'x':None, 'y':None, 'radius_m':None, 'front_deg':None,
               'gap_m':None, 'beam_deg':None, 'spot_error_m':None, 'measurement_error':'',
               'offset_right_m':right, 'offset_up_m':up,
               'origin_x':None, 'origin_y':None, 'origin_z':None,
               'hit_x':None, 'hit_y':None, 'hit_z':None,
               'desired_x':desired[0], 'desired_y':desired[1], 'desired_z':desired[2],
               'orbit_state':orbit.state if orbit else '', 'active':bool(orbit and orbit.active),
               'target_visible':bool(target and target.valid and wall-self.received['target']<.4
                   and 0 <= (now-Time.from_msg(target.header.stamp).nanoseconds)/1e9 < .4),
               'beam_status_valid':bool(self.beam.get('valid',False)),
               'beam_status_error_m':self.beam.get('position_error_m'),
               'marker_adds':self.marker_adds, 'marker_deletes':self.marker_deletes,
               'scan_count':self.scan_count, 'image_count':self.image_count,
               'linear_mps':command.linear.x if command else None,
               'angular_rps':command.angular.z if command else None,
               **{j:self.joints.get(j) for j in ('lift_joint','pan_joint','tilt_joint')}}
        candidate = next(((stamp,pose) for stamp,pose in reversed(self.truth)
                          if stamp <= now-80_000_000), None)
        if candidate and 0 <= now-candidate[0] < 250_000_000:
            stamp, pose = candidate
            x,y = float(pose[0,3]), float(pose[1,3])
            row.update(truth_sim=stamp/1e9, x=x, y=y,
                radius_m=math.hypot(x-3.,y+1.4),
                front_deg=math.degrees(math.atan2(-1.4-y,3.-x)),
                gap_m=box_gap(x,y,self.obstacles))
            try:
                light = pose @ transform_matrix(self.buffer.lookup_transform(
                    'base_link','light_frame',Time(nanoseconds=stamp)).transform)
                origin, axis = light[:3,3], light[:3,0]
                vector = desired-origin
                row['beam_deg'] = math.degrees(math.acos(float(np.clip(
                    np.dot(vector,axis)/np.linalg.norm(vector), -1., 1.))))
                if abs(axis[0]) <= 1e-8:
                    row['measurement_error'] = 'ray_parallel_to_known_plane'
                else:
                    distance = (3.-origin[0])/axis[0]
                    if distance <= 0.:
                        row['measurement_error'] = 'known_plane_behind_ray'
                    else:
                        hit = origin+distance*axis
                        row.update(spot_error_m=float(np.linalg.norm(hit-desired)),
                            **{'origin_'+k:float(v) for k,v in zip('xyz',origin)},
                            **{'hit_'+k:float(v) for k,v in zip('xyz',hit)})
            except TransformException as error:
                row['measurement_error'] = type(error).__name__
        else:
            row['measurement_error'] = 'missing_or_stale_truth'
        self.samples.append(row)
        self.write_row('samples', row)

    def close(self):
        self.beam_file.close()
        super().close()


class IlluminationTrial(Trial):
    def __init__(self, out):
        self.out = out
        self.case = dict(kind='illumination', radius=2., speed=.15, angle=50., direction=1,
                         lift=.25, max_front_deg=44., min_clearance=.10, max_beam_deg=8.)
        atomic_json(out/'case.json', self.case)
        self.stop_requested = False
        signal.signal(signal.SIGTERM, self.interrupt)
        signal.signal(signal.SIGINT, self.interrupt)
        self.node = IlluminationRecorder(out)
        self.simulation, self.paused = None, None
        self.result = {'case':self.case, 'checks':{}, 'success':False,
                       'outcome':'failed', 'headless':True,
                       'ros_domain_id':os.environ.get('ROS_DOMAIN_ID'),
                       'ign_partition':os.environ.get('IGN_PARTITION')}
        self.orbit = self.node.create_client(RunOrbit, '/orbit/run')
        self.lift = self.node.create_client(MoveLift, '/mast/move_lift')
        self.reset = self.node.create_client(Trigger, '/navigation/reset_stop')
        self.aim = self.node.create_client(SetBool, '/aim/set_enabled')
        self.point = self.node.create_client(SetParametersAtomically,
                                             '/illumination_target/set_parameters_atomically')
        self.point_read = self.node.create_client(GetParameters,
                                                 '/illumination_target/get_parameters')
        self.takeover = self.node.create_publisher(Bool, '/teleop/takeover', 10)

    def ready(self):
        return (super().ready() and self.node.beam.get('valid',False)
                and time.monotonic()-self.node.received.get('beam',0.) < .4)

    def set_point(self, right, up):
        parameters = [Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
            for name,value in (('offset_right_m',right), ('offset_up_m',up))]
        response = self.call(self.point,SetParametersAtomically.Request(parameters=parameters))
        self.node.event('set_point', right=right if math.isfinite(right) else str(right),
                        up=up, successful=response.result.successful, reason=response.result.reason)
        if response.result.successful:
            self.node.offset = (right,up)
        return response.result

    def static_point(self, label, right, up, change=True):
        self.node.phase = label+'_settling'
        if change:
            self.check(label+'_accepted', self.set_point(right,up).successful)
        self.check(label+'_tracking', self.wait(self.ready,15))
        self.pump(1.5)
        self.node.phase = label
        self.pump(1.2)
        rows = [s for s in self.node.samples if s['phase']==label]
        errors = stats(s['spot_error_m'] for s in rows)
        self.result.setdefault('static',{})[label] = {
            'offset_right_m':right, 'offset_up_m':up, 'spot_error_m':errors,
            'beam_deg':stats(s['beam_deg'] for s in rows)}
        self.check(label+'_measurement_coverage', errors['count']>=.95*len(rows))
        self.check(label+'_truth_spot_accuracy', errors['max'] is not None and errors['max']<.05)
        self.check(label+'_beam_display_valid', all(s['beam_status_valid'] for s in rows))
        original, adjusted = (self.node.data[k] for k in ('target','lighting_target'))
        original_xyz = np.array([getattr(original.pose.position,k) for k in 'xyz'])
        adjusted_xyz = np.array([getattr(adjusted.pose.position,k) for k in 'xyz'])
        base = self.node.truth[-1][1]
        observed_center = base[:3,:3]@original_xyz+base[:3,3]
        observed_point = base[:3,:3]@adjusted_xyz+base[:3,3]
        self.check(label+'_original_tag_center_preserved',
                   np.linalg.norm(observed_center-[3.,-1.4,1.25])<.08)
        self.check(label+'_configured_world_point',
                   np.linalg.norm(observed_point-[3.,-1.4-right,1.25+up])<.08)
        self.check(label+'_target_separation',
                   abs(np.linalg.norm(adjusted_xyz-original_xyz)-math.hypot(right,up))<.01)
        self.check_display(label, rows, desired=np.array([3.,-1.4-right,1.25+up]))
        atomic_json(self.out/(label+'_beam.json'), self.node.beam)

    def check_display(self, label, rows, desired):
        beam = self.node.beam
        origin, axis, hit, goal, center, normal = (np.asarray(beam[key],dtype=float) for key in
            ('origin','axis','hit','desired_point','plane_center','plane_normal'))
        finite = all(v.shape==(3,) and np.all(np.isfinite(v)) for v in
                     (origin,axis,hit,goal,center,normal))
        self.check(label+'_display_vectors_finite',finite)
        self.check(label+'_display_ray_intersects_plane',
            abs(np.linalg.norm(axis)-1.)<1e-6 and abs(np.dot(hit-center,normal))<1e-6
            and np.linalg.norm(np.cross(hit-origin,axis))<1e-6 and np.dot(hit-origin,axis)>0.)
        self.check(label+'_display_error_consistent',
            abs(np.linalg.norm(hit-goal)-beam['position_error_m'])<1e-6)
        world_from_odom = self.node.truth[-1][1] @ transform_matrix(
            self.node.buffer.lookup_transform('base_link','odom',Time()).transform)
        display_world_hit = world_from_odom[:3,:3]@hit+world_from_odom[:3,3]
        display_world_goal = world_from_odom[:3,:3]@goal+world_from_odom[:3,3]
        truth_hits = np.array([[s['hit_x'],s['hit_y'],s['hit_z']] for s in rows
                              if s['spot_error_m'] is not None])
        self.check(label+'_display_hit_matches_independent_truth',
                   len(truth_hits)>0 and np.linalg.norm(display_world_hit-truth_hits.mean(axis=0))<.05)
        self.check(label+'_display_goal_matches_requested_point',
                   np.linalg.norm(display_world_goal-desired)<.08)

    def configured_point(self):
        response = self.call(self.point_read,GetParameters.Request(
            names=['offset_right_m','offset_up_m']))
        return tuple(value.double_value for value in response.values)

    def navigation_metrics(self):
        value = summarize(self.node.samples,self.node.resources,self.case,self.node.events)
        active = [s for s in self.node.samples if s['phase'] in ('navigation','injected')]
        value['spot_error_m'] = stats(s['spot_error_m'] for s in active)
        value['beam_display_valid_ratio'] = sum(s['beam_status_valid'] for s in active)/max(len(active),1)
        return value

    def run(self):
        log = (self.out/'simulation.log').open('w')
        try:
            self.pump(.8)
            self.check('isolated_domain', not any(n in self.node.get_node_names() for n in
                ('robot_state_publisher','nav2_orbit','obstacle_guard','illumination_target')))
            self.simulation = subprocess.Popen(['bash', str(PROJECT/'stage_06b_illumination/scripts/run_sim.sh'),
                'gui:=false','rviz:=false'], stdin=subprocess.DEVNULL, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True)
            self.check('ready', self.wait(self.ready,90))
            for server in ('planner_server','controller_server','behavior_server'):
                client = self.node.create_client(GetState,'/'+server+'/get_state')
                active = False
                deadline = time.monotonic()+25
                while time.monotonic()<deadline:
                    if self.call(client,GetState.Request()).current_state.id==3:
                        active = True
                        break
                    self.pump(.2)
                self.check(server+'_active',active)
            self.check('sole_selected_velocity_owner',len(self.node.get_publishers_info_by_topic('/base/selected_cmd_vel'))==1)
            self.check('sole_final_velocity_owner',len(self.node.get_publishers_info_by_topic('/base_controller/cmd_vel_unstamped'))==1)
            self.static_point('positive_offset',.15,.10,change=False)
            self.check('outside_component_rejected',not self.set_point(.26,.10).successful)
            self.check('outside_total_radius_rejected',not self.set_point(.25,.25).successful)
            self.check('nonfinite_rejected',not self.set_point(float('nan'),.10).successful)
            self.check('invalid_updates_do_not_change_target',self.configured_point()==(.15,.10))
            self.static_point('negative_offset',-.12,-.08)
            self.static_point('center_reset',0.,0.)
            self.static_point('orbit_offset',.15,.10)
            self.check('display_shapes_received',self.node.marker_adds>0 and
                {Marker.TRIANGLE_LIST,Marker.LINE_LIST,Marker.ARROW,Marker.SPHERE}.issubset(self.node.marker_types))
            self.check('display_geometry_finite_and_framed',not self.node.marker_problems)

            self.node.phase = 'setup'
            self.obstacle(True)
            self.pump(1.)
            self.check('navigation_inputs_ready',self.wait(self.ready,15))
            response = self.request()
            self.check('orbit_accepted',response.accepted)
            self.node.phase = 'navigation'
            self.node.event('request',request_id=response.request_id)
            self.check('driving',self.wait(self.driving,90))
            self.check('moving_point_change_rejected',not self.set_point(-.10,.05).successful)
            self.check('moving_rejection_preserves_point',self.configured_point()==(.15,.10))
            self.node.phase = 'injected'
            lift = self.call(self.lift,MoveLift.Request(lift_m=.25,duration_sec=4.))
            self.check('moving_lift_accepted',lift.accepted)
            self.check('orbit_completed',self.wait(lambda:self.node.data['orbit'].request_id==response.request_id
                and self.node.data['orbit'].complete,180))
            self.check('obstacle_orbit_success',self.node.data['orbit'].success)
            self.node.phase = 'hold'
            self.hold('offset_endpoint_held')
            self.check('lift_completed',abs(self.node.joints.get('lift_joint',-1)-.25)<.01)
            moving = [s for s in self.node.samples if s['phase']=='injected' and abs(s['linear_mps'] or 0)>.02]
            self.check('lift_overlapped_motion',bool(moving) and
                max(s['lift_joint'] for s in moving)-min(s['lift_joint'] for s in moving)>.10)
            metrics = self.navigation_metrics()
            self.result['metrics'] = metrics
            self.check('navigation_measurement_coverage',metrics['beam_coverage']>.95,False)
            self.check('navigation_target_visible',metrics['target_visible_ratio']>.97,False)
            self.check('navigation_lamp_tracking',metrics['beam']['max'] is not None and metrics['beam']['max']<8.,False)
            self.check('navigation_beam_display',metrics['beam_display_valid_ratio']>.95,False)
            self.check('obstacle_clearance',metrics['min_clearance_m'] is not None and metrics['min_clearance_m']>.10,False)
            self.check('tag_front_only',metrics['max_abs_front_deg'] is not None and metrics['max_abs_front_deg']<44.,False)
            self.check('orbit_radius_uses_tag_center',metrics['endpoint_radius_error_m'] is not None and metrics['endpoint_radius_error_m']<.15,False)
            self.check('requested_finite_sweep',metrics['swept_angle_deg'] is not None and abs(metrics['swept_angle_deg']-50.)<4.,False)

            self.node.phase = 'fault_setup'
            self.check('ready_for_loss_test',self.wait(self.ready,15))
            # Continue away from the obstacle. Reversing toward +15 degrees
            # would put this short trial's goal inside its inflated footprint.
            # The preceding 50-degree arc ends near +25 degrees; explicitly
            # verify headroom before requesting another finite 10-degree arc.
            self.check('loss_test_front_headroom',
                math.degrees(self.node.data['orbit'].front_angle_rad)+10.<38.)
            continuation = self.call(self.orbit,RunOrbit.Request(start=True,radius_m=2.,speed_mps=.12,
                                                                angle_rad=math.radians(10.),direction=1))
            self.check('loss_test_orbit_accepted',continuation.accepted)
            begun = self.wait(lambda:self.driving() or
                (self.node.data['orbit'].request_id==continuation.request_id
                 and self.node.data['orbit'].complete),45)
            self.check('driving_before_source_loss',begun and self.driving())
            self.node.phase = 'source_loss'
            deletes = self.node.marker_deletes
            self.paused = self.fault_pid('target_tracker')
            start = time.monotonic()
            signal_owned(self.paused,signal.SIGSTOP)
            self.check('source_loss_invalidates_beam',self.wait(lambda:not self.node.beam.get('valid',True),2.))
            self.check('source_loss_deletes_markers',self.wait(lambda:self.node.marker_deletes>deletes,1.))
            self.check('source_loss_stops_base',self.wait(self.stopped,3.))
            self.result['source_loss_stop_wall_sec'] = time.monotonic()-start
            self.check('source_loss_stop_within_three_seconds',self.result['source_loss_stop_wall_sec']<3.)
            self.hold('source_loss_held')
            signal_owned(self.paused,signal.SIGCONT)
            self.paused = None
            self.node.phase = 'recovered'
            self.check('beam_recovers',self.wait(self.ready,15))
            self.hold('recovery_does_not_restart')
            self.check('markers_reappear',self.markers_visible())
            self.check('no_viewer_processes',not any(r['viewer_pids'] for r in self.node.resources),False)
            self.result['success'] = all(self.result['checks'].values())
            self.result['outcome'] = 'passed' if self.result['success'] else 'failed'
        except Cancelled as error:
            self.result.update(outcome='cancelled',error=str(error))
        except Exception as error:
            self.result.update(outcome='failed',error=str(error))
            traceback.print_exc()
        finally:
            if self.paused:
                signal_owned(self.paused,signal.SIGCONT)
            self.result.setdefault('metrics',self.navigation_metrics())
            if self.simulation:
                refs = tree_refs(self.simulation.pid)
                if self.orbit.service_is_ready():
                    self.orbit.call_async(RunOrbit.Request(start=False))
                survivors = cleanup(self.simulation,refs)
                self.result['cleanup_survivors'] = survivors
                if survivors:
                    self.result.update(success=False,outcome='failed',error='Cleanup left owned processes')
            log.close()
            self.result['marker_types'] = sorted(self.node.marker_types)
            self.result['marker_problems'] = self.node.marker_problems
            self.node.close()
            self.node.destroy_node()
            atomic_json(self.out/'result.json',self.result)
            print(json.dumps({k:self.result[k] for k in ('success','outcome','checks')},indent=2),flush=True)
        return 0 if self.result['success'] else (130 if self.result['outcome']=='cancelled' else 1)

    def markers_visible(self):
        return bool(self.node.markers and any(m.action==Marker.ADD for m in self.node.markers.markers))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out',required=True)
    parser.add_argument('--domain',type=int,default=164,
                        help='Dedicated ROS domain for this test (default: 164)')
    args = parser.parse_args()
    out = Path(args.out).resolve()
    out.mkdir(parents=True,exist_ok=True)
    if (out/'result.json').exists():
        parser.error('Output already contains a completed trial; choose a new directory')
    if not 0 <= args.domain <= 232:
        parser.error('ROS domain must lie in 0..232')
    # The test never shares the normal Stage 6B ROS/Gazebo session. Refuse an
    # occupied ROS domain before launching anything, and use a fresh transport
    # partition even when a previous test was interrupted.
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['IGN_PARTITION'] = 'lighting_stage6b_test_'+uuid.uuid4().hex[:12]
    rclpy.init(args=[])
    try:
        code = IlluminationTrial(out).run()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__=='__main__':
    main()
