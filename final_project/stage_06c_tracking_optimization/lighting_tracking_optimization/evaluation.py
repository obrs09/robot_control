"""Paired, headless 6B/6C trials with time-aligned independent lamp truth.

This module reuses the 6B measurement implementation, never its beam estimate
as the accuracy ground truth. Each invocation owns one fresh simulation and
records both simulation-time-weighted and ordinary sample statistics.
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
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from lighting_aim_interfaces.msg import AimCommand
from lighting_aim_interfaces.srv import MoveLift
from lighting_orbit_interfaces.srv import RunOrbit
from lighting_evaluation.config import PROJECT
from lighting_evaluation.metrics import stats, summarize
from lighting_evaluation.processes import atomic_json, cleanup, signal_owned, tree_refs
from lighting_evaluation.trial import Trial, Cancelled
from lighting_illumination.headless_test import IlluminationRecorder, IlluminationTrial


def sample_weights(rows):
    """Simulation-time duration represented by each row, including the last.

    Weighting by simulation time avoids giving a slow host or a paused clock
    disproportionate influence. Duplicate/nonmonotonic timestamps get zero.
    A lone sample has no measured duration and gets no weight.
    """
    if len(rows) < 2:
        return [0.] * len(rows)
    differences = [max(0., float(b['sim']) - float(a['sim'])) for a, b in zip(rows, rows[1:])]
    positive = [value for value in differences if value > 0.]
    last = float(np.median(positive)) if positive else 0.
    return differences + [last]


def weighted_stats(values, weights):
    valid = [(float(value), float(weight)) for value, weight in zip(values, weights)
             if value is not None and math.isfinite(value) and math.isfinite(weight) and weight > 0.]
    if not valid:
        return {'count':0, 'duration_sec':0., 'mean':None, 'rms':None, 'p95':None, 'max':None, 'min':None}
    values, weights = np.asarray(valid, dtype=float).T
    order = np.argsort(values)
    cumulative = np.cumsum(weights[order])
    p95 = values[order[min(int(np.searchsorted(cumulative, .95*cumulative[-1])), len(values)-1)]]
    return {'count':len(valid), 'duration_sec':float(weights.sum()),
            'mean':float(np.average(values, weights=weights)),
            'rms':float(np.sqrt(np.average(values*values, weights=weights))),
            'p95':float(p95), 'max':float(values.max()), 'min':float(values.min())}


def phase_metrics(rows, weights=None):
    weights = sample_weights(rows) if weights is None else weights
    if len(weights) != len(rows):
        raise ValueError('Each measurement requires exactly one duration weight')
    duration = sum(weights)
    def ratio(predicate):
        return sum(w for row, w in zip(rows, weights) if predicate(row))/duration if duration else None
    return {'samples':len(rows), 'duration_sec':duration,
            'spot_m':weighted_stats([r['spot_error_m'] for r in rows], weights),
            'angle_deg':weighted_stats([r['beam_deg'] for r in rows], weights),
            'spot_sample_stats_m':stats(r['spot_error_m'] for r in rows),
            'angle_sample_stats_deg':stats(r['beam_deg'] for r in rows),
            'measurement_coverage':ratio(lambda r:r['spot_error_m'] is not None),
            'target_visible_ratio':ratio(lambda r:r['target_visible']),
            'beam_display_valid_ratio':ratio(lambda r:r['beam_status_valid']),
            'linear_speed_mps':weighted_stats([abs(r['linear_mps']) if r['linear_mps'] is not None else None for r in rows],weights),
            'yaw_speed_rps':weighted_stats([abs(r['angular_rps']) if r['angular_rps'] is not None else None for r in rows],weights)}


class TrackingRecorder(IlluminationRecorder):
    def __init__(self, out):
        super().__init__(out)
        self.joint_velocities = {}
        self.tracking = {}
        self.tracking_records = []
        self.diagnostic_file = (out/'tracking_status.jsonl').open('w')
        self.last_diagnostic_log = 0.
        self.create_subscription(AimCommand, '/aim/command', lambda msg:self.assign('aim_command',msg), 10)
        self.create_subscription(Odometry, '/base_controller/odom', lambda msg:self.assign('odom',msg), qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.joint_velocity, 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/tracking/status', self.diagnostic, retained)

    def joint_velocity(self, message):
        self.joint_velocities.update(zip(message.name, message.velocity))

    def diagnostic(self, message):
        self.tracking = json.loads(message.data)
        now = time.monotonic()
        self.tracking_records.append({'wall':now, 'phase':self.phase, **self.tracking})
        if now-self.last_diagnostic_log >= .05:
            self.diagnostic_file.write(json.dumps({'wall':now, 'phase':self.phase,
                'sim':self.get_clock().now().nanoseconds/1e9, **self.tracking}, allow_nan=False)+'\n')
            self.last_diagnostic_log = now

    def write_row(self, name, row):
        if name == 'samples':
            command, odom, aim = (self.data.get(k) for k in ('aim_command','odom','aim'))
            now = self.get_clock().now().nanoseconds
            row.update(command_pan_rad=command.pan_rad if command and command.valid else None,
                command_tilt_rad=command.tilt_rad if command and command.valid else None,
                aim_command_valid=bool(command and command.valid),
                aim_command_limited=bool(command and command.limited),
                reported_aim_error_rad=aim.pointing_error_rad if aim and aim.valid else None,
                command_age_sec=(now-Time.from_msg(command.header.stamp).nanoseconds)/1e9 if command else None,
                odom_linear_mps=odom.twist.twist.linear.x if odom else None,
                odom_yaw_rps=odom.twist.twist.angular.z if odom else None,
                odom_age_sec=(now-Time.from_msg(odom.header.stamp).nanoseconds)/1e9 if odom else None,
                **{j+'_velocity':self.joint_velocities.get(j) for j in ('lift_joint','pan_joint','tilt_joint')})
        super().write_row(name, row)

    def close(self):
        self.diagnostic_file.close()
        super().close()


class TrackingTrial(IlluminationTrial):
    def __init__(self, out, mode, scenario, repeat):
        # Preserve shared measurement and service helpers without constructing
        # a spare ROS node or modifying any earlier stage.
        self.out, self.mode, self.scenario, self.repeat = out, mode, scenario, repeat
        self.case = {'kind':'tracking_optimization', 'scenario':scenario, 'mode':mode,
                     'repeat':repeat, 'radius':2., 'speed':.15, 'angle':50., 'direction':1,
                     'lift':.25, 'max_front_deg':44., 'min_clearance':.10, 'max_beam_deg':8.}
        atomic_json(out/'case.json', self.case)
        self.stop_requested = False
        signal.signal(signal.SIGTERM, self.interrupt)
        signal.signal(signal.SIGINT, self.interrupt)
        self.node = TrackingRecorder(out)
        self.simulation, self.paused = None, None
        self.result = {'case':self.case, 'mode':mode, 'scenario':scenario, 'repeat':repeat,
                       'checks':{}, 'success':False, 'outcome':'failed', 'headless':True,
                       'ros_domain_id':os.environ.get('ROS_DOMAIN_ID'),
                       'ign_partition':os.environ.get('IGN_PARTITION')}
        self.orbit = self.node.create_client(RunOrbit, '/orbit/run')
        self.lift = self.node.create_client(MoveLift, '/mast/move_lift')
        self.reset = self.node.create_client(Trigger, '/navigation/reset_stop')
        self.aim = self.node.create_client(SetBool, '/aim/set_enabled')
        self.estop_reset = self.node.create_client(Trigger, '/reset_emergency_stop')
        self.estop = self.node.create_publisher(Bool, '/emergency_stop', 10)

    def settled(self, label):
        self.node.phase = label+'_settling'
        self.check(label+'_ready', self.wait(self.ready,20))
        self.pump(1.5)
        self.node.phase = label
        self.pump(1.2)
        rows = [r for r in self.node.samples if r['phase']==label]
        metric = phase_metrics(rows)
        self.result.setdefault('phases', {})[label] = metric
        self.check(label+'_coverage', metric['measurement_coverage'] is not None and metric['measurement_coverage']>.95)
        self.check(label+'_spot_within_2cm', metric['spot_m']['max'] is not None and metric['spot_m']['max']<.02)
        self.check(label+'_display_valid', metric['beam_display_valid_ratio']>.95)

    def wait_request(self, request_id, timeout):
        return self.wait(lambda:self.node.data['orbit'].request_id==request_id
                         and self.node.data['orbit'].complete, timeout)

    def orbit_lift(self):
        self.node.phase = 'setup'
        self.obstacle(True)
        self.pump(1.)
        self.check('navigation_ready', self.wait(self.ready,20))
        response = self.request()
        self.check('orbit_accepted', response.accepted)
        self.node.phase = 'navigation'
        self.node.event('request', request_id=response.request_id)
        begun = self.wait(lambda:self.driving() or (self.node.data['orbit'].request_id==response.request_id
            and self.node.data['orbit'].complete),90)
        self.check('driving_before_lift', begun and self.driving())
        self.node.phase = 'injected'
        answer = self.call(self.lift, MoveLift.Request(lift_m=.25, duration_sec=4.))
        self.check('moving_lift_accepted', answer.accepted)
        self.result['lift_requested_duration_sec'] = 4.
        self.result['lift_actual_duration_sec'] = answer.duration_sec
        self.check('orbit_completed', self.wait_request(response.request_id,180))
        self.check('orbit_success', self.node.data['orbit'].success)
        self.node.phase = 'hold'
        self.hold('endpoint_stopped')
        self.check('lift_completed', abs(self.node.joints.get('lift_joint',-1.)-.25)<.01)
        moving = [r for r in self.node.samples if r['phase']=='injected' and abs(r['linear_mps'] or 0.)>.02]
        self.check('lift_overlapped_base_motion', bool(moving) and
            max(r['lift_joint'] for r in moving)-min(r['lift_joint'] for r in moving)>.1)
        active = [r for r in self.node.samples if r['phase'] in ('navigation','injected')]
        metric = phase_metrics(active)
        self.result.setdefault('phases', {})['orbit_lift'] = metric
        navigation = summarize(self.node.samples,self.node.resources,self.case,self.node.events)
        self.result['navigation'] = navigation
        self.check('navigation_measurement_coverage', metric['measurement_coverage']>.95,False)
        self.check('navigation_target_visible', metric['target_visible_ratio']>.97,False)
        self.check('navigation_dynamic_bound', metric['angle_deg']['max'] is not None and metric['angle_deg']['max']<8.,False)
        self.check('navigation_beam_visible', metric['beam_display_valid_ratio']>.95,False)
        self.check('obstacle_clearance', navigation['min_clearance_m'] is not None and navigation['min_clearance_m']>.10,False)
        self.check('front_region', navigation['max_abs_front_deg'] is not None and navigation['max_abs_front_deg']<44.,False)
        self.check('radius_endpoint', navigation['endpoint_radius_error_m'] is not None and navigation['endpoint_radius_error_m']<.15,False)
        self.check('finite_50_degree_arc', navigation['swept_angle_deg'] is not None and abs(navigation['swept_angle_deg']-50.)<4.,False)
        self.result['angle_bins'] = self.angle_bins(active)
        self.settled('final_static')

    def angle_bins(self, active):
        positioned = [r for r in active if r['front_deg'] is not None]
        if not positioned:
            return []
        initial = positioned[0]['front_deg']
        weights = sample_weights(active)
        result = []
        for lower in range(0,50,5):
            indices = [i for i,r in enumerate(active) if r['arc_started'] and r['front_deg'] is not None
                       and lower <= r['front_deg']-initial < lower+5.]
            selected = [active[i] for i in indices]
            result.append({'progress_low_deg':lower, 'progress_high_deg':lower+5,
                           **phase_metrics(selected,[weights[i] for i in indices])})
        return result

    def static_lift(self):
        initial_xy = self.node.truth[-1][1][:2,3].copy()
        for label, target in [('lift_up',.30), ('lift_down',.05)]:
            self.node.phase = label
            answer = self.call(self.lift, MoveLift.Request(lift_m=target, duration_sec=3.))
            self.check(label+'_accepted', answer.accepted)
            self.node.event('lift_request', phase=label, height=target,
                            requested_duration_sec=3., actual_duration_sec=answer.duration_sec)
            self.check(label+'_completed', self.wait(lambda:
                self.node.data['mast'].request_id==answer.request_id
                and self.node.data['mast'].request_complete,30))
            self.check(label+'_success', self.node.data['mast'].request_success)
            self.pump(.3)
            rows = [r for r in self.node.samples if r['phase']==label]
            metric = phase_metrics(rows)
            self.result.setdefault('phases', {})[label] = metric
            self.check(label+'_motion_measured', len(rows)>5 and
                max(r['lift_joint'] for r in rows)-min(r['lift_joint'] for r in rows)>.20)
            self.check(label+'_coverage', metric['measurement_coverage'] is not None and metric['measurement_coverage']>.95,False)
            self.check(label+'_target_visible', metric['target_visible_ratio']>.97,False)
            self.check(label+'_dynamic_bound', metric['angle_deg']['max'] is not None and metric['angle_deg']['max']<8.,False)
            self.check(label+'_beam_visible', metric['beam_display_valid_ratio']>.95,False)
            self.check(label+'_height', abs(self.node.joints.get('lift_joint',-1.)-target)<.01)
            self.settled(label+'_settled')
        self.check('base_remains_stationary', np.linalg.norm(self.node.truth[-1][1][:2,3]-initial_xy)<.01)
        lift_rows = [r for r in self.node.samples if r['phase'] in ('lift_up','lift_down')]
        # Compute each leg separately; concatenate summaries with their real
        # duration weights so the pause between legs never counts as movement.
        self.result['phases']['static_lift'] = aggregate_phases(
            [self.result['phases'][name] for name in ('lift_up','lift_down')], lift_rows)

    def safety(self):
        self.node.phase = 'safety_setup'
        self.obstacle(True)
        self.check('safety_navigation_ready', self.wait(self.ready,20))
        response = self.request()
        self.check('safety_orbit_accepted', response.accepted)
        self.node.phase = 'safety_moving'
        begun = self.wait(lambda:self.driving() or (self.node.data['orbit'].request_id==response.request_id
            and self.node.data['orbit'].complete),90)
        self.check('safety_base_moving', begun and self.driving())
        self.paused = self.fault_pid('target_tracker')
        deletes = self.node.marker_deletes
        self.node.phase = 'source_loss'
        started = time.monotonic()
        signal_owned(self.paused,signal.SIGSTOP)
        self.check('source_loss_invalidates_light', self.wait(lambda:not self.node.beam.get('valid',True),2.))
        self.check('source_loss_clears_markers', self.wait(lambda:self.node.marker_deletes>deletes,1.))
        self.check('source_loss_stops_base', self.wait(self.stopped,3.))
        self.result['stop_response_wall_sec'] = time.monotonic()-started
        self.check('source_loss_stop_under_3s', self.result['stop_response_wall_sec']<3.)
        self.hold('source_loss_hold')
        signal_owned(self.paused,signal.SIGCONT)
        self.paused = None
        self.node.phase = 'source_recovery'
        self.check('source_recovery', self.wait(self.ready,20))
        self.hold('source_recovery_no_restart')
        self.check('recovered_markers', self.markers_visible())
        # Emergency stop still has authority over any predictive command and
        # requires an explicit re-enable after reset, as in earlier stages.
        self.node.phase = 'emergency_stop'
        self.estop.publish(Bool(data=True))
        self.check('emergency_mast_manual',self.wait(lambda:self.node.data['mast'].emergency_stopped
                                                  and self.node.data['mast'].mode=='manual',3.))
        self.hold('emergency_base_hold')
        self.check('emergency_reset', self.call(self.estop_reset,Trigger.Request()).success)
        self.pump(.5)
        self.check('reset_does_not_enable_aim',self.node.data['mast'].mode=='manual')
        self.check('explicit_enable',self.call(self.aim,SetBool.Request(data=True)).success)
        self.check('explicit_enable_recovers',self.wait(self.ready,20))
        self.hold('explicit_enable_no_base_restart')

    def validate_commands(self):
        import yaml
        from ament_index_python.packages import get_package_share_directory
        limits = yaml.safe_load((Path(get_package_share_directory('lighting_description'))/'config/robot.yaml').read_text())['joints']
        commands = [r for r in self.node.samples if r['aim_command_valid']]
        self.check('commands_observed',bool(commands),False)
        self.check('aim_commands_finite_and_within_limits',all(
            r[field] is not None and math.isfinite(r[field]) and limits[joint]['lower']<=r[field]<=limits[joint]['upper']
            for r in commands for field,joint in [('command_pan_rad','pan_joint'),('command_tilt_rad','tilt_joint')]),False)
        self.check('feedback_joint_positions_within_limits',all(
            r[joint] is None or limits[joint]['lower']-.01<=r[joint]<=limits[joint]['upper']+.01
            for r in self.node.samples for joint in limits),False)
        self.check('finite_marker_geometry',not self.node.marker_problems,False)
        if self.mode == 'optimized':
            self.check('optimizer_diagnostics_received',bool(self.node.tracking_records),False)
            self.check('predictive_mode_observed',any(r.get('mode')=='predictive' for r in self.node.tracking_records),False)

    def run(self):
        log = (self.out/'simulation.log').open('w')
        owned = {}
        try:
            self.pump(.8)
            self.check('isolated_domain', not any(name in self.node.get_node_names() for name in
                ('robot_state_publisher','nav2_orbit','obstacle_guard','illumination_target','aim_controller')))
            self.simulation = subprocess.Popen(['bash',str(PROJECT/'stage_06c_tracking_optimization/scripts/run_sim.sh'),
                'mode:='+self.mode,'gui:=false','rviz:=false'], stdin=subprocess.DEVNULL,
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            self.check('ready',self.wait(self.ready,90))
            for ref in tree_refs(self.simulation.pid): owned[(ref['pid'],ref['start_ticks'])] = ref
            for server in ('planner_server','controller_server','behavior_server'):
                client = self.node.create_client(GetState,'/'+server+'/get_state')
                self.check(server+'_active',self.wait(lambda:self.call(client,GetState.Request()).current_state.id==3,25))
            self.check('sole_aim_command_owner',len(self.node.get_publishers_info_by_topic('/aim/command'))==1)
            self.check('sole_mast_command_owner',len(self.node.get_publishers_info_by_topic('/mast_controller/joint_trajectory'))==1)
            self.check('sole_final_base_command_owner',len(self.node.get_publishers_info_by_topic('/base_controller/cmd_vel_unstamped'))==1)
            self.settled('initial_static')
            getattr(self,self.scenario)()
            self.validate_commands()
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
            if self.simulation:
                for ref in tree_refs(self.simulation.pid): owned[(ref['pid'],ref['start_ticks'])] = ref
                if self.orbit.service_is_ready(): self.orbit.call_async(RunOrbit.Request(start=False))
                survivors = cleanup(self.simulation,list(owned.values()))
                self.result['cleanup_survivors'] = survivors
                if survivors:
                    self.result.update(success=False,outcome='failed',error='Cleanup left owned processes')
            log.close()
            self.result['resources'] = {'cpu_core_percent':stats(r['cpu_core_percent'] for r in self.node.resources[1:]),
                'rss_mib':stats(r['rss_mib'] for r in self.node.resources),
                'viewer_process_seen':any(r['viewer_pids'] for r in self.node.resources)}
            self.result['measurement'] = 'Gazebo world base truth + same-time joint TF + world x=3 plane; not production beam status'
            self.result['sample_count'] = len(self.node.samples)
            self.result['tracking_modes'] = {name:sum(r.get('mode')==name for r in self.node.tracking_records)
                for name in sorted({str(r.get('mode','unknown')) for r in self.node.tracking_records})}
            self.node.close()
            self.node.destroy_node()
            atomic_json(self.out/'result.json',self.result)
            print(json.dumps({k:self.result[k] for k in ('mode','scenario','repeat','success','outcome','checks')},indent=2),flush=True)
        return 0 if self.result['success'] else (130 if self.result['outcome']=='cancelled' else 1)


def aggregate_phases(phases, rows):
    """Combine movement legs without assigning weight to their intervening hold."""
    result = {'samples':sum(p['samples'] for p in phases),
              'duration_sec':sum(p['duration_sec'] for p in phases),
              'spot_sample_stats_m':stats(r['spot_error_m'] for r in rows),
              'angle_sample_stats_deg':stats(r['beam_deg'] for r in rows)}
    for key in ('spot_m','angle_deg'):
        included = [p[key] for p in phases if p[key]['duration_sec']>0. and p[key]['mean'] is not None]
        duration = sum(p['duration_sec'] for p in included)
        result[key] = {'count':sum(p['count'] for p in included), 'duration_sec':duration,
                       'mean':sum(p['mean']*p['duration_sec'] for p in included)/duration if duration else None,
                       'rms':math.sqrt(sum(p['rms']**2*p['duration_sec'] for p in included)/duration) if duration else None,
                       # A pooled p95 cannot be reconstructed from per-leg p95s.
                       'p95':None, 'max':max((p['max'] for p in included),default=None),
                       'min':min((p['min'] for p in included),default=None)}
    for key in ('measurement_coverage','target_visible_ratio','beam_display_valid_ratio'):
        result[key] = sum(p[key]*p['duration_sec'] for p in phases if p[key] is not None)/result['duration_sec'] if result['duration_sec'] else None
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',required=True)
    parser.add_argument('--mode',choices=['baseline','optimized'],required=True)
    parser.add_argument('--scenario',choices=['orbit_lift','static_lift','safety'],required=True)
    parser.add_argument('--repeat',type=int,default=1,help='Repeat label, one fresh trial per invocation')
    parser.add_argument('--domain',type=int,default=165)
    args = parser.parse_args()
    if not 0 <= args.domain <= 232: parser.error('ROS domain must be within 0..232')
    if args.repeat < 1: parser.error('Repeat label must be positive')
    out = Path(args.out).resolve()
    out.mkdir(parents=True,exist_ok=True)
    if any((out/name).exists() for name in ('result.json','samples.csv','simulation.log')):
        parser.error('Trial directory must be new; earlier evidence is never overwritten')
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['IGN_PARTITION'] = 'lighting_stage6c_test_'+uuid.uuid4().hex[:12]
    rclpy.init(args=[])
    try:
        result = TrackingTrial(out,args.mode,args.scenario,args.repeat).run()
    finally:
        if rclpy.ok(): rclpy.shutdown()
    raise SystemExit(result)


if __name__=='__main__': main()
