"""Shared competition sequencer. Both MuJoCo and ROS implement the IO methods below."""
from dataclasses import dataclass, field
import math

import numpy as np
from lab6_vacuum.stack import stack_item
from .lab5_math import normalize_angle
from .navigation import CircularFieldClearance, FieldClearance, FieldPlanner, Follower
from .route import RouteFollower


@dataclass
class BaseSample:
    pose: np.ndarray
    stationary: bool
    stamp: float  # increasing odometry sample time in seconds
    tag_stamps: dict = field(default_factory=dict)  # accepted capture times on the odometry clock
    odom_pose: np.ndarray = None  # uncorrected wheel pose for relative base tests
    relative_tag: dict = None  # short-range visual tracking, separate from global fixes


@dataclass
class Staging:
    count: int = 0
    phase: str = 'source'
    since: float = 0.
    picked: list = field(default_factory=list)
    layers: list = field(default_factory=list)
    cutover: bool = False
    arrival_count: int = None


class Mission:
    def __init__(self, course, io, receipt_mode=None):
        self.course, self.io = course, io
        self.cfg = course.mobile
        self.receipt_mode = None if course.base_only else (receipt_mode or self.cfg['receipt_mode'])
        if course.route:
            circular = self.cfg.get('corner_cut_m') or self.cfg.get('straight_test')
            field = CircularFieldClearance(course) if circular else FieldClearance(course)
            self.follower = RouteFollower(field,self.cfg)
        else:
            self.follower = Follower(FieldPlanner(course),self.cfg)
        self.phase, self.station, self.reason = 'IDLE',None,''
        self.dispatched = {name:0 for name in course.order}
        self.received = {name:0 for name in course.order}
        self.events = []
        self.history = {name:[] for name in course.order}
        self.staging = {name: Staging() for name in course.order
                        if not course.base_only and course.stations[name]['stage_at_start']}
        self.crossed = False
        self.initial_counter = None
        self.measured_s = None
        self.finish_count = None
        self.still_since = None
        self.last_xy = None
        self.leg = 0
        self.load_item = None
        self.obstacle_state = 'CLEAR'
        self.ir_since = None

    def record(self, now, event, **extra):
        self.events.append({'t':round(float(now),3),'event':event,'station':self.station,**extra})

    def change(self, phase, now):
        self.phase, self.since = phase,now
        self.record(now,phase)

    def start(self, now):
        if self.phase != 'IDLE':
            raise ValueError('This run has already started')
        self.start_time = now
        if self.course.base_only:
            self.record(now, 'base_only_test', dock_dwell_s=self.cfg.get('base_test_dwell_s', 2.0))
            if self.cfg.get('straight_test'):
                self.record(now, 'straight_test', distance='map_lane', corner_cut_m=0., avoidance='side_steer')
        self.change('WAIT_BASE',now)

    def abort(self, now, reason):
        self.io.drive(0.,0.,False)
        if self.phase not in ('ABORTED','FINISHED'):
            if not self.course.base_only:
                self.io.cancel()
            self.reason = str(reason)
            self.change('ABORTED',now)
            self.record(now,'reason',detail=self.reason)

    def begin_leg(self, sample, now):
        self.station = self.course.order[self.leg] if self.leg < len(self.course.order) else None
        goal = self.course.stations[self.station]['dock_pose'] if self.station else self.course.finish
        if self.course.route:
            self.follower.begin(self.course.route.legs[self.leg],now)
        else:
            self.follower.set_goal(sample.pose, goal)
        self.still_since = None
        self.last_xy = sample.pose[:2].copy()
        self.leg_start = now
        self.change('DRIVE',now)

    def dock_ok(self, sample):
        diff = self.follower.goal - sample.pose
        return (np.linalg.norm(diff[:2]) <= self.cfg['dock_xy_tol_m']*1.35 and
                abs(normalize_angle(diff[2])) <= math.radians(self.cfg['dock_yaw_tol_deg']*1.35))

    def staging_lease(self, name):
        stage = self.staging.get(name)
        return bool(stage and self.phase not in ('IDLE','WAIT_BASE','ABORTED','FINISHED')
                    and stage.count < 4 and (not stage.cutover or stage.phase != 'source'))

    def loading_lease(self, name):
        if name != self.station:
            return False
        if self.phase == 'WAIT_STAGE':
            stage = self.staging[name]
            return stage.cutover and (self.receipt_mode != 'sensor' or stage.arrival_count is not None)
        return self.phase in ('ACQUIRE','TRANSFER','RECEIPT')

    def released(self, now):
        self.dispatched[self.station] += 1
        self.history[self.station].append(self.target.copy())
        self.record(now, 'released', count=self.dispatched[self.station])
        self.change('RECEIPT', now)

    def advance_staging(self, now):
        for name, stage in self.staging.items():
            if stage.count == 4 or (stage.cutover and stage.phase == 'source'):
                continue
            slot = stage.count
            timeout = self.cfg['pick_timeout_s'] if stage.phase == 'moving' else self.cfg['target_timeout_s']
            if now-stage.since > timeout:
                raise RuntimeError(f'{name}: stack layer {slot+1} timed out during {stage.phase}')
            if stage.phase == 'source':
                source = self.io.target(name, stage.picked, stage.since)
                if source is not None and self.io.start_stage(name, source, slot):
                    stage.picked.append(source.copy())
                    stage.phase, stage.since = 'moving', now
                    self.record(now,'stage_pick',station=name,layer=slot+1,xyz=source.tolist())
            elif stage.phase == 'moving':
                outcome = self.io.result(name)
                if outcome is None:
                    continue
                if outcome == 'diverted':
                    if not self.loading_lease(name) or self.phase != 'WAIT_STAGE':
                        raise RuntimeError(f'{name}: unexpected chute diversion')
                    self.target = stage.picked[-1]
                    self.load_item = None
                    self.baseline = stage.arrival_count
                    stage.phase = 'source'
                    self.record(now, 'stage_diverted', xyz=self.target.tolist(), completed_layers=stage.count)
                    self.released(now)
                    continue
                if outcome != 'ok':
                    raise RuntimeError(f'{name}: staging failed: {outcome}')
                stage.phase, stage.since = 'clear_source', now
            else:
                source = stage.picked[-1]
                if not self.io.source_cleared(name, source, stage.since):
                    continue
                stage.count += 1
                st = self.course.stations[name]
                item = stack_item(name, st, stage.count, source)
                stage.layers.append(item)
                evidence = 'source_cleared' if st['target_mode']=='stereo' else 'command_completed'
                self.record(now,'staged',station=name,evidence=evidence,**item)
                stage.phase, stage.since = 'source', now

    def tick(self, now):
        if self.phase in ('IDLE','FINISHED','ABORTED'):
            self.io.drive(0.,0.,False)
            return
        try:
            self._tick(now)
        except Exception as exc:
            self.abort(now,exc)

    def _tick(self, now):
        sample = self.io.base()
        if self.cfg.get('straight_test') and self.obstacle_state not in (
                'CLEAR','IR','SIDE_LEFT','SIDE_RIGHT','EDGE_LEFT','EDGE_RIGHT'):
            raise RuntimeError('Physical bumper pressed' if self.obstacle_state=='CONTACT' else 'Invalid obstacle state')
        if self.phase == 'WAIT_BASE':
            self.io.drive(0.,0.,False)
            ready = self.receipt_mode!='sensor' or self.io.counter() is not None
            if sample is not None and ready:
                if not self.course.base_only:
                    self.initial_counter=self.io.counter()
                self.begin_leg(sample,now)
                for name, stage in self.staging.items():
                    stage.since = now
                    self.record(now,'staging_started',station=name)
            elif now-self.since > 10:
                raise RuntimeError('Missing mobile localization, bumper heartbeat or initial receiving count')
            return
        if sample is None:
            raise RuntimeError('Lost fresh mobile localization')
        if self.cfg.get('straight_test') and self.phase == 'DRIVE':
            self.follower.ir_state = self.obstacle_state
            if self.obstacle_state == 'IR':
                pivot = self.follower.front_detour(sample,now)
                if pivot is not None:
                    self.follower.ir_state = pivot
            if self.follower.ir_state == 'IR':
                self.io.drive(0.,0.,False)
                first = self.ir_since is None
                if first:
                    self.ir_since = self.ir_report = now
                    self.follower.stopped_at = None
                if first or now >= self.ir_report:
                    f = self.follower
                    step = f.leg[f.index]
                    data = dict(number=step.number, command=step.kind, paused_s=round(now-self.ir_since,2))
                    if step.kind == 'forward_m':
                        axis = np.array([math.cos(step.start[2]), math.sin(step.start[2])])
                        data.update(target_m=step.value,
                                    remaining_m=round(float((step.end[:2]-sample.pose[:2]) @ axis),4))
                        if f.active == step.number and sample.odom_pose is not None:
                            data['wheel_m'] = round(float((sample.odom_pose[:2]-f.origin[:2]) @ f.wheel_axis),4)
                    self.record(now,'ir_pause' if first else 'ir_blocked',**data)
                    self.ir_report = now + 2.
                if now-self.ir_since >= self.cfg.get('ir_pause_timeout_s',self.cfg['nav_timeout_s']):
                    raise RuntimeError('Persistent IR obstruction at step %d. Check the last ir_blocked reading.' %
                                       self.follower.leg[self.follower.index].number)
                return
            if self.ir_since is not None:
                paused = now-self.ir_since
                self.follower.since += paused
                if hasattr(self.follower,'turn_progress_at'):
                    self.follower.turn_progress_at += paused
                self.ir_since = None
                self.record(now,'ir_resume',number=self.follower.leg[self.follower.index].number,
                            paused_s=round(paused,3))
        if self.phase == 'BASE_HOLD':
            self.io.drive(0.,0.,False)
            if not sample.stationary or not self.dock_ok(sample):
                raise RuntimeError('Vehicle moved during base-only dock hold')
            held = sample.stamp - self.hold_start
            if held >= self.cfg.get('base_test_dwell_s', 2.0):
                self.record(now, 'base_test_departed', held_s=round(held,3))
                self.leg += 1
                self.begin_leg(sample,now)
            return
        if self.phase not in ('DRIVE','SETTLE') and (not self.dock_ok(sample) or not sample.stationary):
            raise RuntimeError('Vehicle moved during loading')
        stage = self.staging.get(self.station)
        if (stage and self.course.stations[self.station].get('stage_until_docked', False)
                and self.phase == 'SETTLE' and self.still_since is not None and sample.stationary
                and self.dock_ok(sample) and sample.stamp-self.still_since >= self.cfg['stationary_s']
                and stage.count < 4):
            stage.cutover = True
            stage.arrival_count = self.io.counter()
            self.record(now, 'stage_cutover', completed_layers=stage.count, active_phase=stage.phase)
        if self.phase == 'WAIT_STAGE' and stage.cutover and stage.arrival_count is None:
            stage.arrival_count = self.io.counter()
        self.advance_staging(now)
        if self.phase in ('DRIVE','SETTLE'):
            if self.station is None and not self.crossed and self.course.crossed(self.last_xy,sample.pose[:2]):
                self.crossed = True
                self.measured_s=round(now-self.start_time,3)
                final=None if self.course.base_only else self.io.counter()
                if self.receipt_mode=='sensor' and final is not None:
                    self.finish_count=final-self.initial_counter
                    if not 0<=self.finish_count<=12:
                        raise RuntimeError('Invalid receiving count at finish')
                penalty=None if self.finish_count is None else (12-self.finish_count)*30
                self.record(now,'crossed_finish_line',measured_s=self.measured_s,
                            received=self.finish_count,penalty_s=penalty,
                            final_s=None if penalty is None else self.measured_s+penalty)
            self.last_xy = sample.pose[:2].copy()
            started = self.follower.since if self.course.route else self.leg_start
            if now-started > self.cfg['nav_timeout_s']:
                raise RuntimeError('Navigation or settling timed out')
            if self.phase == 'DRIVE':
                if self.course.route:
                    v,w,arrived = self.follower.command(sample,now,self.record)
                    if self.cfg.get('straight_test') and self.obstacle_state=='IR':
                        # Front-light clearance is mandatory for translation.
                        v=0.
                        if not self.follower.ir_state.startswith('FRONT_'):
                            w=0.
                else:
                    v,w,arrived = self.follower.velocity(sample.pose)
                self.io.drive(v,w,not arrived and (v != 0. or w != 0.))
                if arrived:
                    self.change('SETTLE',now)
                return
            self.io.drive(0.,0.,False)
            if not self.dock_ok(sample):
                self.still_since = None
                if not self.course.route:
                    self.follower.set_goal(sample.pose, self.follower.goal)
                self.change('DRIVE', now)
            elif not sample.stationary:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = sample.stamp
            elif sample.stamp-self.still_since >= self.cfg['stationary_s']:
                if self.station is None:
                    if not self.crossed:
                        raise RuntimeError('Finish target reached without crossing the finish segment')
                    if (self.course.finish_clearance and
                            self.course.finish_progress(sample.pose[:2]) < self.course.finish_clearance):
                        raise RuntimeError('The stopped vehicle has not cleared the finish tape')
                    self.change('FINISHED',now)
                else:
                    self.record(now,'docked',pose=sample.pose.tolist())
                    if self.course.base_only:
                        self.hold_start = sample.stamp
                        self.change('BASE_HOLD',now)
                    else:
                        self.change('WAIT_STAGE' if self.staging_lease(self.station) else 'ACQUIRE',now)
            return
        self.io.drive(0.,0.,False)
        if self.phase == 'WAIT_STAGE':
            if not self.staging_lease(self.station):
                self.change('ACQUIRE',now)
        elif self.phase == 'ACQUIRE':
            if now-self.since > self.cfg['target_timeout_s']:
                raise RuntimeError('No fresh reachable target, receipt baseline, or station action server')
            baseline = self.io.counter()
            if self.receipt_mode == 'sensor' and baseline is None:
                return
            stage = self.staging.get(self.station)
            loose_first = stage is not None and stage.cutover and len(stage.picked) < 4
            item = stage.layers[-1] if stage and stage.layers and not loose_first else None
            excluded = stage.picked if stage is not None else self.history[self.station]
            self.target = np.asarray(item['top_m']) if item else self.io.target(self.station,excluded,self.since)
            if self.target is None:
                return
            memory_next = bool(loose_first and stage.layers and len(stage.picked)==3
                               and not self.course.stations[self.station].get('park_between_drops',True))
            if memory_next:
                started = self.io.start_pick(self.station,self.target,item,next_from_stack=True)
            else:
                started = self.io.start_pick(self.station,self.target,item)
            if started:
                self.load_item = item
                if loose_first:
                    stage.picked.append(self.target.copy())
                self.baseline = baseline
                self.record(now,'target',xyz=self.target.tolist(),item_id=item['item_id'] if item else None,
                            layer=item['layer'] if item else None,source='stack_memory' if item else 'table',
                            next_from_stack=memory_next)
                self.change('TRANSFER',now)
        elif self.phase == 'TRANSFER':
            outcome = self.io.result(self.station)
            if outcome is None:
                if now-self.since > self.cfg['pick_timeout_s']:
                    raise RuntimeError('Vacuum pick action timed out')
                return
            if outcome != 'ok':
                raise RuntimeError(outcome)
            self.released(now)
        elif self.phase == 'RECEIPT':
            if self.receipt_mode == 'sensor':
                value = self.io.counter()
                if value is not None and value != self.baseline:
                    if value != self.baseline+1:
                        raise RuntimeError('Unexpected receiving-counter jump or reset')
                    self.received[self.station] += 1
                    self.record(now,'received',count=self.received[self.station])
                elif now-self.since > self.cfg['receipt_timeout_s']:
                    if self.station in self.staging:
                        remaining = [item['item_id'] for item in self.staging[self.station].layers]
                        self.record(now,'stack_uncertain',remaining=remaining)
                    if value is None or self.cfg.get('on_unconfirmed','stop')!='continue':
                        raise RuntimeError('No receiving evidence after release')
                    self.record(now,'unconfirmed_release')
                    if self.station in self.staging:
                        # The unobserved top might still be in place. Leave this stack intact.
                        self.leg += 1
                        self.begin_leg(sample,now)
                        return
                else:
                    return
            if self.load_item is not None:
                item = self.staging[self.station].layers.pop()
                evidence = 'received' if self.receipt_mode=='sensor' else 'command_completed'
                self.record(now,'unstacked',evidence=evidence,**item)
            if self.dispatched[self.station] == 4:
                self.leg += 1
                self.begin_leg(sample,now)
            else:
                self.change('ACQUIRE',now)
