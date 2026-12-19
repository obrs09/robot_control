"""Run a fresh physical RGB-D follow per participant and route with the 8D estimator."""
import argparse
import json
import math
import signal
import sys
import time
import traceback
import uuid
from functools import partial

import numpy as np
import rclpy
from std_srvs.srv import Trigger
from lighting_evaluation.processes import atomic_json
from lighting_person_detection.measurement import metrics, signed_sweep
from lighting_person_follow.config import STAGE as WALK_STAGE
from lighting_person_follow.walk import DURATION
from lighting_person_variation.people import PEOPLE, STAGE, standing_hull
from lighting_person_variation.scoring import FROZEN_PROFILE, frozen_inputs, summarize

sys.path.insert(0, str(WALK_STAGE / 'tests'))
from run_trials import FollowTrial, Trial
from observer_follow import FollowObserver


class TransferObserver(FollowObserver):
    def __init__(self, out, person):
        super().__init__(out)
        self.person_id = person

    def subject_hull(self):
        return standing_hull(self.person_id)


class TransferTrial(FollowTrial):
    def __init__(self, out, case, person, inputs):
        Trial.__init__(self, out, partial(TransferObserver, person=person), STAGE,
                       [f'walk:={case}', f'person:={person}', 'auto_walk:=false'])
        self.case = case
        self.automatic = False
        self.walk = self.node.create_client(Trigger, '/person_fixture/start_walk')
        self.result.update(stage='8E', case=case, participant=person, profile_sha256=FROZEN_PROFILE,
                           frozen_inputs=inputs, appearance=PEOPLE[person])

    def run(self):
        n = self.node
        # Always start the fixture, even if this person's shape never obtains a lock.
        self.start_simulation(ready=lambda: n.info is not None and n.body_world_latest() is not None
                              and n.joints and n.rgbd and n.status and n.aim and n.lamp)
        self.wait(lambda: self.walk.service_is_ready() and n.fixture.get('phase') == 'waiting'
                  and all(n.count_subscribers('/person_fixture/'+k) for k in ('walk_x','walk_y','turn_rate')),
                  18, 'walking fixture bridges')
        # Equal pre-roll for all participants; independent of perception quality.
        self.hold(2.0)
        start, end = self.exercise()
        self.result.update(interval_ns=[start,end], duration_s=(end-start)/1e9)
        rows = n.follow_rows(self.case, start, end)
        for row in rows:
            if row['valid']:
                obs = n.rgbd[row['stamp_ns']]
                row['estimator_method'] = obs['method']
                row['range_bias_cm'] = 100*(math.dist(row['measured_xyz'][:2],row['base_xy']) - row['distance_m'])
        with (self.out / 'frames.jsonl').open('w') as f:
            for row in rows:
                f.write(json.dumps(row, allow_nan=False)+'\n')
        self.result.update(summarize(rows), landmark_height_m=n.reference_height)
        hull = n.subject_hull()
        self.result['standing_extents_m'] = dict(zip(('depth','width','height'), np.ptp(hull,axis=0).tolist()))
        self.result['detection'] = metrics(rows, 100_000_000)['all']
        self.check('complete_10hz_interval', len(rows)>=math.floor((end-start)/100_000_000)
                   and rows[0]['stamp_ns']-start<=102_000_000 and end-rows[-1]['stamp_ns']<=102_000_000)
        self.check('live_8d_estimator', all(r['estimator_method']=='torso_profile' and r['rgb_depth_dt_ns']==0
                                          for r in rows if r['valid']))
        nodes = lambda name: {t for t,_ in n.get_subscriber_names_and_types_by_node(name,'/')}
        seen = nodes('rgbd_person_localizer')
        required = {'/tf','/person/detections','/base_camera/depth/image_raw','/base_camera/depth/camera_info',
                    '/base_camera/vision/camera_info'}
        self.check('localizer_has_only_observations', required<=seen<=required|{'/tf_static','/clock','/parameter_events'})
        followers = nodes('rgbd_person_follower') - {'/parameter_events'}
        self.check('measured_position_drives_follow_and_aim',
                   followers=={'/clock','/person/rgbd/position','/orbit360/map_pose','/control/emergency_stopped','/navigation/status'}
                   and {p.node_name for p in n.get_publishers_info_by_topic('/orbit360/reference')}=={'rgbd_person_follower'}
                   and {p.node_name for p in n.get_publishers_info_by_topic('/person/rgbd/position')}=={'rgbd_person_localizer'}
                   and {p.node_name for p in n.get_publishers_info_by_topic('/base/selected_cmd_vel')}=={'rgbd_person_follower'}
                   and all('/orbit360/reference' in nodes(course) for course in ('camera_gimbal_servo','aim_controller')))
        self.check('truth_only_for_scoring', all({p.node_name for p in n.get_subscriptions_info_by_topic(t)}=={n.get_name()}
              for t in ('/sim/ground_truth','/model/participant/pose','/orbit360/scene')))
        self.check('frozen_before_and_after', self.result['frozen_inputs']==frozen_inputs())
        human = np.array([r['body_xy'] for r in rows])
        turn = signed_sweep([r['body_yaw'] for r in rows])
        leg_excursion = min(np.ptp([r[k+'_rad'] for r in rows]) for k in ('left_leg','right_leg'))
        self.check('complete_scripted_walk', np.linalg.norm(np.diff(human,axis=0),axis=1).sum()>3
                   and leg_excursion>.21 and ((abs(turn)<1.5 and np.ptp(human[:,1])<.045) if self.case=='straight'
                   else (86<turn<94 and np.ptp(human[:,1])>2.6)), float(turn))
        print('Recorded',self.result['frames'],'frames, valid',self.result['valid_rgbd_frames'],
              'distance RMS cm',round(self.result['errors']['distance_error_cm']['rms'],2),flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--person',choices=['all',*PEOPLE],default='all')
    parser.add_argument('--case',choices=['both',*DURATION],default='both')
    parser.add_argument('--resume', help='Existing run ID under artifacts/runs')
    args = parser.parse_args()
    directory = STAGE / 'artifacts/runs'
    if args.resume and (not args.resume.isascii() or not args.resume.replace('-','').isalnum()):
        parser.error('Invalid run ID')
    root = directory / (args.resume or (time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]))
    if args.resume and not root.is_dir():
        parser.error('Run to resume does not exist')
    root.mkdir(parents=True,exist_ok=bool(args.resume))
    inputs = frozen_inputs()
    people = list(PEOPLE) if args.person=='all' else [args.person]
    cases = list(DURATION) if args.case=='both' else [args.case]
    print('Run',root,flush=True)
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    for person in people:
        for case in cases:
            out = root / person / case
            result = out / 'result.json'
            if args.resume and result.is_file():
                past = json.loads(result.read_text())
                if past.get('success') and past['frozen_inputs']==inputs and past['appearance']==PEOPLE[person]:
                    continue
                if past.get('success'):
                    raise ValueError('Cannot mix different configurations in a resumed run')
            out.mkdir(parents=True, exist_ok=True)
            print(person,case,flush=True)
            rclpy.init(args=[])
            trial = TransferTrial(out,case,person,inputs)
            try:
                try:
                    trial.run()
                finally:
                    trial.close()
                trial.result['success'] = True
            except Exception as exc:
                trial.result['error'] = str(exc)
                traceback.print_exc()
            finally:
                if rclpy.ok():
                    rclpy.shutdown()
                atomic_json(result,trial.result)
            if not trial.result['success']:
                return 1
    from lighting_person_variation.publish import publish
    publish(root, people, cases)
    return 0


if __name__=='__main__':
    sys.exit(main())
