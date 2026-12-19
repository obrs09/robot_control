from argparse import Namespace
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for folder in ('', 'src/lab7_competition', 'src/lab6_pick_place'):
    sys.path.insert(0,str(ROOT/folder))
import run_lab7
from lab6_vacuum.stack import can_divert, stack_item, stack_transfer_allowed
from lab7_competition.course import Course
from lab7_competition.mission import BaseSample, Mission
from lab7_competition.navigation import CircularFieldClearance
from lab7_competition.route import route_points


class DockIO:
    def __init__(self, st):
        self.st = st
        self.stamp, self.count, self.outcome = 11., 0, None
        self.stationary = True
        self.sent = []

    def base(self):
        return BaseSample(self.st['dock_pose'].copy(),self.stationary,self.stamp)

    def counter(self):
        return self.count

    def drive(self, v, w, enabled):
        assert (v,w,enabled) == (0.,0.,False)

    def result(self, name):
        return self.outcome

    def source_cleared(self, name, source, after):
        return True

    def target(self, name, excluded, after):
        return np.array(self.st['slots_m'][len(excluded)])

    def start_pick(self, name, target, item=None, next_from_stack=False):
        self.sent.append((item,next_from_stack))
        self.outcome = None
        return True

    def start_stage(self, *args):
        raise AssertionError('Attempted to start another layer after docking')

    def cancel(self):
        pass


class RaceV2Tests(unittest.TestCase):
    def setUp(self):
        self.course = Course(ROOT/'race_v2.yaml')
        self.st = self.course.stations['a']
        self.io = DockIO(self.st)
        self.m = Mission(self.course,self.io,'sensor')
        self.m.staging = {'a':self.m.staging['a']}
        self.stage = self.m.staging['a']
        self.m.start_time = self.m.since = self.m.leg_start = 0.
        self.m.station, self.m.phase, self.m.still_since = 'a','SETTLE',10.
        self.m.follower.begin(self.course.route.legs[0],0.)
        self.m.last_xy = self.st['dock_pose'][:2].copy()

    def partial(self):
        self.stage.phase, self.stage.since, self.stage.count = 'moving', 10., 1
        self.stage.picked = [np.array(x) for x in self.st['slots_m'][:2]]
        self.stage.layers = [stack_item('a',self.st,1,self.stage.picked[0])]

    def tick(self, t):
        self.io.stamp = t
        self.m.tick(t)
        return self.m.phase

    def test_held_cube_arrives_before_action_ack_then_table_and_memory(self):
        self.partial()
        self.assertEqual(self.tick(11),'WAIT_STAGE')
        self.assertTrue(self.m.loading_lease('a'))
        self.assertFalse(self.m.loading_lease('b'))
        self.io.count, self.io.outcome = 1,'diverted'
        self.assertEqual(self.tick(12),'ACQUIRE')
        self.assertEqual(self.m.received['a'],1)
        for count in (2,3,4):
            self.assertEqual(self.tick(2*count+10),'TRANSFER')
            self.io.count, self.io.outcome = count,'ok'
            self.assertEqual(self.tick(2*count+10.5),'RECEIPT')
            self.tick(2*count+11)
        self.assertEqual(self.m.dispatched['a'],4)
        self.assertEqual(self.m.received['a'],4)
        self.assertEqual(self.stage.layers,[])
        self.assertEqual([x[1] for x in self.io.sent],[False,True,False])
        self.assertEqual([x[0]['layer'] if x[0] else None for x in self.io.sent],[None,None,1])

    def test_already_descending_finishes_exactly_one_layer(self):
        self.partial()
        self.assertEqual(self.tick(11),'WAIT_STAGE')
        self.io.outcome = 'ok'
        self.tick(12)
        self.assertEqual(self.tick(13),'ACQUIRE')
        self.assertEqual([x['layer'] for x in self.stage.layers],[1,2])
        self.assertEqual(self.m.dispatched['a'],0)
        self.assertFalse(self.m.staging_lease('a'))
        self.assertFalse(can_divert('at_release'))
        self.assertTrue(can_divert('near_place'))

    def test_dock_before_first_pick_and_missing_receipt(self):
        self.stage.since = 10.
        self.assertEqual(self.tick(11),'ACQUIRE')
        self.assertEqual(self.tick(12),'TRANSFER')
        self.io.outcome = 'ok'
        self.assertEqual(self.tick(13),'RECEIPT')
        self.assertEqual(self.tick(23),'ABORTED')
        self.assertEqual(self.m.received['a'],0)
        self.assertEqual(len(self.io.sent),1)

    def test_dock_motion_revokes_both_leases(self):
        self.partial()
        self.tick(11)
        self.io.stationary = False
        self.assertEqual(self.tick(12),'ABORTED')
        self.assertFalse(self.m.loading_lease('a'))
        self.assertFalse(self.m.staging_lease('a'))

    def test_corners_preserve_tag_checkpoints_docks_and_clearance(self):
        v1 = Course(ROOT/'race_profile.yaml')
        self.assertTrue(self.st['stage_until_docked'])
        self.assertTrue(all(not self.course.stations[n].get('stage_until_docked') for n in ('b','c')))
        field = CircularFieldClearance(self.course)
        cuts = []
        for before,after in zip(v1.route.legs,self.course.route.legs):
            np.testing.assert_allclose(before[-1].end,after[-1].end)
            self.assertEqual([(s.number,s.value) for s in before if s.kind=='wait_tag'],
                             [(s.number,s.value) for s in after if s.kind=='wait_tag'])
            points = route_points(after)
            self.assertTrue(all(field.clear(a,b) for a,b in zip(points,points[1:])))
            for s in after:
                if s.kind=='drive_path':
                    cuts.extend(s.value['cuts'])
        self.assertEqual(len(cuts),10)
        self.course.route.validate_field(self.course)
        pt = np.array([0.,1.25])
        self.assertTrue(field.clear(pt-[0,.16],pt-[.16,0]))
        self.assertFalse(field.clear(pt-[0,.25],pt-[.25,0]))
        self.assertFalse(field.clear(np.array([-1.,0.]),np.array([-1.,1.4])))

    def test_ssh_inputs_and_partial_stack_goal_validation(self):
        hosts = Namespace(a='lab-a', b='lab-b', c='lab-c', base='lab-base')
        _, files = run_lab7.project_inputs(ROOT,hosts,'race_v2.yaml')
        self.assertTrue({ROOT/f for f in ('race_v2.yaml','my_route.yaml','my_course.yaml')} <= files)
        cube = np.array(self.st['slots_m'][0])
        mouth = np.array(self.st['chute_tcp_m'])
        self.assertTrue(stack_transfer_allowed('table',cube,mouth,[],self.st))
        item = stack_item('a',self.st,1,cube)
        self.assertFalse(stack_transfer_allowed('table',np.array(item['top_m']),mouth,[item],self.st))
        self.assertFalse(stack_transfer_allowed('table',cube,mouth,[],self.course.stations['b']))
