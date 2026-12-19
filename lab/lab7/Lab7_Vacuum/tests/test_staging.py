import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
for folder in ['src/lab7_competition', 'src/lab6_pick_place','src/lab6_pick_place/scripts']:
    sys.path.insert(0, str(ROOT/folder))
from lab6_vacuum.stack import stack_layer, stack_item, stack_transfer_allowed, unstack_settings
from lab7_competition.course import Course
from lab7_competition.stereo import source_cleared, station_target


class StagingTests(unittest.TestCase):
    def setUp(self):
        self.course = Course(ROOT/'src/lab7_competition/config/course.yaml')
        self.st = self.course.stations['a']

    def test_layer_heights_and_lifo_goal_validation(self):
        st = self.st
        source = np.array(st['slots_m'][0])
        stack = []
        for level in range(1,5):
            item = stack_item('a',st,level,source)
            self.assertAlmostEqual(item['top_m'][2],st['stack_base_m'][2]+level*st['cube_height_m'])
            self.assertAlmostEqual(item['pick_tcp_m'][2],item['top_m'][2]-st['press_m'])
            self.assertAlmostEqual(item['release_tcp_m'][2],item['top_m'][2]+st['stack_release_gap_m'])
            self.assertTrue(stack_transfer_allowed('stage',source,item['release_tcp_m'],stack,st))
            self.assertFalse(stack_transfer_allowed('stage',source,st['chute_tcp_m'],stack,st))
            stack.append(item)
        self.assertFalse(stack_transfer_allowed('stage',source,stack[-1]['release_tcp_m'],stack,st))
        while stack:
            top=stack[-1]
            settings=unstack_settings(st,top)
            self.assertEqual(settings['grasp_z_source'],'fixed')
            self.assertEqual(settings['grasp_tcp_z_m'],top['pick_tcp_m'][2])
            self.assertTrue(stack_transfer_allowed('unstack',top['top_m'],st['chute_tcp_m'],stack,st))
            if len(stack)>1:
                self.assertFalse(stack_transfer_allowed('unstack',stack[-2]['top_m'],st['chute_tcp_m'],stack,st))
            stack.pop()
        self.assertFalse(stack_transfer_allowed('unstack',source,st['chute_tcp_m'],stack,st))

    def test_source_disappearance_requires_three_fresh_frames(self):
        st = self.st
        source = np.array(st['slots_m'][0])
        other = np.array(st['slots_m'][1])
        before = [(i/5,[source,other]) for i in range(3)]
        np.testing.assert_allclose(station_target(st,before,[],0.),source)
        self.assertFalse(source_cleared(st,before,source,0.))
        after = [(1+i/5,[other]) for i in range(3)]
        self.assertFalse(source_cleared(st,before+after[:2],source,1.))
        self.assertTrue(source_cleared(st,before+after,source,1.))
        self.assertFalse(source_cleared(st,[(1.,[])]*3,source,1.))

    def test_both_camera_inputs_hide_entire_stack_and_chute(self):
        sys.path.insert(0,str(ROOT/'sim'))
        from run import mask_blind_area
        st = self.st
        K = np.array([[760.,0.,319.5],[0.,760.,239.5],[0.,0.,1.]])
        for x in (.15,.222):
            H = np.diag([1.,-1.,-1.,1.])
            H[:3,3] = [-x,.008,.56]
            image = np.full((480,640,3),49,dtype=np.uint8)
            mask_blind_area(image,K,H,st)
            def pixel(point):
                uv = K@(H[:3,:3]@point+H[:3,3])
                u,v = np.rint(uv[:2]/uv[2]).astype(int)
                return image[v,u,0]
            for level in range(1,5):
                top = np.array(stack_layer(st,level)['top_m'])
                for dx in (-.0125,.0125):
                    for dy in (-.0125,.0125):
                        self.assertEqual(pixel(top+[dx,dy,0]),211)
            self.assertEqual(pixel(st['chute_tcp_m']),211)
            for source in st['slots_m']:
                self.assertEqual(pixel(source),49)

    def test_physical_cube_size_follows_each_stations_height(self):
        import xml.etree.ElementTree as ET
        sys.path.insert(0,str(ROOT/'sim'))
        from run import build_scene
        course = Course(ROOT/'my_course.yaml')
        for name, height in zip(course.stations,(.024, .025, .026)):
            course.stations[name]['cube_height_m'] = height
        scene = ET.fromstring(build_scene(course,7))
        for name, station in course.stations.items():
            height = station['cube_height_m']
            for i in range(4):
                geom = scene.find(f".//geom[@name='{name}_{i}_block']")
                half_sizes = np.fromstring(geom.attrib['size'],sep=' ')
                np.testing.assert_allclose(2*half_sizes,[height]*3)
            tops = [stack_layer(station,i)['top_m'][2] for i in range(1,5)]
            np.testing.assert_allclose(np.diff(tops),height)

    def test_personal_and_older_course_files(self):
        config = yaml.safe_load((ROOT/'src/lab7_competition/config/course.yaml').read_text())
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/'my_course.yaml'
            config['stations']['c']['stage_at_start'] = False
            config['stations']['b']['robot_ip'] = '192.168.1.28'
            config['stations']['b']['dock'] = [2.6,2.7,45]
            path.write_text(yaml.safe_dump(config))
            course = Course(path)
            self.assertFalse(course.stations['c']['stage_at_start'])
            np.testing.assert_allclose(course.stations['b']['dock_pose'],[2.6,2.7,np.pi/4])
            self.assertEqual(course.stations['b']['robot_ip'],'192.168.1.28')
            saved_z = config['arm_defaults']['stack_base_m'][2]
            config['arm_defaults']['stack_base_m'][2] = .09
            path.write_text(yaml.safe_dump(config))
            with self.assertRaisesRegex(ValueError,'clearance'):
                Course(path)
            config['arm_defaults']['stack_base_m'][2] = saved_z
            for key in ('stage_at_start','stack_base_m','stack_release_gap_m'):
                del config['arm_defaults'][key]
            path.write_text(yaml.safe_dump(config))
            self.assertFalse(any(s['stage_at_start'] for s in Course(path).stations.values()))

    def test_parallel_physical_transfers_and_station_docking(self):
        for run_name in ('competition','alternate'):
            run = ROOT/'runs'/run_name
            result = json.loads((run/'result.json').read_text())
            events = json.loads((run/'events.json').read_text())
            steps = json.loads((run/'arm_steps.json').read_text())
            start = next(e['t'] for e in events if e['event']=='WAIT_BASE')
            first = [e for e in events if e['event']=='stage_pick' and e['layer']==1]
            self.assertEqual({e['station'] for e in first}, {'a','b','c'})
            self.assertLess(max(e['t'] for e in first)-start,1.)
            self.assertLess(max(e['t'] for e in first),next(e['t'] for e in events if e['event']=='docked'))
            self.assertEqual(result['staged'],{'a':4,'b':4,'c':4})
            self.assertEqual((result['stage_seals'],result['stage_releases'],result['seal_count'],result['release_count']),
                             (12,12,24,24))
            for station in result['staged']:
                local = [e for e in events if e['station']==station]
                memorized = [e for e in local if e['event']=='staged']
                removed = [e for e in local if e['event']=='unstacked']
                self.assertEqual([e['layer'] for e in memorized],[1,2,3,4])
                self.assertEqual([e['item_id'] for e in removed],[e['item_id'] for e in memorized[::-1]])
                self.assertTrue(all(e['evidence']=='source_cleared' for e in memorized))
                self.assertTrue(all(e['source']=='stack_memory' for e in local if e['event']=='target'))
                self.assertEqual(result['stereo_pairs_after_unstack_start'][station],0)
                self.assertEqual(result['stack_remaining'][station],[])
                dock = next(e['t'] for e in local if e['event']=='docked')
                releases = [step for step in steps if step['station']==station and step['step']=='release_cube']
                stacked = [step['held'] for step in releases if step['mode']=='stage']
                unloaded = [step for step in releases if step['mode']=='load']
                self.assertEqual(len(set(stacked)),4)
                self.assertEqual(stacked[::-1],[step['held'] for step in unloaded])
                self.assertGreater(min(step['t'] for step in unloaded),max(dock,memorized[-1]['t']))
                physical = result['physical_stacks_before_loading'][station]
                self.assertEqual([row['body'] for row in physical],stacked)
                st = self.course.stations[station]
                for level,row in enumerate(physical,1):
                    desired = np.array(st['stack_base_m']) + [0,0,(level-.5)*st['cube_height_m']]
                    np.testing.assert_allclose(row['center_m'],desired,atol=.005)
                picks = [step['tcp'][2] for step in steps if step['station']==station
                         and step['mode']=='load' and step['step']=='descend_to_cube']
                np.testing.assert_allclose(picks,[e['pick_tcp_m'][2] for e in memorized[::-1]])
            trace = np.load(run/'trace.npz')
            self.assertTrue(any(all(row) for row in trace['arm_held']))
            self.assertEqual(len(result['cargo_at_end']),12)

    def test_failed_staging_stops_before_loading(self):
        run = ROOT/'runs/stage_miss'
        result = json.loads((run/'result.json').read_text())
        steps = json.loads((run/'arm_steps.json').read_text())
        self.assertEqual(result['status'],'ABORTED')
        self.assertIn('stack layer 1 timed out during clear_source',result['reason'])
        self.assertEqual(sum(result['dispatched'].values()),0)
        self.assertFalse(any(step['mode']=='load' for step in steps))

    def test_unconfirmed_blind_top_never_commands_a_lower_layer(self):
        run = ROOT/'runs/penalty'
        result = json.loads((run/'result.json').read_text())
        events = json.loads((run/'events.json').read_text())
        self.assertEqual(result['dispatched']['a'],1)
        self.assertEqual(result['stack_remaining']['a'],['a-01','a-02','a-03','a-04'])
        self.assertEqual([e['layer'] for e in events if e['event']=='target' and e['station']=='a'],[4])
        self.assertEqual(len(result['cargo_at_end']),8)


if __name__ == '__main__':
    unittest.main()
