"""Reproduce the Create config collision and the AprilTag array regression without motors."""
import importlib.util
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml
import run_lab7
from lab7_competition.course import Course
from lab7_competition.station_tags import detector_file, mobile_tag_parameters, station_tag_parameters

ROOT = Path(__file__).resolve().parents[1]
SHARE = ROOT / 'src/lab7_competition'
TEMPLATE = SHARE / 'config/mobile_tags_lab5.yaml'


def read_params(path):
    path = Path(path)
    try:
        return yaml.safe_load(path.read_text(encoding='utf-8'))['/**']['ros__parameters']
    finally:
        path.unlink()


class LaunchRegression(unittest.TestCase):
    def test_straight_uses_native_pixels(self):
        mobile=Course(ROOT/'race_v2.yaml',base_only=True,straight_test=True).mobile
        params=mobile_tag_parameters(TEMPLATE,mobile)
        self.assertEqual(params['detector']['decimate'],1.)
        self.assertEqual(params['detector']['threads'],2)
        self.assertEqual(dict(zip(params['tag']['ids'],params['tag']['frames']))[4],'4')

    def test_driver_and_detector_arguments_for_each_route(self):
        modules = {n: Mock() for n in ('launch','launch.actions','launch.launch_description_sources',
                                       'launch.substitutions','launch_ros.actions','ament_index_python.packages',
                                       'ros2launch.api')}
        spec = importlib.util.spec_from_file_location('mobile_sensors', SHARE/'launch/mobile_sensors.launch.py')
        mod = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,modules):
            spec.loader.exec_module(mod)
        mod.get_package_share_directory.return_value = str(SHARE)
        mod.get_share_file_path_from_package.return_value = '/create_bringup/launch/create_2.launch'
        mod.GroupAction.side_effect = lambda **kw: SimpleNamespace(**kw)
        mod.OpaqueFunction.side_effect = lambda function: function
        mod.LaunchConfiguration.side_effect = lambda key: SimpleNamespace(perform=lambda ctx: ctx.launch_configurations[key])
        mod.Node.side_effect = lambda **kw: SimpleNamespace(**kw)
        for name in ('my_route.yaml','race_profile.yaml','race_v2.yaml'):
            route = str(ROOT / name)
            context = SimpleNamespace(launch_configurations=dict(lab7_course=route, config=route,
                                      start_base='true',start_camera='false'))
            group, rectify, tags = mod.setup(context)
            self.assertTrue(group.scoped)
            local = SimpleNamespace(launch_configurations=context.launch_configurations.copy())
            group.actions[0](local)
            self.assertNotIn('config',local.launch_configurations)
            self.assertEqual(context.launch_configurations['config'], route)
            self.assertEqual(len(tags.parameters), 1)
            data = read_params(tags.parameters[0])
            self.assertEqual(data['tag']['frames'], list('123456'))
            self.assertEqual(data['tag']['ids'], list(range(1,7)))
            self.assertEqual(data['tag']['sizes'], [0.136]*6)

    def test_mapped_frame_and_station_singleton_arrays(self):
        cfg = dict(tag_world_poses={'door': []}, tag_ids={'door': 9}, tag_size_m=.125)
        data = read_params(detector_file(mobile_tag_parameters(TEMPLATE, cfg)))
        self.assertEqual(data['tag'],dict(ids=[9],frames=['door'],sizes=[.125]))
        for station in 'abc':
            for side in ('left','right'):
                params = station_tag_parameters(None, station, side, 1, .101)
                self.assertEqual(read_params(detector_file(params))['tag.frames'], [f'{station}_tag_{side}'])
        with self.assertRaisesRegex(ValueError, 'array of strings'):
            detector_file({'tag.frames':'["1"]','tag.ids':[1],'tag.sizes':[.11]})

    def test_diagnostic_keeps_original_error_and_ignores_camera_warnings(self):
        with tempfile.TemporaryDirectory() as d:
            log = Path(d)/'base.log'
            log.write_text('[WARN] Image encoding not the same as requested output\n')
            self.assertFalse(run_lab7.base_launch_error(log))
            log.write_text("[create_driver-1] what(): Couldn't parse params file: race_v2.yaml\n"
                           "[ERROR] [create_driver-1]: process has died [pid 123, exit code -6, cmd 'long command']\n"
                           "[apriltag_node-5] what(): parameter 'tag.frames' has invalid type\n"
                           "[ERROR] [apriltag_node-5]: process has died [pid 124, exit code -6]\n")
            result = run_lab7.base_launch_error(log)
            for word in ('race_v2.yaml', 'tag.frames', 'create_driver', 'apriltag_node'):
                self.assertIn(word, result)
            self.assertNotIn('long command', result)
