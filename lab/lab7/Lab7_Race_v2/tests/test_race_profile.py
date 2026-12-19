import argparse
import io
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
for directory in ('', 'src/lab7_competition', 'src/lab6_pick_place', 'src/lab6_pick_place/scripts'):
    sys.path.insert(0, str(ROOT / directory))

import run_lab7
from grasp_geometry import plan_vacuum
from lab6_vacuum.stack import stack_item, unstack_settings
from lab7_competition.course import Course


class RaceProfileTests(unittest.TestCase):
    def test_drops_keep_the_retreat_and_park_after_the_last_cube(self):
        normal = Course(ROOT / 'my_route.yaml')
        race = Course(ROOT / 'race_profile.yaml')
        for name in race.order:
            for layer in (4, 3, 2, 1):
                for course in (normal, race):
                    st = course.stations[name]
                    item = stack_item(name, st, layer, st['slots_m'][0])
                    cfg = unstack_settings({**st, 'place_z_mode': 'chute_tcp'}, item)
                    steps, _ = plan_vacuum(item['top_m'], st['chute_tcp_m'],
                                           Rotation.from_euler('xyz', st['tcp_rpy_rad']), cfg)
                    names = [step.name for step in steps]
                    release = names.index('release_cube')
                    self.assertEqual(names[release+1], 'retreat')
                    np.testing.assert_allclose(steps[release+1].target.xyz, [*st['chute_tcp_m'][:2], st['travel_z_m']])
                    self.assertEqual('clear_camera_view' in names, course is normal or layer == 1)

    def test_profile_priority_and_geometry_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            other = root / 'operator'
            other.mkdir()
            cfg = yaml.safe_load((ROOT / 'my_course.yaml').read_bytes())
            cfg['field_geometry'] = 'geometry.yaml'
            (other / 'geometry.yaml').write_bytes((ROOT / 'maze_model/map_geometry.yaml').read_bytes())
            cfg['stations']['b']['travel_speed_mm_s'] = 52.0
            (other / 'course.yaml').write_text(yaml.safe_dump(cfg), encoding='utf-8')
            route = yaml.safe_load((ROOT / 'my_route.yaml').read_bytes())
            route.update(base_course='course.yaml', mobile={'max_linear_m_s': 0.19})
            (other / 'route.yaml').write_text(yaml.safe_dump(route), encoding='utf-8')
            profile = yaml.safe_load((ROOT / 'race_profile.yaml').read_bytes())
            profile['base_route'] = 'operator/route.yaml'
            path = root / 'race_profile.yaml'
            path.write_text(yaml.safe_dump(profile), encoding='utf-8')
            course = Course(path)
            self.assertEqual(course.stations['a']['travel_speed_mm_s'], profile['arm_defaults']['travel_speed_mm_s'])
            self.assertEqual(course.stations['b']['travel_speed_mm_s'], 52.)
            self.assertEqual(course.mobile['max_linear_m_s'], .19)
            self.assertEqual(course.hardware_dir, other.resolve())
            snapshot = root / 'expanded.yaml'
            snapshot.write_bytes(course.snapshot)
            self.assertEqual(Course(snapshot).mobile, course.mobile)

    def test_race_and_regular_ssh_payloads(self):
        hosts = argparse.Namespace(a='lab-a', b='lab-b', c='lab-c', base='rover')
        for selected in ('race_profile.yaml', 'my_route.yaml'):
            endpoints, members = run_lab7.project_inputs(ROOT, hosts, selected)
            with tarfile.open(fileobj=io.BytesIO(run_lab7.make_bundle(ROOT, members))) as bundle:
                for path in (selected, 'my_route.yaml', 'my_course.yaml', 'maze_model/map_geometry.yaml'):
                    self.assertEqual(bundle.extractfile(path).read(), (ROOT / path).read_bytes())
            for role, endpoint in endpoints.items():
                for mode in ('__agent', '__inspect'):
                    command = run_lab7.worker_command(endpoint, 'cache', mode, role, '0'*32, 0, selected)
                    self.assertTrue(command[-1].endswith(' ' + selected))
