import io
import importlib.util
import json
from pathlib import Path
import queue
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
for directory in ('', 'src/lab7_competition', 'src/lab6_pick_place'):
    sys.path.insert(0, str(ROOT / directory))

import run_lab7
import run_base_only
from lab7_competition.course import Course, mobile_camera_file
from lab7_competition.mission import BaseSample, Mission


class CheckpointTest(unittest.TestCase):
    def test_image_stays_local_until_stop(self):
        from tag import CheckpointCamera
        ns=SimpleNamespace
        modules={'sensor_msgs.msg':ns(CameraInfo=Mock(),Image=Mock()),
                 'rclpy.qos':ns(qos_profile_sensor_data=Mock()),
                 'apriltag_msgs.msg':ns(AprilTagDetectionArray=Mock())}
        emit=Mock()
        with patch.dict(sys.modules,modules):
            camera=CheckpointCamera(Mock(),emit)
        camera.status(dict(event='route_step_start',command='wait_tag',number=5,value='4'))
        camera.detections(ns(detections=[ns(id=4),ns(id=1)]))
        camera.image(ns(encoding='mono8',width=2,height=1,step=2,data=b'xx'))
        camera.status(dict(event='route_tag_skipped'))
        emit.assert_called_once_with('TAG_CAMERA',step=5,tag='4',rect_frames=1,
                                     camera={},detector_arrays=1,ids={'4':1,'1':1})
        camera.send_images()
        self.assertEqual(emit.call_args.args,('TAG_IMAGE',))
        self.assertTrue(emit.call_args.kwargs['png'].startswith('iVBOR'))


class VehicleIO:
    """Expose only the vehicle. An attempted arm or counter access fails the test."""
    def __init__(self, pose):
        self.sample = BaseSample(pose.copy(), True, 0.0)
        self.commands = []

    def base(self):
        return self.sample

    def drive(self, linear, angular, enabled):
        self.commands.append((linear, angular, enabled))


class BaseOnlyTests(unittest.TestCase):
    def test_mobile_only_course_and_camera(self):
        source = yaml.safe_load(Course(ROOT/'my_route.yaml').snapshot)
        source.pop('arm_defaults')
        source['stations'] = {name: {} for name in ('a', 'b', 'c')}
        for key in ('receipt_mode', 'receipt_topic', 'receipt_timeout_s', 'target_timeout_s', 'pick_timeout_s'):
            del source['mobile'][key]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source['mobile']['camera_yaml'] = 'my_camera.yaml'
            (root/'my_camera.yaml').write_bytes((ROOT/'src/lab7_competition/config/mobile_camera_lab5.yaml').read_bytes())
            path = root/'mobile.yaml'
            path.write_text(yaml.safe_dump(source), encoding='utf-8')
            course = Course(path, base_only=True)
            self.assertEqual(course.order, ['a','b','c'])
            self.assertEqual(mobile_camera_file(course,root), root/'my_camera.yaml')
            io_device = VehicleIO(course.start)
            mission = Mission(course, io_device)
            mission.start(0.0)
            mission.tick(0.05)
            self.assertEqual(mission.staging, {})
            self.assertEqual(mission.phase, 'DRIVE')
            mission.abort(0.10, 'test stop')
            self.assertEqual(io_device.commands[-1], (0.0, 0.0, False))
            source['mobile']['base_test_dwell_s'] = -0.2
            path.write_text(yaml.safe_dump(source), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'base_test_dwell_s'):
                Course(path, base_only=True)

    def test_dock_clock_uses_fresh_stationary_odometry(self):
        course = Course(ROOT/'race_v2.yaml', base_only=True)
        io_device = VehicleIO(course.stations['a']['dock_pose'])
        mission = Mission(course, io_device)
        mission.start(0.0)
        mission.tick(0.05)
        mission.change('SETTLE', 0.1)
        for stamp in (1.0, 1.5):
            io_device.sample.stamp = stamp
            mission.tick(stamp)
        self.assertEqual(mission.phase, 'BASE_HOLD')
        mission.tick(16.0)
        self.assertEqual(mission.phase, 'BASE_HOLD')
        io_device.sample.stamp = 3.5
        mission.tick(16.1)
        self.assertEqual((mission.phase, mission.station), ('DRIVE', 'b'))
        self.assertEqual([e['held_s'] for e in mission.events if e['event']=='base_test_departed'], [2.0])
        self.assertTrue(all(c == (0.0, 0.0, False) for c in io_device.commands))

    def test_dock_displacement_stops_the_vehicle(self):
        course = Course(ROOT/'my_route.yaml', base_only=True)
        io_device = VehicleIO(course.stations['a']['dock_pose'])
        mission = Mission(course, io_device)
        mission.start(0.0)
        mission.tick(0.05)
        mission.change('BASE_HOLD', 1.0)
        io_device.sample.stationary = False
        mission.tick(1.1)
        self.assertEqual(mission.phase,'ABORTED')
        self.assertIn('dock hold', mission.reason)
        self.assertEqual(io_device.commands[-1], (0.0, 0.0, False))

    def test_single_host_plan_and_worker_scope(self):
        for flags, expected in (([], 'my_route.yaml'), (['--race'], 'race_profile.yaml'), (['--race-v2'], 'race_v2.yaml')):
            argv = ['run_lab7.py', '--project', str(ROOT), '--base-only', '--plan', '--base', 'test@rover', *flags]
            with patch.object(sys,'argv',argv), patch('run_lab7.signal.signal'), patch('sys.stderr',new_callable=io.StringIO) as output:
                with patch('run_lab7.prepare',side_effect=AssertionError('unexpected deployment')):
                    self.assertEqual(run_lab7.main(),0)
            lines = output.getvalue().splitlines()
            self.assertIn('Course: ' + expected, lines)
            self.assertEqual([line for line in lines if line.startswith(('a:', 'b:', 'c:', 'base:'))], ['base: test@rover'])
            command = run_lab7.worker_command(('rover',()),'cache','__agent','base','0'*32,0,expected,base_only=True)
            self.assertIn('base-only '+expected,command[-1])
        with self.assertRaisesRegex(ValueError, 'only the base'):
            run_lab7.worker_command(('station-a',()),'cache','__agent','a','0'*32,0,base_only=True)

    def test_dedicated_entry_keeps_base_only_in_every_profile(self):
        for flags in ([], ['--race'], ['--race-v2']):
            with patch('run_lab7.signal.signal'), patch('sys.stderr',new_callable=io.StringIO) as output:
                self.assertEqual(run_base_only.main(['--project',str(ROOT),'--base','test@rover','--plan',*flags]),0)
            self.assertIn('The only worker is the mobile base.', output.getvalue())
        with patch('run_lab7.checked') as invoke, self.assertRaisesRegex(ValueError,'just the base'):
            run_lab7.prepare({'a':('some-host',())},b'project','0'*32,0,ROOT,base_only=True)
        invoke.assert_not_called()

    def test_prepare_inspects_only_the_base(self):
        report = run_lab7.PREFIX + json.dumps({'kind':'INSPECTED','files':{}})
        with tempfile.TemporaryDirectory() as tmp, patch('run_lab7.checked', return_value=report) as invoke:
            caches = run_lab7.prepare({'base':('test@rover',())},b'project','0'*32,0,Path(tmp),base_only=True)
            self.assertEqual(set(caches), {'base'})
            self.assertEqual(invoke.call_count, 2)
            inspection = invoke.call_args_list[-1].args[0]
            self.assertIn('test@rover', inspection)
            self.assertIn('__inspect base', inspection[-1])
            self.assertIn('base-only my_route.yaml', inspection[-1])

    def test_ros_base_mode_has_no_arm_or_receiving_endpoints(self):
        class RecordingNode:
            def __init__(self, *args):
                params = {'course':str(ROOT/'race_v2.yaml'), 'base_only':True}
                self.declare_parameter = lambda name, default: SimpleNamespace(value=params.get(name,default))
                for name in ('create_publisher','create_client','create_subscription','create_service','create_timer'):
                    setattr(self,name,Mock())

        modules = {name:Mock() for name in (
            'rclpy','rclpy.action','rclpy.qos','rclpy.time','tf2_ros','tf2_msgs.msg',
            'geometry_msgs.msg','nav_msgs.msg','std_msgs.msg','std_srvs.srv','action_msgs.msg')}
        modules['rclpy.node'] = SimpleNamespace(Node=RecordingNode)
        # An accidental import of a robot interface must fail even on a developer machine with xArm installed.
        modules['lab6_pick_place.action'] = modules['xarm_msgs.msg'] = modules['xarm_msgs.srv'] = None
        path = ROOT/'src/lab7_competition/lab7_competition/mission_node.py'
        spec = importlib.util.spec_from_file_location('lab7_competition._tested_mission_node',path)
        adapter = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {**modules, spec.name:adapter}):
            spec.loader.exec_module(adapter)
            race = adapter.RaceNode()
            self.assertTrue(race.course.base_only)
            race.annotate(dict(event='route_step_start',command='wait_tag',value='4'),0.)
            skipped=dict(event='route_tag_skipped',tag='4')
            self.assertEqual(race.annotate(skipped,.5)['diagnosis'],'no_matching_TF_during_wait')
            race.map_odom.tag_frames['4']=3
            race.map_odom.tag_checks['4']=dict(stamp=100,result='outlier',shift_m=.204)
            tagged=race.annotate(skipped,.5)
            self.assertEqual((tagged['frames_in_wait'],tagged['diagnosis']),(3,'outlier'))
            msg=SimpleNamespace()
            for name in ('left','front_left','center_left','center_right','front_right','right'):
                setattr(msg,'is_light_'+name,name=='front_right')
                setattr(msg,'light_signal_'+name,300 if name=='front_right' else 0)
            race.on_bumper(msg)
            race.on_output(SimpleNamespace(linear=SimpleNamespace(x=0.),angular=SimpleNamespace(z=0.)))
            pause=race.annotate(dict(event='ir_pause',remaining_m=.07),adapter.time.monotonic())
            self.assertEqual(pause['ir_flags'],['front_right'])
            self.assertEqual(pause['ir_raw'],[0,0,0,0,300,0])
            self.assertEqual(pause['cmd_age_v_w'][1:],[0.,0.])
            json.dumps(pause)
            self.assertFalse(race.pick_clients or race.stage_clients or race.docked or race.stage_enabled)
            supervisor = RecordingNode()
            hw = run_lab7.Hardware('base',race.course,supervisor)
            self.assertFalse(hw.stations or hw.actions)
            self.assertIsNone(hw.estop_pub)
            for node in (race,supervisor):
                topics = {call.args[1] for method in (node.create_publisher,node.create_client,node.create_subscription)
                          for call in method.call_args_list}
                self.assertTrue({'/odom','/lab7/estop','/obstacle_avoidance/ready'} <= topics)
                self.assertNotIn('/lab7/received_total',topics)
                self.assertFalse(any(t.startswith(('/lab7/a/','/lab7/b/','/lab7/c/')) for t in topics))

    def test_supervisor_starts_and_stops_a_single_worker(self):
        inbox = queue.Queue()
        def emit(kind, **fields):
            inbox.put(run_lab7.PREFIX + json.dumps({'kind':kind, **fields}) + '\n')
        def write(line):
            if line == 'START\n':
                emit('STARTED')
                emit('FINISHED')
            elif line == 'STOP\n':
                emit('STOPPED',confirmed=True)
                inbox.put(None)

        worker = Mock(returncode=0)
        worker.poll.return_value = 0
        worker.stdin.write.side_effect = write
        with patch.object(run_lab7, 'receive_lines') as read:
            def relay(role, stream, destination):
                while True:
                    line = inbox.get(timeout=4)
                    destination.put((role, line.rstrip() if line is not None else None))
                    if line is None:
                        return
            read.side_effect = relay
            emit('READY')
            with tempfile.TemporaryDirectory() as tmp, patch('run_lab7.subprocess.Popen',return_value=worker) as launch:
                run_lab7.supervise({'base':['test-base']}, Path(tmp), 3, 3)
                launch.assert_called_once()
                self.assertTrue(launch.call_args.kwargs['start_new_session'])
        writes = [c.args[0].strip() for c in worker.stdin.write.call_args_list]
        self.assertEqual(writes.count('START'),1)
        self.assertEqual(writes[-1],'STOP')


if __name__ == '__main__':
    unittest.main()
