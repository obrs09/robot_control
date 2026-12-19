#!/usr/bin/env python3
"""Camera-only check of the Lab 7 start marker. Run python3 tag.py on the master."""
import argparse
import base64
from collections import Counter
import json
import math
import os
from pathlib import Path
import signal
import statistics
import struct
import sys
import time
import uuid
import zlib


def snapshot(msg):
    """Encode a single unmodified 8-bit image without an OpenCV dependency."""
    channels = {'mono8': 1, '8UC1': 1, 'rgb8': 3, 'bgr8': 3}.get(msg.encoding)
    if not channels:
        return None
    w, h = msg.width, msg.height
    data = bytes(msg.data)
    if msg.step < w*channels or len(data) < h*msg.step or w*h > 10000000:
        return None
    rows = bytearray()
    for y in range(h):
        row = bytearray(data[y*msg.step:y*msg.step+w*channels])
        if msg.encoding == 'bgr8':
            row[::3], row[2::3] = row[2::3], row[::3]
        rows.append(0)
        rows.extend(row)
    def chunk(name, payload):
        return struct.pack('>I', len(payload)) + name + payload + struct.pack('>I', zlib.crc32(name+payload))
    header = struct.pack('>IIBBBBB', w, h, 8, 0 if channels == 1 else 2, 0, 0, 0)
    return b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',header)+chunk(b'IDAT',zlib.compress(rows,2))+chunk(b'IEND',b'')


class CheckpointCamera:
    """Observe the detector independently of localization. Export frames after stop."""
    def __init__(self,node,emit):
        from sensor_msgs.msg import CameraInfo, Image
        from rclpy.qos import qos_profile_sensor_data
        self.node,self.emit,self.qos,self.image_type=node,emit,qos_profile_sensor_data,Image
        self.active=self.sub=None
        self.images={}
        self.info={}
        self.detector=True
        node.create_subscription(CameraInfo,'/camera/camera_info',self.camera_info,self.qos)
        try:
            from apriltag_msgs.msg import AprilTagDetectionArray
            node.create_subscription(AprilTagDetectionArray,'/detections',self.detections,self.qos)
        except (ImportError,RuntimeError,AttributeError):
            self.detector=False

    def camera_info(self,msg):
        self.info=dict(width=msg.width,height=msg.height,fx=round(float(msg.k[0]),2),frame=msg.header.frame_id)

    def detections(self,msg):
        if self.active is not None:
            self.arrays+=1
            self.ids.update(str(d.id) for d in msg.detections)

    def image(self,msg):
        if self.active is not None:
            self.count+=1
            if len(self.images)<8 or self.active in self.images:
                self.images[self.active]=msg

    def status(self,item):
        phase=item.get('event')
        if phase=='route_step_start' and item.get('command')=='wait_tag':
            self.active=int(item['number'])
            self.tag=str(item['value'])
            self.count=self.arrays=0
            self.ids=Counter()
            if self.sub is None:
                self.sub=self.node.create_subscription(self.image_type,'/camera/image_rect',self.image,self.qos)
        elif self.active is not None and phase in ('route_tag_skipped','route_tag_confirmed','route_tag_relative','ABORTED','base_diagnostic'):
            self.emit('TAG_CAMERA',step=self.active,tag=self.tag,rect_frames=self.count,
                      camera=self.info,detector_arrays=self.arrays if self.detector else None,ids=dict(self.ids))
            self.active=None
            if self.sub is not None:
                self.node.destroy_subscription(self.sub)
                self.sub=None

    def send_images(self):
        for step,msg in self.images.items():
            png=snapshot(msg)
            if png:
                self.emit('TAG_IMAGE',step=step,png=base64.b64encode(png).decode('ascii'))


def residual(course, tag, pose):
    from lab7_competition.lab5_math import matrix_from_pose, world_robot_from_tag, normalize_angle
    cfg = course.mobile
    world = world_robot_from_tag(matrix_from_pose(cfg['tag_world_poses'][tag]),
                                 matrix_from_pose(pose), matrix_from_pose(cfg['base_from_camera']))
    x, y, yaw = course.start
    distance = math.hypot(world[0,3]-x, world[1,3]-y)
    angle = normalize_angle(math.atan2(world[1,0], world[0,0])-yaw)
    centre=(matrix_from_pose(cfg['base_from_camera'])@matrix_from_pose(pose))[:3,3]
    tx,ty,tz=cfg['tag_world_poses'][tag][:3]
    dx=math.cos(yaw)*(tx-x)+math.sin(yaw)*(ty-y)-centre[0]
    dy=-math.sin(yaw)*(tx-x)+math.cos(yaw)*(ty-y)-centre[1]
    return distance, math.degrees(angle), (float(dx),float(dy),float(tz-centre[2]))


def verdict(r):
    if not r['raw']:
        return 'NO IMAGE - check the USB camera and mobile.video_device.'
    if not r['info'] or r.get('fx', 0) <= 0:
        return 'NO VALID CAMERA INFO - check mobile.camera_yaml.'
    if not r['rect']:
        return 'NO RECTIFIED IMAGE - check image_proc and the camera calibration.'
    if not r['samples']:
        if '3' in r['ids']:
            return 'ID 3 DETECTED BUT NO MATCHING TF - check camera_frame and tag frame names.'
        if r['frames']:
            return 'NO MATCHING TAG 3 TF - compare TF names and visible IDs.'
        if r['arrays']:
            return 'NO TAG 3 DETECTION - check the saved image, alignment, printed ID and focus.'
        return 'NO TAG OUTPUT - check the detector log, camera view and TF names.'
    timely = [(d,a) for age,d,a in r['samples'] if -.05 <= age <= .50]
    if not timely:
        return 'TIMING - all tag timestamps are late or ahead of the camera check clock.'
    fits=sum(-.05<=sample[0]<=.50 and math.hypot(dx,dy)<=.08 and abs(dz)<=.08
             for sample,(dx,dy,dz) in zip(r['samples'],r.get('centres',[])))
    if fits>=3:
        return 'TAG 3 CENTRE VISIBLE - three or more frames fit the start. Live odometry and consensus were not tested.'
    if not any(d <= .08 and abs(a) <= 8 for d,a in timely):
        return 'POSE MISMATCH - check the start pose, tag size/pose, and new camera calibration.'
    return 'TAG 3 VISIBLE - at least one pose fits the nominal start. Live odometry was not tested.'


def probe(run, domain):
    import fcntl
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage
    from lab7_competition.course import Course
    import run_lab7 as runner
    course = Course(Path('race_v2.yaml').resolve(), base_only=True)
    cfg = course.mobile
    root = Path.home()/'lab7_runs'/'oneclick'
    folder = root/run
    folder.mkdir(parents=True, exist_ok=True)
    lock = (root/f'lock-{domain}-base').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if cfg.get('existing_mobile_sensors',False):
        raise RuntimeError('Stop the external camera stack before using this self-contained check.')
    rclpy.init(args=[])
    node = rclpy.create_node('lab7_stationary_tag_check')
    r = dict(raw=0,rect=0,info=0,arrays=0,ids=Counter(),frames=Counter(),samples=[],centres=[],
             expected=cfg['camera_frame'].lstrip('/')+' -> 3',device=cfg.get('video_device','/dev/video0'))
    images = {}
    def image(kind, msg):
        r[kind] += 1
        images[kind] = msg
        r['image'] = f'{msg.width}x{msg.height} {msg.encoding} {msg.header.frame_id}'
    def info(msg):
        r['info'] += 1
        r['fx'] = float(msg.k[0])
    def detected(msg):
        r['arrays'] += 1
        r['ids'].update(str(d.id) for d in msg.detections)
    def transforms(msg):
        for tf in msg.transforms:
            name = tf.header.frame_id.lstrip('/')+' -> '+tf.child_frame_id.lstrip('/')
            r['frames'][name] += 1
            if name != r['expected'] or '3' not in cfg['tag_world_poses']:
                continue
            stamp = tf.header.stamp
            age = (node.get_clock().now().nanoseconds - stamp.sec*10**9 - stamp.nanosec)*1e-9
            t, q = tf.transform.translation, tf.transform.rotation
            try:
                if t.z<=0:
                    continue
                d,a,centre = residual(course,'3',[t.x,t.y,t.z,q.x,q.y,q.z,q.w])
            except ValueError:
                continue
            r['samples'].append((age,d,a))
            r['centres'].append(centre)
    node.create_subscription(Image,'/camera/image_raw',lambda m:image('raw',m),qos)
    node.create_subscription(Image,'/camera/image_rect',lambda m:image('rect',m),qos)
    node.create_subscription(CameraInfo,'/camera/camera_info',info,qos)
    node.create_subscription(TFMessage,'/tf',transforms,qos)
    try:
        from apriltag_msgs.msg import AprilTagDetectionArray
        node.create_subscription(AprilTagDetectionArray,'/detections',detected,qos)
    except (ImportError, RuntimeError, AttributeError):
        r['detector_msg'] = 'Unavailable, using TF'
    logfile = folder/'tag.log'
    command = ['ros2','launch','lab7_competition','mobile_sensors.launch.py',
               'start_base:=false','start_camera:=true','lab7_course:='+str(course.path)]
    with logfile.open('w') as stream:
        child = runner.launch_child(command,stream)
        try:
            end = time.monotonic()+18
            while time.monotonic()<end and child.poll() is None and rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.1)
        finally:
            r['closed'] = runner.close_children([child])
            node.destroy_node()
            rclpy.try_shutdown()
            lock.close()
    r['log'] = logfile.read_text(errors='replace')[-60000:]
    r['verdict'] = verdict(r)
    frame = images.get('rect',images.get('raw'))
    if frame is not None:
        png = snapshot(frame)
        if png:
            r['png'] = base64.b64encode(png).decode('ascii')
    print('LAB7_TAG_RESULT '+json.dumps(r),flush=True)


def main():
    home = Path(__file__).resolve().parent
    folder = next((d for d in (Path.cwd(),home,Path.home()/'Desktop/Lab7_Race_v2')
                   if (d/'run_lab7.py').is_file() and (d/'race_v2.yaml').is_file()),None)
    if folder is None:
        raise SystemExit('Run this from ~/Desktop/Lab7_Race_v2')
    sys.path.insert(0,str(folder))
    import run_lab7 as runner
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--base',help='optional SSH override')
    args.add_argument('--plan',action='store_true')
    opts = args.parse_args()
    opts.base_only = True
    ep, members = runner.project_inputs(folder,opts,'race_v2.yaml')
    host, setups = ep['base']
    print('Camera only on',host,'| Keep the base at X facing tag 3. No route or arms.',flush=True)
    if opts.plan:
        return
    run = uuid.uuid4().hex
    dest = folder/'runs'/'tag_check'/run
    dest.mkdir(parents=True)
    domain = int(os.environ.get('ROS_DOMAIN_ID','0'))
    members.add(folder/'tag.py')
    bundle=runner.make_bundle(folder,members,split=True,straight_profile='race_v2.yaml')
    cache,_=runner.sync_base(ep['base'],*bundle)
    cmd=runner.worker_command(ep['base'],cache,'__camera','base',run,domain,'race_v2.yaml',base_only=True)
    print('Observing for 18 s ...',flush=True)
    output = runner.checked(cmd,75)
    line = next((s for s in output.splitlines() if s.startswith('LAB7_TAG_RESULT ')),None)
    if not line:
        raise RuntimeError('Missing camera report. '+output[-500:])
    r = json.loads(line.split(' ',1)[1])
    if 'png' in r:
        (dest/'camera.png').write_bytes(base64.b64decode(r.pop('png'),validate=True))
    log = r.pop('log')
    (dest/'tag.log').write_text(log,encoding='utf-8')
    (dest/'result.json').write_text(json.dumps(r,indent=2),encoding='utf-8')
    print('Camera:',r['device'],r.get('image','-'),'fx:',r.get('fx','-'))
    print('Raw / rectified / info:',r['raw'],r['rect'],r['info'])
    print('Detection arrays:',r['arrays'],'IDs:',r['ids'],'TF:',r['frames'])
    if r['samples']:
        age,d,a = [statistics.median(col) for col in zip(*r['samples'])]
        print(f'Tag 3 medians: delay {age:.3f}s, start offset {d:.3f}m, yaw error {a:.1f}deg')
        dx,dy,dz=[statistics.median(col) for col in zip(*r['centres'])]
        print(f'Centre residuals in metres: forward {dx:.3f}, left {dy:.3f}, height {dz:.3f}')
    print(r['verdict'])
    for line in [s for s in log.splitlines() if any(w in s.lower() for w in ('error','what()', 'failed','process has died'))][:3]:
        print(line[:180])
    if not r['closed']:
        print('Camera shutdown unconfirmed. Check the Pi before restarting.')
    print('Files:',dest)


if __name__ == '__main__':
    if len(sys.argv)==4 and sys.argv[0]=='-' and sys.argv[1]=='--probe':
        probe(sys.argv[2],int(sys.argv[3]))
    else:
        main()
