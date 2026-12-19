"""Pi endpoint. Run through bootstrap.sh in an isolated run directory."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import queue
import deadline
from time import monotonic as clock,sleep

from field import ROOT,setup
from panels import load as panel_calibration,normalize
from navigation import Navigator, ZERO, camera_observation
from recovery import TouchInput
from speeds import reverse as reverse_cmd
import station
from safety import check,valid
from learned import learn,load,save
from straight import load_start

NAMES=('left','front_left','center_left','center_right','front_right','right')


def odometry(msg):
    p,q=msg.pose.pose.position,msg.pose.pose.orientation
    norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
    if not .9<norm<1.1:
        raise ValueError('bad odometry quaternion')
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),norm-2*(q.y*q.y+q.z*q.z))
    return p.x,p.y,yaw,msg.twist.twist.linear.x,msg.twist.twist.angular.z


def infrared(msg):
    return ([getattr(msg,'light_signal_'+n) for n in NAMES],
            [getattr(msg,'is_light_'+n) for n in NAMES],
            msg.is_left_pressed or msg.is_right_pressed)


def children(hw,driver,camera):
    from ament_index_python.packages import get_package_prefix
    def binary(package,name):
        return str(Path(get_package_prefix(package))/'lib'/package/name)
    if driver:
        yield ['ros2','launch','create_bringup','create_2.launch']
    if camera:
        yield [binary('v4l2_camera','v4l2_camera_node'),'--ros-args',
               '-p','video_device:='+hw['video_device'],'-p','pixel_format:=YUYV',
               '-p','image_size:=[1280,720]','-p','output_encoding:=mono8',
               '-p','camera_frame_id:='+hw['camera_frame'],
               '-p','camera_info_url:='+(ROOT/'config/camera.yaml').as_uri(),
               '-r','image_raw:=/camera/image_raw','-r','camera_info:=/camera/camera_info']
    yield [binary('image_proc','rectify_node'),'--ros-args','-r','__ns:=/camera',
           '-r','__node:=mobile_rectify','-r','image:=/camera/image_raw',
           '-r','camera_info:=/camera/camera_info','-r','image_rect:=/camera/image_rect']
    yield [binary('apriltag_ros','apriltag_node'),'--ros-args','-r','__node:=apriltag',
           '--params-file',str(ROOT/'config/tags.yaml'),'-r','image_rect:=/camera/image_rect',
           '-r','camera_info:=/camera/camera_info']


class RunLog:
    """Keep SD writes and SSH stdout backpressure outside the motor loop."""
    def __init__(self,file,lease):
        self.file,self.lease=file,lease
        self.pending=queue.Queue(maxsize=256)
        self.worker=threading.Thread(target=self.write,daemon=True)
        self.worker.start()

    def put(self,line,verbose):
        try:self.pending.put_nowait((line,verbose))
        except queue.Full:self.lease.halt('run log backlog')

    def write(self):
        try:
            while True:
                item=self.pending.get()
                if item is None:break
                line,verbose=item
                self.file.write(line+'\n')
                if verbose:print(line,flush=True)
        except Exception:
            self.lease.halt('run log write failed')

    def close(self):
        if self.worker.is_alive():
            self.pending.put(None,timeout=2.)
            self.worker.join(timeout=3.)
        if self.worker.is_alive():raise RuntimeError('run log did not drain')
        self.file.close()


class Lease:
    """One lock serializes all publications, including the independent zero watchdog."""
    def __init__(self,hw,publish):
        self.h=hw
        self.publish=publish
        self.lock=threading.RLock()
        self.last=0.
        self.output=ZERO
        self.reverse_started=None
        self.beat=0.
        self.reason=''
        self.closed=threading.Event()
        self.armed=threading.Event()
        self.go=threading.Event()
        self.station_key=self.reply=None
        self.pause=None
        self.track_leg=None
        self.stage='startup'
        self.deadline_event=None

    def _deadline(self,now):
        # Called under lock. Only the last published, supported forward
        # command can enter a review. Always revoke motion synchronously.
        if self.reason:return
        self.deadline_event=dict(stage=self.stage,lag_s=now-self.last,at=now,prior=self.output)
        if (self.pause or self.track_leg is None or self.output[0]<=0
                or now-self.last>self.h['link_timeout'] or not self.beat
                or now-self.beat>self.h['link_timeout']):
            self.halt('control watchdog')
            return
        self.pause=dict(last=self.last,brake=now,stage=self.stage,leg=self.track_leg,
                        gap_s=now-self.last,applied=self.output,entered=False)
        self.output=ZERO
        self.publish(ZERO)

    def supervise(self,now):
        with self.lock:
            if self.beat and now-self.beat>self.h['link_timeout']:
                self.halt('SSH lease expired')
            elif self.pause and not self.pause['entered']:
                if now-self.pause['last']>self.h['link_timeout']:self.halt('control watchdog')
                else:self.publish(ZERO)
            elif self.last and now-self.last>.26:self._deadline(now)
            return self.pause

    def hold(self,now,nav,odom,bumper,graph):
        with self.lock:
            p=self.pause
            if not p:return None
            if (not p['entered'] and now-p['last']>self.h['link_timeout']
                    or not graph or nav.i!=p['leg'] or not deadline.eligible(nav)):
                self.halt('control watchdog')
                return None
            if not p['entered']:
                if min(self.beat,odom,bumper)<=p['brake']:return None
                p.update(entered=True,resumed_loop_s=now-p['last'])
                self.last=now
            return dict(p)

    def release(self,event,now,odom,bumper,graph):
        with self.lock:
            if (self.pause and event and event['brake']==self.pause['brake']
                    and self.output==ZERO and self.pause['entered']
                    and not check(self.h,now,self.beat,odom,bumper,graph,self.reason)):
                self.pause=None
                self.track_leg=None
                return True
            return False

    def halt(self,reason):
        with self.lock:
            self.reason=self.reason or reason
            self.output=ZERO
            self.publish(ZERO)

    def send(self,cmd,*,started=None,odom=None,bumper=None,nav=None):
        """Choose and publish under one lock. Never renew a stale nonzero command."""
        with self.lock:
            now=clock()
            reverse=(cmd==reverse_cmd(self.h) and nav is not None and nav.state=='relief_back' and
                     nav.relief is not None and nav.relief['contact'] and nav.relief['backed']<min(.024,nav.relief.get('stop_m',.022)+.002)
                     and nav.time-nav.enter<1.55 and nav.time-nav.relief['start']<2.6)
            reverse=reverse or (cmd==reverse_cmd(self.h) and nav is not None and station.can_back(nav))
            if reverse:
                if self.reverse_started is None:
                    self.reverse_started=now
                if now-self.reverse_started>=1.55 or any(
                        stamp is None or not 0<=now-stamp<=.20 for stamp in (odom,bumper)):
                    self.reason=self.reason or 'rollback interlock'
            elif cmd==ZERO:
                self.reverse_started=None
            if not reverse and not valid(self.h,cmd):
                self.reason=self.reason or 'invalid command'
            if cmd!=ZERO and not self.reason and not self.pause:
                if started is None or odom is None or bumper is None:
                    self.reason='missing command timestamps'
                elif now-started>.26 or (self.last and now-self.last>.26):
                    self._deadline(now)
                else:
                    self.reason=check(self.h,now,self.beat,odom,bumper,True)
            actual=ZERO if self.reason or self.pause else cmd
            self.track_leg=nav.i if actual[0]>0 and deadline.eligible(nav) else None
            self.last=now
            self.output=actual
            self.publish(actual)
            return actual

    def monitor(self):
        while not self.closed.wait(.04):
            self.supervise(clock())

    def dock_signal(self,nav):
        key=station.prompt(nav)
        with self.lock:
            new=key!=self.station_key
            if new:
                self.station_key=key
                self.reply=None
            ack=self.reply
            self.reply=None
        if new and key:print('MOBILE_STATION '+key,flush=True)
        if key and ack==key:
            nav.departure=key
            print('Station '+key[0]+' confirmed. Checking bumper release.',flush=True)
            return key
        return None

    def read_master(self):
        pending=b''
        try:
            while not self.closed.is_set():
                chunk=os.read(0,4096)
                if not chunk:
                    break
                pending+=chunk
                while b'\n' in pending:
                    line,pending=pending.split(b'\n',1)
                    if line==b'go' and self.armed.is_set():
                        self.go.set()
                    elif line.startswith(b'depart '):
                        with self.lock:
                            if self.station_key and line[7:]==self.station_key.encode():
                                self.reply=self.station_key
                    elif line!=b'live':
                        return
                    self.beat=clock()
                if len(pending)>64:
                    return
        finally:
            if not self.closed.is_set():
                self.halt('master stopped or disconnected')


def main(mode,from_station=None,back_cm=0.):
    warm=mode=='survey-ready'
    if warm:
        if from_station:raise ValueError('Survey warm start requires X')
        mode='survey'
    if from_station and mode not in ('survey','trial'):raise ValueError('Invalid station test mode')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from nav_msgs.msg import Odometry
    from create_msgs.msg import Bumper
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import CameraInfo
    from tf2_msgs.msg import TFMessage
    from std_msgs.msg import Bool
    from ament_index_python.packages import get_package_share_directory
    f,h,r=setup()
    get_package_share_directory('create_bringup')
    infrared(Bumper())
    if mode=='prepare':
        print('READY: software, interfaces and map verified. No hardware launch.')
        return 0
    if mode not in ('check','race','ready','trial','probe','survey'):
        raise ValueError('bad run mode')
    profile=load(ROOT/'race_profile.json',h) if mode in ('race','ready') else None
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('lab7_mobile')
    prior=load_start(ROOT/'config') if mode!='check' else None
    if mode=='survey':
        from survey import configure
        configure(h,r,prior)
    nav=Navigator(f,h,r,profile=profile,trial=mode in ('trial','probe','survey'),probe=mode=='probe',straight=prior,panels=panel_calibration(),
                  from_station=from_station,back_cm=float(back_cm))
    jobs=[]
    pub=None
    def publish(cmd):
        if pub is not None:
            m=Twist()
            m.linear.x,m.angular.z=map(float,cmd)
            pub.publish(m)
    lease=Lease(h,publish)
    # The signal handler sets a latch. Publication occurs outside interrupted ROS calls.
    interrupted=[]
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
        signal.signal(sig,lambda *args:interrupted.append('operator interrupt'))
    for target in (lease.read_master,lease.monitor):
        threading.Thread(target=target,daemon=True).start()
    data={'ot':0.,'bt':0.,'camera':0.,'tag':None,'last_stamp':{},'seen':{},'frames':0}
    start=clock()
    log=RunLog(open('robot.jsonl','w',encoding='utf8',buffering=1),lease)
    stream=open('sensors.log','w',encoding='utf8')
    def record(kind,verbose=True,**values):
        line=json.dumps(dict(event=kind,elapsed=round(clock()-start,3),**values),ensure_ascii=False)
        log.put(line,verbose)
    def age(header):
        s=header.stamp
        return (node.get_clock().now().nanoseconds-(s.sec*10**9+s.nanosec))/1.e9
    def fresh(m):
        st=m.header.stamp
        return (st.sec==0 and st.nanosec==0) or -.10<=age(m.header)<=h['data_timeout']
    def on_odom(m):
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if fresh(m) and (not stamp or stamp>data.get('os',0)):
            data['odom']=odometry(m)
            data['ot']=clock()
            data['os']=stamp
            data['of']=(m.header.frame_id,m.child_frame_id)
            contact.odometry(stamp,data['of'],data['odom'],lease.output)
    contact=TouchInput()
    def on_ir(m):
        raw,flags,hit=infrared(m)
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        ok=fresh(m) and (not stamp or stamp>data.get('ir_source',0))
        side=('both' if m.is_left_pressed and m.is_right_pressed else
              'left' if m.is_left_pressed else 'right' if hit else None)
        now=clock()
        if side and lease.pause:lease.halt('physical bumper during watchdog')
        previous=contact.down
        first=contact.update(side,ok,lease,nav,data.get('odom'),now-data['ot'])
        if nav.state in station.STATES and (side!=previous or lease.reason):
            record('station_switch',previous=previous,current=side,state=nav.state,
                   leg=nav.i+1,fresh=ok,stamp_ns=stamp,latched=lease.reason)
        if first:
            record('contact',raw=raw,flags=flags,left=m.is_left_pressed,right=m.is_right_pressed,
                   pose=nav.pose,leg=nav.i+1,uncertainty=nav.uncertainty,odom=data.get('odom'),
                   odom_age=now-data['ot'],fresh=ok,stamp_ns=stamp,latched=lease.reason,
                   speed_evidence=contact.speed_proof)
        if ok:
            data.update(raw=raw,flags=flags,bt=now,ir_source=stamp)
    def on_camera(m):
        if m.width==1280 and m.height==720 and m.k[0]>0 and m.k[4]>0:
            data['camera']=clock()
            data['frames']+=1
    def on_tf(m):
        for tr in m.transforms:
            key=tr.child_frame_id.lstrip('/')
            if key not in f.tags or tr.header.frame_id.lstrip('/')!=h['camera_frame']:
                continue
            stamp=(tr.header.stamp.sec,tr.header.stamp.nanosec)
            if stamp<=data['last_stamp'].get(key,(0,0)):
                continue
            data['last_stamp'][key]=stamp
            data['seen'][key]=data['seen'].get(key,0)+1
            if key==nav.wanted_tag():
                v=tr.transform.translation
                data['tag']=(key,(v.x,v.y,v.z),tr.header)
    qos=qos_profile_sensor_data
    node.create_subscription(Odometry,h['odom'],on_odom,qos)
    node.create_subscription(Bumper,h['bumper'],on_ir,qos)
    node.create_subscription(CameraInfo,'/camera/camera_info',on_camera,qos)
    node.create_subscription(TFMessage,'/tf',on_tf,qos)
    node.create_subscription(Bool,h['estop'],lambda m:lease.halt('E-stop') if m.data else None,10)
    def spin(until):
        while clock()<until and not interrupted and not lease.reason:
            rclpy.spin_once(node,timeout_sec=max(0.,min(.025,until-clock())))
    success=False
    try:
        spin(start+1.6)
        if interrupted or lease.reason or not lease.beat:
            raise RuntimeError(lease.reason or 'no start lease')
        if node.count_publishers(h['cmd']):
            raise RuntimeError('velocity topic already in use')
        driver=not node.count_publishers(h['odom'])
        camera=not node.count_publishers('/camera/image_raw')
        if node.count_publishers('/camera/image_rect') or node.count_publishers('/detections'):
            raise RuntimeError('another vision pipeline is running')
        if mode!='check':
            pub=node.create_publisher(Twist,h['cmd'],1)
        for cmd in children(h,driver,camera):
            jobs.append(subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=stream,
                                         stderr=subprocess.STDOUT,start_new_session=True))
        record('launch',mode=mode,driver=driver,camera=camera,domain=os.getenv('ROS_DOMAIN_ID'))
        ready=None
        while clock()-start<45:
            spin(clock()+.05)
            now=clock()
            if interrupted or lease.reason or any(p.poll() is not None for p in jobs):
                raise RuntimeError(lease.reason or 'startup interrupted or sensor process exited')
            if node.count_publishers(h['cmd'])>int(pub is not None):
                raise RuntimeError('unexpected cmd_vel publisher')
            if pub is not None:
                publish(ZERO)
            if (now-min(data['ot'],data['bt'])<.26 and now-data['camera']<1.2
                and node.count_publishers('/camera/image_rect') and node.count_publishers('/detections')
                and node.count_subscribers(h['cmd']) and abs(data['odom'][3])<.012
                and abs(data['odom'][4])<.055):
                ready=ready or now
                if now-ready>(3. if mode=='check' else .8):
                    break
            else:
                ready=None
        else:
            record('startup_missing',odom_age=now-data['ot'],bumper_age=now-data['bt'],
                   camera_age=now-data['camera'],odom=data.get('odom'),
                   image_rect=node.count_publishers('/camera/image_rect'),
                   detections=node.count_publishers('/detections'),
                   velocity_subscribers=node.count_subscribers(h['cmd']))
            raise RuntimeError('startup timeout: check /odom /bumper camera_info image_rect detections and cmd_vel subscriber')
        record('ready',raw=data['raw'],flags=data['flags'],odom=data['odom'],
               tags=data['seen'],camera_frames=data['frames'])
        if mode=='check':
            if data['tag']:
                key,xyz,header=data['tag']
                record('camera_check',tag=key,xyz=xyz,observation=camera_observation(h,key,xyz,age(header)))
            else:
                record('camera_check',warning='No expected TF observed at X')
            return 0
        if profile:
            record('loaded_trial',source=profile['source'],method=profile['method'],
                   turn_scale=nav.turn_scale,distance_scale=nav.distance_scale)
        offset=0.
        if warm:
            from warmup import standby
            offset=standby(nav,lease,data,node,jobs,interrupted,clock,spin,age,record)
        elif mode=='ready' or nav.station_start:
            if nav.station_start:record('placement',**nav.station_start)
            lease.armed.set()
            print('MOBILE_WAIT_FOR_GO',flush=True)
            while not lease.go.is_set():
                spin(clock()+.025)
                now=clock()
                graph=(node.count_publishers(h['cmd'])==1 and node.count_subscribers(h['cmd'])>0
                       and node.count_publishers(h['odom'])==1 and node.count_publishers(h['bumper'])==1)
                reason=check(h,now,lease.beat,data['ot'],data['bt'],graph,lease.reason)
                if now-data['camera']>1.2:
                    reason=reason or 'camera stale before start'
                if (reason or interrupted or any(job.poll() is not None for job in jobs)
                        or abs(data['odom'][3])>.012 or abs(data['odom'][4])>.055):
                    raise RuntimeError(reason or 'not stationary and ready')
                lease.send(ZERO)
            lease.armed.clear()
            data['tag']=None
        launched=clock()
        epoch=launched-offset
        record('start',mode=mode,warm_control_s=offset,pose=nav.pose,leg=nav.i+1,station_start=nav.station_start,
               first_leg_m=nav.errors()[0] if nav.station_start else r['legs'][0]['length'],
               straight_check=bool(nav.straight),ir_role="avoidance_only")
        tick=launched
        graph=True
        next_check=epoch
        while nav.state not in ('done','fault','probe_done'):
            lease.stage='ROS callbacks'
            spin(tick)
            now=clock()
            paused=lease.supervise(now)
            if paused and not paused['entered'] and not lease.reason:
                # Remain at zero while callbacks catch up. Require a heartbeat
                # and both sensor streams after braking, not cached samples.
                lease.stage='watchdog sensor refresh'
                while (not interrupted and not lease.reason
                       and min(data['ot'],data['bt'],lease.beat)<=paused['brake']
                       and clock()-paused['last']<h['link_timeout']):
                    spin(clock()+.01)
                now=clock()
                next_check=now
            lease.stage='ROS graph'
            if now>=next_check:
                graph=(node.count_publishers(h['cmd'])==1 and node.count_subscribers(h['cmd'])>0
                       and node.count_publishers(h['odom'])==1 and node.count_publishers(h['bumper'])==1)
                next_check=now+.25
            now=clock()
            if now-tick>.26 and not paused and not lease.reason:
                lease.supervise(now)
                if lease.pause:continue
            watchdog=lease.hold(now,nav,data['ot'],data['bt'],graph)
            if lease.pause and not watchdog:lease.halt('watchdog fresh data unavailable')
            if lease.deadline_event:
                record('deadline',detail=lease.deadline_event,held=bool(lease.pause))
                lease.deadline_event=None
            reason=check(h,now,lease.beat,data['ot'],data['bt'],graph,
                         lease.reason or (interrupted and interrupted[0]) or '')
            if any(p.poll() is not None for p in jobs):
                reason=reason or 'sensor process exited'
            if reason:
                lease.halt(reason)
                nav.stop(reason)
                break
            lease.stage='observations'
            obs=data['tag']
            data['tag']=None
            tag=camera_observation(h,obs[0],obs[1],age(obs[2])) if obs else None
            departure=lease.dock_signal(nav)
            touch=contact.take()
            speed_proof=contact.take_speed_proof()
            lease.stage='navigation'
            cmd=nav.tick(now-epoch,data['odom'],data['raw'],data['flags'],False,tag,ir_stamp=data['bt']-epoch,touch=touch,touch_speed_proof=speed_proof,watchdog=watchdog,
                         odom_stamp_ns=data['os'],odom_frames=data['of'],previous_cmd=lease.output)
            requested=cmd
            control_done=clock()
            lease.stage='publish'
            cmd=lease.send(requested,started=now,odom=data['ot'],bumper=data['bt'],nav=nav)
            lease.stage='telemetry'
            if watchdog and (nav.decision or {}).get('action')=='watchdog_verified':
                if not lease.release(watchdog,clock(),data['ot'],data['bt'],graph):
                    lease.halt('watchdog release interlock')
            record('sample',False,watchdog=watchdog,loop_late_s=now-tick,compute_s=control_done-now,touch=touch,touch_speed_proof=speed_proof,departure=departure,requested_cmd=requested,lease_reason=lease.reason,pose=nav.pose,odom=data['odom'],ir=data['raw'],flags=data['flags'],
                   cmd=cmd,leg=nav.i+1,state=nav.state,mode=nav.mode,errors=nav.errors(),
                   requested_tag=nav.wanted_tag(),translation_m=nav.travel,rotation_path_m=nav.turn_path,drive_path_m=nav.drive_path,idle_path_m=nav.idle_path,
                   turn_trim=nav.turn_info if nav.state in ('turn','square','realign','join_turn','view_turn','corner_entry','relief_turn') else None,
                   steering_limit=nav.steering_limit,decision=nav.decision,
                   camera_frames=data['frames'],tag_counts=dict(data['seen']),
                   corrected_tag=normalize(tag,nav.panels,h),local_reference=nav.refs.summary,range_gains=nav.refs.gains,
                   uncertainty=nav.uncertainty,tag=tag,vision=nav.vision,tag_residual=nav.tag_residual,
                   cautious=nav.cautious,unsupported_m=nav.path_s-nav.last_support,
                   control_s=now-epoch,ir_stamp=data['bt']-epoch,ir_source_ns=data['ir_source'],guard_detail=nav.guard_info,
                   odom_stamp_ns=data['os'],odom_frames=data['of'],odom_rx_s=data['ot']-epoch,
                   wheel_event=nav.stream.event,continuous_odom=nav.prev if nav.stream.mapped else None,
                   lateral_odom_m=nav.lateral_odom,tag_shift_m=nav.tag_shift,
                   guarded_approach=nav.range_guard,leg_fixes=nav.leg_fixes,wheel_tail=nav.tail.status(),
                   distance_scale=nav.distance_scale,turn_scale=nav.turn_scale,
                   ir_role='record_only' if nav.mode in ('station_approach','station_contact') else 'avoidance_only',map_gap_m=nav.map_gap,
                   fixed_camera=nav.filter.fixed_yaw,innovation_scores=nav.filter.scores,
                   visual_params=nav.filter.X[3:],vision_updates=nav.filter.count,
                   vision_outliers=nav.filter.rejections,innovation=nav.filter.innovation,
                   release_frames=nav.release_frames,
                   camera_xyz=obs[1] if obs else None,
                   ages=[now-data['ot'],now-data['bt'],now-lease.beat])
            for event in nav.events:
                record('transition',**event)
            nav.events.clear()
            tick=max(tick+.05,now+.01)
        success=nav.state==('probe_done' if mode=='probe' else 'done') and not lease.reason and not interrupted
        record('end',success=success,station_start=nav.station_start,full_course=not nav.station_start and success,leg=nav.i+1,reason=lease.reason or nav.reason,
               course_s=round(clock()-launched,3),
               tags=data['seen'],accepted=nav.used,pose=nav.pose)
    except BaseException as exc:
        lease.halt('exception')
        record('exception',detail=repr(exc))
        raise
    finally:
        lease.closed.set()
        if pub is not None:
            confirmed=False
            until=clock()+1.25
            stopped=None
            last_odom=data['ot']
            while clock()<until:
                publish(ZERO)
                try:
                    rclpy.spin_once(node,timeout_sec=.03)
                except Exception:
                    break
                if nav.reason=='odometry jump' and data['ot']!=last_odom:
                    last_odom=data['ot']
                    record('odom_after_stop',False,odom=data['odom'],stamp_ns=data['os'],
                           frames=data['of'],publishers=node.count_publishers(h['odom']))
                if (clock()-data['ot']<.22 and abs(data['odom'][3])<.012 and abs(data['odom'][4])<.055):
                    stopped=stopped or clock()
                    if clock()-stopped>.42:
                        confirmed=True
                        break
                else:
                    stopped=None
            record('zero',stationary=confirmed)
            success=success and confirmed and not lease.reason and not interrupted
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
            for p in jobs:
                try:
                    os.killpg(p.pid,sig)
                except ProcessLookupError:
                    pass
            sleep(.45)
            for p in jobs:
                p.poll()
            if all(p.returncode is not None for p in jobs):
                break
        stream.close()
        log.close()
        node.destroy_node()
        rclpy.shutdown()
    if success and mode=='trial' and not from_station:
        try:
            save(ROOT/'trial.json',learn(nav,ROOT.name),h)
        except ValueError as exc:
            print('No calibration saved:',exc)
            return 2
    return 0 if success else 2


if __name__=='__main__':
    sys.exit(main(*sys.argv[1:]))
