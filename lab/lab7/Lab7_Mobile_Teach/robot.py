"""Pi endpoint. Run through bootstrap.sh in an isolated run directory."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
from time import monotonic as clock,sleep

from motion import Controller, ZERO
from safety import check,valid
ROOT=Path(__file__).resolve().parent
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


class Lease:
    """One lock serializes all publications, including the independent zero watchdog."""
    def __init__(self,hw,publish):
        self.h=hw
        self.publish=publish
        self.lock=threading.RLock()
        self.last=0.
        self.output=ZERO
        self.latest=None
        self.beat=0.
        self.reason=''
        self.closed=threading.Event()
        self.used=0

    def halt(self,reason):
        with self.lock:
            self.reason=self.reason or reason
            self.output=ZERO
            self.publish(ZERO)

    def send(self,cmd,*,started=None,odom=None,bumper=None):
        """Choose and publish under one lock. Never renew a stale nonzero command."""
        with self.lock:
            now=clock()
            if not valid(self.h,cmd):
                self.reason=self.reason or 'invalid command'
            if cmd!=ZERO and not self.reason:
                if started is None or odom is None or bumper is None:
                    self.reason='missing command timestamps'
                elif now-started>.26 or (self.last and now-self.last>.26):
                    self.reason='control watchdog'
                else:
                    self.reason=check(self.h,now,self.beat,odom,bumper,True)
            actual=ZERO if self.reason else cmd
            self.last=now
            self.output=actual
            self.publish(actual)
            return actual

    def monitor(self):
        while not self.closed.wait(.04):
            with self.lock:
                if self.last and clock()-self.last>.26:
                    self.halt('control watchdog')
                elif self.beat and clock()-self.beat>self.h['link_timeout']:
                    self.halt('SSH lease expired')

    def read_master(self):
        try:
            for line in sys.stdin.buffer:
                if self.closed.is_set():return
                if len(line)>512 or line.strip()==b'stop':break
                req=json.loads(line)
                with self.lock:
                    self.beat=clock()
                    self.latest=req
        finally:
            if not self.closed.is_set():self.halt('Controller disconnected')

    def input(self,now,gate):
        with self.lock:
            d=self.latest
            if not d:return ZERO,''
            # A timestamp echoed from this Pi also rejects packets queued in SSH.
            age=now-d['echo']
            if not -.02<=age<=.38 or gate!=d['gate']:
                return ZERO,''
            op=''
            if d['seq']>self.used:
                self.used=d['seq']
                op=d['op']
            return tuple(d['cmd']),op

def main(mode):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from nav_msgs.msg import Odometry
    from create_msgs.msg import Bumper
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool
    h=json.loads((ROOT/'config/hardware.json').read_bytes())
    if mode not in ('teach','play','auto'):raise ValueError('Unknown mode')
    nav=Controller(None if mode=='teach' else json.loads((ROOT/'route.json').read_bytes()),mode=='auto')
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('lab7_teach')
    jobs=[]
    pub=None
    def publish(cmd):
        if pub is not None:
            m=Twist()
            m.linear.x,m.angular.z=map(float,cmd)
            pub.publish(m)
    lease=Lease(h,publish)
    interrupted=[]
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
        signal.signal(sig,lambda *args:interrupted.append('operator interrupt'))
    for target in (lease.read_master,lease.monitor):
        threading.Thread(target=target,daemon=True).start()
    data={'ot':0.,'bt':0.}
    start=clock()
    log=open('robot.jsonl','w',encoding='utf8',buffering=1)
    stream=open('sensors.log','w',encoding='utf8')
    def record(kind,verbose=True,**values):
        line=json.dumps(dict(event=kind,elapsed=round(clock()-start,3),**values),separators=(',',':'))
        log.write(line+'\n')
        if verbose:print(line,flush=True)
    def fresh(m):
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        age=(node.get_clock().now().nanoseconds-stamp)/1.e9
        return stamp,not stamp or -.10<=age<=h['data_timeout']
    def on_odom(m):
        stamp,ok=fresh(m)
        if ok and (not stamp or stamp>data.get('os',0)):
            data.update(odom=odometry(m),ot=clock(),os=stamp)
    def on_ir(m):
        raw,flags,hit=infrared(m)
        if hit:lease.halt('Physical bumper')
        stamp,ok=fresh(m)
        if ok and (not stamp or stamp>data.get('bs',0)):
            data.update(raw=raw,flags=flags,bt=clock(),bs=stamp)
    node.create_subscription(Odometry,h['odom'],on_odom,qos_profile_sensor_data)
    node.create_subscription(Bumper,h['bumper'],on_ir,qos_profile_sensor_data)
    node.create_subscription(Bool,h['estop'],lambda m:lease.halt('E-stop') if m.data else None,10)
    def spin(until):
        while clock()<until and not interrupted and not lease.reason:
            rclpy.spin_once(node,timeout_sec=max(0.,min(.025,until-clock())))
    def graph():
        return (node.count_publishers(h['cmd'])==1 and node.count_subscribers(h['cmd'])>0
                and node.count_publishers(h['odom'])==1 and node.count_publishers(h['bumper'])==1)
    success=False
    try:
        spin(start+1.6)
        if interrupted or lease.reason or not lease.beat:raise RuntimeError(lease.reason or 'No control link')
        if node.count_publishers(h['cmd']):raise RuntimeError('Velocity topic already in use')
        pub=node.create_publisher(Twist,h['cmd'],1)
        if not node.count_publishers(h['odom']):
            jobs.append(subprocess.Popen(['ros2','launch','create_bringup','create_2.launch'],
                         stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True))
        record('launch',mode=mode,driver=bool(jobs))
        ready=None
        while clock()-start<45:
            spin(clock()+.05)
            now=clock()
            if interrupted or lease.reason or any(p.poll() is not None for p in jobs):
                raise RuntimeError(lease.reason or 'Startup interrupted or driver exited')
            if node.count_publishers(h['cmd'])>1:raise RuntimeError('Another velocity publisher')
            publish(ZERO)
            if (now-min(data['ot'],data['bt'])<.26 and graph()
                    and abs(data['odom'][3])<.012 and abs(data['odom'][4])<.055):
                ready=ready or now
                if now-ready>.8:break
            else:ready=None
        else:raise RuntimeError('Startup timeout: odom, bumper, driver or cmd_vel')
        tick=clock()
        next_check=tick
        graph_ok=False
        last_count=0
        stale_since=None
        while nav.state!='done':
            spin(tick)
            now=clock()
            if now>=next_check:
                graph_ok=graph()
                next_check=now+.25
            reason=check(h,now,lease.beat,data['ot'],data['bt'],graph_ok,
                         lease.reason or (interrupted and interrupted[0]) or '')
            if reason or any(p.poll() is not None for p in jobs):raise RuntimeError(reason or 'Driver exited')
            cmd,op=lease.input(now,nav.gate)
            with lease.lock:
                age=now-lease.latest['echo'] if lease.latest else 1e9
            if age>.38:
                stale_since=stale_since or now
                if now-stale_since>2.:raise RuntimeError('No fresh display feedback')
                cmd,op=ZERO,'pause'
            else:stale_since=None
            if not valid(h,cmd):raise RuntimeError('Bad manual command')
            out=nav.tick(now,data['odom'],cmd,op)
            sent=lease.send(out,started=now,odom=data['ot'],bumper=data['bt'])
            if lease.reason:raise RuntimeError(lease.reason)
            if nav.teach and len(nav.steps)!=last_count:
                for block in nav.steps[last_count:]:record('block',block=block)
                last_count=len(nav.steps)
            record('status',stamp=now,gate=nav.gate,state=nav.state,index=nav.i,marks=nav.marks,
                   total=len(nav.steps),info=nav.info,s=round(nav.w.s,4),a=round(math.degrees(nav.w.a),2),
                   pose=[nav.w.x,nav.w.y,nav.w.a],odom=data['odom'],raw=data['raw'],flags=data['flags'],
                   manual=cmd,op=op,cmd=sent,ack=lease.used)
            tick=max(now+.01,tick+.05)
        success=True
    except BaseException as exc:
        lease.halt('exception')
        record('error',reason=str(exc))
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

    if success and nav.teach:
        (ROOT/'route.json').write_text(json.dumps(nav.route))
    if success:print(json.dumps(dict(event='complete',blocks=len(nav.steps))),flush=True)
    return 0 if success else 2

if __name__=='__main__':sys.exit(main(sys.argv[1]))
