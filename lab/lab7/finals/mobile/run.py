#!/usr/bin/env python3
"""Ubuntu controller. Tar over OpenSSH followed by a live command lease."""
import argparse
import io
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import tarfile
import threading
import queue
import time
import uuid

from field import ROOT,setup

from learned import load, save

FILES=['warmup.py','speeds.py','deadline.py','config','vendor','field.py','learned.py','straight.py','junction.py','recovery.py','station.py','navigation.py','visual.py','references.py','panels.py','tail.py','closing.py','wheel_stream.py','resume.py','survey.py','robot.py','bootstrap.sh','safety.py']


def bundle(profile=None):
    out=io.BytesIO()
    with tarfile.open(fileobj=out,mode='w:gz') as tar:
        for name in FILES:
            p=ROOT/name
            for f in sorted(p.rglob('*')) if p.is_dir() else [p]:
                if f.is_file() and not f.is_symlink() and '__pycache__' not in f.parts:
                    tar.add(f,arcname=f.relative_to(ROOT).as_posix())
        if profile is not None:
            blob=json.dumps(profile).encode()
            item=tarfile.TarInfo('race_profile.json')
            item.size=len(blob)
            tar.addfile(item,io.BytesIO(blob))
    return out.getvalue()


def wait_for_enter(station=None,*,placement=None):
    if sys.platform.startswith('linux'):
        import termios
        termios.tcflush(sys.stdin,termios.TCIFLUSH)
    if placement:print(f">>> Station {placement} test | Confirm position, facing into station and bumper free. Press ENTER to turn around. Ctrl+C cancels.",flush=True)
    elif station:print(f'>>> Station {station} stopped. After loading, press ENTER to leave. Ctrl+C cancels.',flush=True)
    else:print('MOBILE READY | Press ENTER to start driving. Ctrl+C cancels.',flush=True)
    while True:
        line=os.read(sys.stdin.fileno(),4096)
        if not line:
            return False
        if line in (b'\n',b'\r\n'):
            return True
        print('Press Enter alone to continue, Ctrl+C to cancel.',flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    choice=parser.add_mutually_exclusive_group()
    choice.add_argument('--check',action='store_true',help='launch and inspect sensors only')
    choice.add_argument('--prepare',action='store_true',help='verify Pi software without launching hardware')
    choice.add_argument('--speeds',action='store_true',help='show speed settings and allowed ranges offline')
    choice.add_argument('--local',action='store_true',help='validate payload without SSH')
    choice.add_argument('--survey',action='store_true',help='low-speed course mapping, limited escape after verified low-speed side touch')
    choice.add_argument('--trial',action='store_true',help='drive full practice route and save calibration')
    choice.add_argument('--probe',action='store_true',help='short Tag 3 / wheel check, no rotation or profile')
    choice.add_argument('--replay',metavar='JSONL',help='local log replay only, no ROS, SSH or saving calibration')
    choice.add_argument('--ready',action='store_true',help='deploy race now and wait for Enter to start')
    parser.add_argument('--wait-go',action='store_true',help='preload survey at X, then wait for Enter before motion')
    parser.add_argument('--current-field',action='store_true',help='use current field and matching route geometry for offline replay only')
    parser.add_argument('--current-panels',action='store_true',help='replay with the current optical and turn calibration')
    parser.add_argument('--from','--from-station',dest='from_station',type=str.upper,choices=('A','B','C'),
                        help='start at a dock facing in, press ENTER to turn and drive remaining legs (default survey)')
    parser.add_argument('--back-cm',type=float,default=0.,help='centre offset from dock towards entrance in cm, placement only')
    args=parser.parse_args()
    if args.wait_go and (not args.survey or args.from_station):
        parser.error('Use --survey --wait-go at X. Station starts already wait for Enter.')
    if args.wait_go and not sys.stdin.isatty():parser.error('Start confirmation requires a terminal')
    if args.from_station and any((args.ready,args.check,args.prepare,args.probe,args.replay is not None)):
        parser.error('--from is for --survey, --trial or --local only')
    if args.from_station and not (args.trial or args.local):args.survey=True
    if args.current_panels and args.replay is None:parser.error('--current-panels requires --replay')
    if args.current_field and args.replay is None:
        parser.error('--current-field requires --replay')
    from speeds import summary
    try:
        _,h,r=setup()
    except (ValueError,OSError) as exc:
        parser.error(str(exc))
    if args.replay is None:print(summary(h),flush=True)
    if args.speeds:
        from speeds import LIMITS
        print('Setting                        request        allowed')
        for key,(_,low,high) in LIMITS.items():
            ceiling=f"{high:.3f}" if high is not None else "hardware.json"
            print(f"{key:30s} {h['speeds'][key]:7.3f}      {low:.3f} - {ceiling}")
        return 0
    from station import start_plan
    try:
        placement=start_plan(r,args.from_station,args.back_cm)
    except ValueError as exc:
        parser.error(str(exc))
    if placement:
        from math import degrees
        x,y,a=placement['pose']
        print(f"TEST FROM {args.from_station} | centre ({x:.3f}, {y:.3f}) m, heading {degrees(a):.0f} deg into station. Bumper must be free.",flush=True)
        print(f"ENTER to turn. Leg {placement['leg']}, {placement['distance_m']:.3f} m back to junction, then Tag {placement['exit_tag']}. No race profile saved.",flush=True)
        if not args.local and not sys.stdin.isatty():parser.error('Station start requires an interactive terminal')
    if args.replay is not None:
        from replay import compare
        print(json.dumps(compare(Path(args.replay),current_field=args.current_field,current_panels=args.current_panels),ensure_ascii=False,indent=2))
        return 0
    mode=next((k for k in ('local','prepare','check','trial','probe','ready','survey') if getattr(args,k)),'race')
    manual=r.get('station_wait')=='enter'
    active=ROOT/'learned'/'race_profile.json'
    profile=None
    if mode in ('trial','local','survey'):
        from straight import load_start
        prior=load_start(ROOT/'config')
        if mode=='survey':
            from survey import configure
            configure(h,r,prior)
            if r.get('survey_cruise_mps',.040)>h['max_v']:
                print(f"Survey requested {r['survey_cruise_mps']:.3f} m/s, active limit {h['max_v']:.3f} m/s.",flush=True)
            if not manual:print('Survey station waits (seconds)',r['dwell_s'],flush=True)
            print(f'SURVEY | Clear straight up to {h["max_v"]:.3f} m/s, see speed settings above. Stop with Ctrl+C. Supervise automatic short rollback after eligible side contact.',flush=True)
        if not placement:print('Practice start:', 'Tag 3 + odometry, IR avoidance only, no spin',flush=True)
    if mode in ('race','ready'):
        try:
            profile=load(active,h)
        except ValueError as exc:
            parser.error(str(exc))
        if args.ready and not sys.stdin.isatty():
            parser.error('--ready requires an interactive terminal')
        print('Loading trial',profile['source'],'| direct start, no scan',flush=True)
    if manual and mode in ('survey','trial','race','ready'):
        if not sys.stdin.isatty():parser.error('Station release needs an interactive terminal')
        remaining=[q['dock'] for q in r['legs'][(placement['leg']-1 if placement else 0):] if q.get('dock')]
        if remaining:print('Stations '+' / '.join(remaining)+': wait for ENTER after loading. No automatic timeout.',flush=True)
    data=bundle(profile)
    if args.local:
        from panels import load as panel_calibration
        print('Panel calibration loaded from',len(panel_calibration()['source']),'training runs')
        print('Offline only | target',h['host'],'| start',args.from_station or r['start'],'| waits','Enter' if manual else r['dwell_s'])
        print('Leg    Origin (x, y) m       Target (x, y) m     Length     Reference / wait')
        for number,leg in enumerate(r['legs'],1):
            if placement and number<placement['leg']:continue
            first=placement and number==placement['leg']
            x,y=placement['pose'][:2] if first else leg['origin']
            length=placement['distance_m'] if first else leg['length']
            u,v=leg['to']
            note='Tag '+leg['tag'] if leg.get('tag') else ''
            if leg.get('dock'):
                station=leg['dock']
                note=f'{station}  Enter' if manual else f"{station}  {r['dwell_s'][station]} s"
            if leg.get('finish'):note+='  finish'
            print(f"{number:2d}   ({x:6.3f}, {y:6.3f})  ->  ({u:6.3f}, {v:6.3f})    {length:.3f} m    {note}")
        print('Valid map,',len(r['legs'])-(placement['leg']-1 if placement else 0),'legs, SSH payload',len(data),'bytes')
        return 0
    host=h['host']
    if not re.fullmatch(r'[a-zA-Z0-9_]+@[a-zA-Z0-9_.-]+',host):
        raise ValueError('Invalid SSH host')
    ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=7','-o','ServerAliveInterval=2',
         '-o','ServerAliveCountMax=2',host]
    key=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]
    remote='lab7_mobile/runs/'+key
    output=ROOT/'runs'/key
    output.mkdir(parents=True)
    print('Run',key,'on',host,'| local log',output,flush=True)
    subprocess.run(ssh+['set -e; umask 077; mkdir -p lab7_mobile/runs; mkdir '+remote+
                         '; cd '+remote+'; tar xzf -'],input=data,check=True,timeout=70)
    if profile is not None:
        save(output/'race_profile.json',profile,h)
    command='cd '+remote+' && exec bash bootstrap.sh '+shlex.quote(h['ros_setup'])+' '+('survey-ready' if args.wait_go else mode)
    if placement:command+=' '+args.from_station+' '+str(args.back_cm)
    with (output/'session.log').open('wb') as stream:
        p=subprocess.Popen(ssh+[command],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT,start_new_session=True)
        prompts=queue.SimpleQueue()
        answers=queue.SimpleQueue()
        release=threading.Event()
        cancel=threading.Event()
        def reader():
            for line in p.stdout:
                stream.write(line)
                stream.flush()
                print(line.decode('utf8','replace').rstrip(),flush=True)
                if (mode=='ready' or placement or args.wait_go) and line.strip()==b'MOBILE_WAIT_FOR_GO':
                    prompts.put(b'go')
                elif manual and re.fullmatch(rb'MOBILE_STATION [ABC]-[0-9]+',line.strip()):
                    prompts.put(b'depart '+line.strip().split()[1])
            prompts.put(None)
        def keys():
            while True:
                item=prompts.get()
                if item is None:return
                ok=False
                try:
                    if item==b'go':
                        ok=wait_for_enter(placement=args.from_station) if placement else wait_for_enter()
                    else:ok=wait_for_enter(chr(item[7]))
                finally:
                    if not ok:cancel.set()
                if not ok:return
                answers.put(item)
                release.set()
        threading.Thread(target=keys,daemon=True).start()
        thread=threading.Thread(target=reader,daemon=True)
        thread.start()
        try:
            while p.poll() is None and not cancel.is_set():
                if release.is_set():
                    release.clear()
                    while not answers.empty():p.stdin.write(answers.get()+b'\n')
                p.stdin.write(b'live\n')
                p.stdin.flush()
                release.wait(.15)
        except (KeyboardInterrupt,BrokenPipeError):
            print('Stopping. Waiting for remote safety latch.',flush=True)
        finally:
            try:
                p.stdin.write(b'stop\n')
            except (OSError,ValueError):
                pass
            try:
                p.stdin.close()
            except OSError:
                pass
            try:
                p.wait(timeout=14)
            except subprocess.TimeoutExpired:
                p.terminate()
                p.wait(timeout=6)
            thread.join(3)
            p.stdout.close()
    if mode!='prepare':
        try:
            more=' trial.json' if mode=='trial' and not placement and p.returncode==0 else ''
            archive=subprocess.run(ssh+['cd '+remote+' && tar czf - robot.jsonl sensors.log config'+more],
                                   capture_output=True,timeout=30,check=True)
            with tarfile.open(fileobj=io.BytesIO(archive.stdout)) as tar:
                for item in tar:
                    if item.isfile() and item.name in {'robot.jsonl','sensors.log','trial.json','config/hardware.json',
                            'config/field.json','config/route.json','config/tags.yaml','config/camera.yaml','config/trial_start.json',
                            'config/observations.json','config/speeds.json'}:
                        dest=output/item.name
                        dest.parent.mkdir(exist_ok=True)
                        dest.write_bytes(tar.extractfile(item).read())
        except (OSError,subprocess.SubprocessError,tarfile.TarError) as exc:
            print('Retrieval failed:',exc,'| remote copy:',host+':~/'+remote)
            if mode=='trial':
                return 2
    if mode=='trial' and not placement and p.returncode==0:
        try:
            record=load(output/'trial.json',h)
            if record['source']!=key:
                raise ValueError('Record is not from this trial')
            save(active,record,h)
            print('Trial saved:',active,'| next run: python3 run.py --ready',flush=True)
        except (OSError,ValueError) as exc:
            print('Trial not saved:',exc)
            return 2
    if (output/'robot.jsonl').exists():
        from diagnose import report
        try:
            report(output/'robot.jsonl')
            if mode=='survey':
                from survey import build
                result=build(output/'robot.jsonl')
                print('Survey:',output/'survey.svg','| contact regions:',len(result['contacts']))
        except (OSError,ValueError,KeyError) as err:
            print('Diagnostic summary unavailable:',err)
    if mode=='survey' and not (output/'survey.json').exists():
        return 2
    return p.returncode


if __name__=='__main__':
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    sys.exit(main())
