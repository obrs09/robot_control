"""Offline replay. Recorded feedback ceases to be predictive at the first different command."""
import json
import math
from field import setup
from navigation import Navigator
from straight import load_start
from survey import configure
from learned import load

def translate_pose(pose,source,target):
    """Translate map poses only. Wheel and camera samples are robot-relative."""
    x,y,a=pose
    if source==target:return x,y,a
    offset={'legacy':0.,'X':.07}
    return x,y+(offset[source]-offset[target]),a

def compare(source,*,current_field=False,reference_config=None,current_panels=False):
    data=source.read_bytes()
    if source.suffix=='.gz':
        import gzip
        data=gzip.decompress(data)
    rows=[json.loads(x) for x in data.splitlines() if x.strip()]
    start=next(x for x in rows if x['event']=='start')
    samples=[x for x in rows if x['event']=='sample']
    cfg=source.parent/'config'
    mode=start['mode']
    placement=start.get('station_start') or {}
    from panels import load as panel_calibration
    recorded_field=setup(cfg)[0]
    def build():
        f,h,r=setup(cfg)
        if current_field:
            f,_,updated=setup(reference_config)
            # The map and its vertices form a single geometry. Keep the run's
            # hardware, speed policy and waiting times for a fair comparison.
            for key in ('start','legs','first_leg_m','start_heading_deg','station_approach_m','survey_wait_at_stations','station_wait'):
                if key in updated:
                    r[key]=updated[key]
                else:
                    r.pop(key,None)
        gains=load_start(cfg)
        if mode=='survey':
            configure(h,r,gains)
        race=mode in ('race','ready')
        profile=load(source.parent/'race_profile.json',h) if race else None
        return Navigator(f,h,r,trial=not race,straight=gains,probe=mode=='probe',profile=profile,
                         from_station=placement.get('station'),back_cm=placement.get('back_cm',0.),
                         panels=panel_calibration() if current_panels else (panel_calibration(cfg) if (cfg/'observations.json').exists() else None))
    def tick(n,x,quiet=False):
        if x.get('departure'):n.departure=x['departure']
        cmd=n.tick(x['control_s'],x['odom'],n.h['ir_baseline'] if quiet else x['ir'],
                      [False]*6 if quiet else x['flags'],False,x.get('tag'),ir_stamp=x['ir_stamp'],touch=x.get('touch'),
                      touch_speed_proof=x.get('touch_speed_proof'),watchdog=x.get('watchdog'),
                      odom_stamp_ns=x.get('odom_stamp_ns'),odom_frames=x.get('odom_frames'),
                      previous_cmd=getattr(n,'replay_cmd',None))
        n.replay_cmd=cmd
        return cmd
    out=dict(samples=len(samples),mode=mode,first_difference=None,
             recorded_end=next((q for q in rows if q['event']=='end'),None))
    n=build()
    warm=[q for q in rows if q['event']=='warm_sample']
    if warm:
        out['warm_samples']=len(warm)
        for q in warm:
            if any(tick(n,q)) or any(q['cmd']) or n.state!=q['state']:
                out['first_difference']=dict(phase='warmup',t=q['control_s'],state=n.state)
                return out
            n.events.clear()
    out['station_start']=placement or None
    out['panel_source']='current' if current_panels else 'recorded'
    out["field_source"]=("reference" if reference_config else "current") if current_field else "recorded"
    out["dock_targets"]={k['dock']:k['to'] for k in n.route['legs'] if k.get('dock')}
    out["tag2_xy_m"]=n.field.tags["2"][:2]
    for i,x in enumerate(samples,1):
        cmd=tick(n,x)
        if x['state']!=n.state or math.dist(x['cmd'],cmd)>1e-7:
            out['first_difference']=dict(sample=i,t=x['control_s'],leg=x['leg'],old=x['cmd'],new=cmd,
                                         state=n.state,reason=n.reason)
            if n.stream.event:out['wheel_event']=n.stream.event
            event=next((event for event in reversed(n.events)
                        if event['reason'] in ('station exit fixed camera verified','return junction verified','turn odometry verified, realign for fresh views')),None)
            if event:
                out['exit_recheck']=event
                if event['reason']=='turn odometry verified, realign for fresh views':
                    out['verification_span_s']=event['views'][-1][0]-event['views'][0][0]
                else:out['wait_s']=n.time-n.enter
            break
    # Re-seed a separate, short test from the last 0.35 s up to Tag 6 braking.
    # This does not claim to know where the new controller would have driven.
    k=next((i for i,x in enumerate(samples) if x['leg']==3 and x['state']=='settle'),None)
    if k is not None and k>=7 and samples[k-7]['state']=='drive':
        window=samples[k-7:k+1]
        a,b=window[0],window[-1]
        def inspect(quiet):
            n=build()
            n.i=2
            n.reset_leg()
            n.state='drive'
            n.x,n.y,n.yaw=translate_pose(a['pose'],recorded_field.frame,n.field.frame)
            n.progress_time=n.enter=a['control_s']
            # Keep the new scale. Never import a legacy wall-derived calibration.
            # This isolated window starts mid-straight, after the exit phase.
            n.exit_pending=False
            n.straight_fix={'verified':True}
            poses=[]
            for x in window:
                cmd=tick(n,x,quiet)
                poses.append(n.pose)
            return poses,dict(remaining_m=n.errors()[0],progress_m=a['errors'][0]-n.errors()[0],
                              state=n.state,cmd=cmd,tag_shift_m=n.tag_shift)
        poses,actual=inspect(False)
        alt,flat=inspect(True)
        out['tag6_window']=dict(start=a['control_s'],stop=b['control_s'],
            recorded_progress_m=a['errors'][0]-b['errors'][0],
            wheel_m=sum(math.dist(u['odom'][:2],v['odom'][:2]) for u,v in zip(window,window[1:])),
            recorded_ir=actual,quiet_ir=flat,max_pose_difference=max(map(math.dist,poses,alt)))
    if out['recorded_end'] and out['recorded_end']['reason']=='map clearance':
        from statistics import median
        leg=out['recorded_end']['leg']
        drive=[q for q in samples if q['leg']==leg and q['state']=='drive']
        n=build()
        n.i=leg-1
        n.reset_leg()
        n.state='drive'
        old=new=0
        low_old=low_new=0
        previous=None
        for x in drive:
            n.time=x['control_s']
            n.ir_stamp=x['ir_stamp']
            n.x,n.y,n.yaw=translate_pose(x['pose'],recorded_field.frame,n.field.frame)
            if previous:
                n.travel+=math.dist(previous[:2],x['odom'][:2])
            previous=x['odom']
            if not n.sensor_history or n.ir_stamp>n.sensor_history[-1][0]:
                signal=[max(0,(v-b)/g)/a for v,b,g,a in zip(x['ir'],n.h['ir_baseline'],n.h['ir_gain'],n.ratios)]
                n.sensor_history.append((n.ir_stamp,signal))
            z=[median(u) for u in zip(*(v for _,v in n.sensor_history))]
            cmd=n.steer(z,x['flags'],*n.errors(),n.h['max_v'])
            old+=int(x['mode']=='escape_left')
            new+=int(n.mode=='escape_left')
            if x['ir'][5]<n.h['ir_baseline'][5]+58*n.ratios[5]:
                low_old+=int(x['mode']=='escape_left')
                low_new+=int(n.mode=='escape_left')
        x=samples[-1]
        gap=recorded_field.clear(*x['pose'][:2])-n.h['radius']
        out['steering_only']=dict(leg=leg,frames=len(drive),old_escape_left=old,new_escape_left=new,
            old_below_trigger=low_old,new_below_trigger=low_new,old_map_gap_m=gap,
            old_remaining=x['errors'][0],old_cross=x['errors'][1],old_last_ir=x['ir'],
            physical_contacts=sum(q['event']=='contact' for q in rows),
            note='Steering-only comparison on fixed recorded poses. No prediction of the new track.')
    out['scope']='Commands only to first divergence. Tag 6 is a separate recorded-state regression, not a new drive.'
    return out
