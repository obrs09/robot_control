"""Empirical plant identification. Only raw measurements and commands are used.
Run python3 identify.py to reproduce the calibration and compact scenario tapes.
"""
from math import atan2,hypot,cos,sin,pi,log,exp,dist,degrees
from statistics import median
from collections import defaultdict,Counter
from bisect import bisect_right
from pathlib import Path
import json,gzip
from field import ROOT,wrap,setup
from navigation import camera_observation
from simulate import DT

DATA=ROOT/'recordings'
REPORT=ROOT/'reports'
# Identification uses the captured calibration route, never a later edit.
FIELD,H,R=setup(ROOT/'evidence/field426/config')

def load(p):
    with gzip.open(p,'rb') as f:
        return [json.loads(r) for r in f]

def stats(values):
    a=sorted(values)
    if not a:return dict(n=0)
    return dict(n=len(a),median=median(a),p05=a[round(.05*(len(a)-1))],p95=a[round(.95*(len(a)-1))],max=a[-1],min=a[0])

def unique(rows,col):
    return [r for i,r in enumerate(rows) if not i or r[col]!=rows[i-1][col]]

def travel(a,b):
    x,y,t=a[:3]
    return (b[0]-x)*cos(t)+(b[1]-y)*sin(t)

def fit_response(rows):
    """Nonnegative impulse response from issued commands to actual OI position increments.
    Fit successive fresh odometry samples, not the repeated 20 Hz controller views.
    """
    size=round(H['data_timeout']/DT)+1
    times=[r[0] for r in rows]
    obs=unique(rows,9)
    pairs=[[],[]]
    for a,b in zip(obs,obs[1:]):
        dt=(b[9]-a[9])*1e-9
        if not 0<dt<=H['data_timeout']:continue
        dx=travel(a[4],b[4]);da=wrap(b[4][2]-a[4][2])
        if abs(dx)>.055 or abs(da)>.26:continue
        for j,y in enumerate((dx/dt,da/dt)):
            # Average command over the same odometry interval shifted by each lag.
            xx=[]
            for k in range(size):
                end=b[11]-k*DT
                begin=end-dt
                idx=bisect_right(times,begin)-1
                s=0.
                while idx<len(rows) and begin<end:
                    stop=min(end,times[idx+1]) if idx+1<len(rows) else end
                    if idx>=0:s+=rows[idx][3][j]*(stop-begin)
                    idx+=1
                    begin=stop
                xx.append(s/dt)
            pairs[j].append((xx,y))
    kernels=[]
    for data in pairs:
        M=[[sum(x[i]*x[j] for x,y in data) for j in range(size)] for i in range(size)]
        b=[sum(x[i]*y for x,y in data) for i in range(size)]
        w=[0.]*size
        for _ in range(400):
            prev=w[:]
            for i in range(size):
                if M[i][i]:
                    w[i]=max(0.,w[i]+(b[i]-sum(a*c for a,c in zip(M[i],w)))/M[i][i])
            if dist(prev,w)<1e-8:break
        kernels.append(w)
    return kernels,pairs

def errors(kernels,pairs):
    return [stats(abs(y-sum(a*b for a,b in zip(x,w))) for x,y in pairs[j] if any(x)) for j,w in enumerate(kernels)]

def scan(rows):
    z=[r for r in rows if r[2]=='scan']
    if not z:return None
    # Known half width from the fixed map at the start. Use both opposing
    # walls of each complete rotation to reduce lateral placement bias.
    sweep=sum(wrap(b[4][2]-a[4][2]) for a,b in zip(z,z[1:]))
    if sweep<2*pi or any(abs(wrap(b[4][2]-a[4][2]))>.26 for a,b in zip(z,z[1:])):return None
    pre=[q for q in rows if q[0]<z[0][0] and q[7] and q[7][0]=='3']
    post=[q for q in rows if q[0]>z[-1][0] and q[7] and q[7][0]=='3']
    gain=None
    if pre and post:
        a,b=pre[-1],post[0]
        gain=(2*pi+atan2(a[7][2],a[7][1])-atan2(b[7][2],b[7][1]))/(2*pi+wrap(b[4][2]-a[4][2]))
    bins=defaultdict(list)
    for r in unique(z,4):
        # Angle of nearest wall normal relative to the forward axis.
        deg=degrees((-r[4][2])%pi-pi/2)
        bins[round(deg/5)*5].append(r[5])
    return gain,bins

def gradients(rows,tagstats):
    """Measure range change per wheel metre. Pair distant portions of a
    straight and compare the two 2D tag vectors in a common odometry frame.
    Never pass a controller estimate or actual target coordinates into a fit.
    """
    result={};tapes={};irdata=[];angles={}
    times=[r[11] for r in rows]
    for leg in (1,2,3,6,7,8):
        key=R['legs'][leg-1]['tag']
        z=[r for r in rows if r[1]==leg and r[2]=='drive' and r[7] and r[7][0]==key and r[8]]
        if len(z)<3:continue
        pts=[]
        for r in z:
            _,u,v,age=camera_observation(H,key,r[8],r[7][3]) or r[7]
            i=max(0,bisect_right(times,r[0]-age)-1)
            x,y,a=rows[i][4][:3]
            cx,cy=H['base_from_camera'][:2]
            pts.append((x+cx*cos(a)-cy*sin(a),y+cx*sin(a)+cy*cos(a),
                        (u-cx)*cos(a)-(v-cy)*sin(a),(u-cx)*sin(a)+(v-cy)*cos(a)))
            tagstats[key].append([age,hypot(u,v),abs(atan2(v,u))])
        third=len(z)//3
        slopes=[];side=[]
        for x,y,u,v in pts[:third]:
            for a,b,c,d in pts[-third:]:
                dx,dy=a-x,b-y
                if hypot(dx,dy)>.70:
                    slopes.append(((u-c)*dx+(v-d)*dy)/(dx*dx+dy*dy))
                    side.append(((v-d)*dx-(u-c)*dy)/(dx*dx+dy*dy))
        if not slopes:continue
        g=median(slopes)
        angles[str(leg)]=atan2(median(side),g)
        # Robust local detrending in odometry coordinates. Residuals are
        # paired (bearing and range) and kept in their original time order.
        cloud=[(x+u/g,y+v/g) for x,y,u,v in pts]
        phi=median(q[4][2] for q in z[len(z)//3:2*len(z)//3])
        events=[]
        for i,r in enumerate(z):
            near=cloud[max(0,i-3):i+4]
            ex,ey=[q-median(axis) for q,axis in zip(cloud[i],zip(*near))]
            _,_,u,v=pts[i]
            m=hypot(u,v)
            dr=(u*ex+v*ey)/m
            da=(u*ey-v*ex)*g/(m*m)
            age=r[7][3]
            interval=z[i+1][0]-r[0] if i+1<len(z) else z[1][0]-z[0][0]
            events.append([round(j,7) for j in (interval,age,dr,da,m/g)])
            if leg in (2,3,7):
                # Estimate wall depth from camera projection in the local
                # straight, not from the navigator's wall clearance estimate.
                depth=(u*cos(phi)+v*sin(phi))/g+H['base_from_camera'][0]
                irdata.append((depth,r[5]))
        result[str(leg)]=g
        tapes[str(leg)]=events
    return result,tapes,irdata,angles
def isolated_pulses(rows):
    # Same quiet interval and movement threshold as the trim controller.
    for i in range(6,len(rows)-12):
        r=rows[i]
        if r[3][0] or not r[3][1] or any(q[3]!=[0.,0.] for q in rows[i-5:i]):continue
        j=i
        while j<len(rows) and rows[j][3]==r[3]:j+=1
        if j+7>=len(rows) or any(q[3]!=[0.,0.] for q in rows[j:j+5]):continue
        sign=1 if r[3][1]>0 else -1
        yield (str(round(abs(r[3][1]),3))+'/'+str(j-i),sign*wrap(rows[j+5][4][2]-r[4][2]))

def build():
    files=sorted(p for p in DATA.glob('*.gz') if '.tape.' not in p.name)
    manifest=json.loads((DATA/'manifest.json').read_bytes())['runs']
    eligible=[p for p in files if manifest[p.stem]['timestamped']]
    split=len(eligible)*3//4
    pulses=defaultdict(list)
    profiles=[];scans=[];spin=[];irdata=[];a0=[];tagstats=defaultdict(list)
    alltags=Counter();ticks=[];odt=[];irt=[];startup=[];ir_pairs=[[] for i in range(6)]
    for p in files:
        rows=load(p)
        alltags.update(q[7][0] for q in rows if q[7])
        sc=scan(rows)
        if sc:
            if sc[0]:spin.append(sc[0])
            scans.append(sc[1])
        if p not in eligible:continue
        k=eligible.index(p)
        if k<split:
            for key,delta in isolated_pulses(rows):pulses[key].append(delta)
        stamps=unique(rows,9)
        ir=unique(rows,10)
        ods=[(b[9]-a[9])*1e-9 for a,b in zip(stamps,stamps[1:])]
        irs=[b[10]-a[10] for a,b in zip(ir,ir[1:])]
        intervals=[b[0]-a[0] for a,b in zip(rows,rows[1:])]
        odt.extend(ods);irt.extend(irs);ticks.extend(intervals)
        for j in range(6):
            if k<split:ir_pairs[j].extend((q[5][j],q[6][j]) for q in ir)
        # Direct first-motion latency at X (includes transport and sampling).
        start=next(q[0] for q in rows if q[3][0]>0)
        move=next(q[0] for q in rows if q[0]>start and hypot(*q[4][:2])>0)
        startup.append(move-start)
        kers,pairs=fit_response(rows)
        first=[q for q in rows if q[0]<start and q[7] and q[7][0]=='3']
        bearings=[atan2(r[7][2],r[7][1]) for r in first]
        ranges=[hypot(*r[7][1:3]) for r in first]
        if not bearings:raise ValueError(p)
        g,tapes,near,angles=gradients(rows,tagstats)
        if k<split:irdata.extend(near)
        quiet=[q[5] for q in ir if q[0]<start]
        prof=dict(run=p.stem,part='train' if k<split else 'test',kernels=kers,range_per_wheel=g,axis_bias=angles,
                  velocity_step=[median(abs(r[4][j]) for r in stamps if 0<abs(r[4][j])<limit) for j,limit in ((3,.02),(4,.18))],
                  initial_bearing=median(bearings),initial_range=median(ranges),startup_s=move-start,
                  tape_lengths={j:len(t) for j,t in tapes.items()},fit_absolute_error=errors(kers,pairs))
        if k>=split:
            pooled=[[median(z) for z in zip(*(r['kernels'][j] for r in profiles[:split]))] for j in (0,1)]
            prof['training_model_on_unseen_commands']=errors(pooled,pairs)
        profiles.append(prof)
        with gzip.open(DATA/(p.stem+'.tape.gz'),'wt',encoding='utf8') as f:
            json.dump(dict(vision=tapes,quiet=quiet,
                 odom_ticks=[i for i,r in enumerate(rows) if not i or r[9]!=rows[i-1][9]],
                 ir_ticks=[i for i,r in enumerate(rows) if not i or r[10]!=rows[i-1][10]],
                 length=len(rows)),f,separators=(',',':'))
    # Derive threshold from observed true/false pairs with both classes.
    thresholds=[]
    for group in ir_pairs:
        if not any(flag for _,flag in group): thresholds.append(None);continue
        counts=Counter(group);values=sorted(set(x for x,f in counts))
        thresholds.append(min(values,key=lambda t:sum(c for (x,f),c in counts.items() if (x>=t)!=f)))
    quiet=[q for p in profiles[:split] for q in json.load(gzip.open(DATA/(p['run']+'.tape.gz')))['quiet']]
    baseline=[median(x) for x in zip(*quiet)]
    curves={}
    for deg in range(-90,91,5):
        z=[q for scanbins in scans for q in scanbins[deg]]
        if z:curves[deg]=[max(0,median(x)-b)for x,b in zip(zip(*z),baseline)]
    # Front response vs camera-derived centre-to-wall distance. Estimate
    # the exponent in signal proportional to distance ** (-exponent).
    bins=defaultdict(list)
    for d,raw in irdata:
        if H['radius']<d<=.55:bins[round(d/.025)].append(raw)
    curve={i*.025:[median(col)for col in zip(*b)] for i,b in sorted(bins.items())}
    powers=[]
    for j in (1,2,4):
        pairs=[log((v[j]-baseline[j])/(w[j]-baseline[j]))/log(y/x)
               for x,v in curve.items() for y,w in curve.items() if y>x and v[j]>baseline[j] and w[j]>baseline[j]]
        powers.append(median(pairs))
    model=dict(panel_baseline_m=R['legs'][0]['length'],pulses=dict(pulses),profiles=profiles,split=split,spin_ratios=spin,scan_count=len(scans),ir_angular=curves,
       ir_vs_depth=curve,ir_power=median(powers),ir_exponents=powers,baseline=baseline,thresholds=thresholds,
       total_samples=sum(r['samples'] for r in manifest.values()),tag_count=dict(alltags),control_s=stats(ticks),
       odom_s=stats(odt),ir_s=stats(irt),start_to_motion_s=stats(startup),
       observed={key:dict(age_s=stats(v[0] for v in a),range_m=stats(v[1] for v in a),
                  bearing_rad=stats(v[2] for v in a)) for key,a in tagstats.items()})
    (REPORT/'identified414.json').write_text(json.dumps(model,indent=2),encoding='utf8')
    from panels import calibrate
    (ROOT/'config'/'observations.json').write_text(json.dumps(calibrate(model,FIELD,R),indent=2),encoding='utf8')
    print('identified',len(profiles),'runs,',len(scans),'rotations',model['tag_count'])
if __name__=='__main__':build()
