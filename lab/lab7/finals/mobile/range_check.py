"""Two conditional estimates, not independent ground truth. All distances in m."""
from entry_check import *
from statistics import median
from math import sin,cos,hypot
path=ROOT/'evidence'/'entry410'
data=[s for s in map(json.loads,(path/'robot.jsonl').read_bytes().splitlines()) if s['event']=='sample']
n,_,end,_=initial()
times=[x['control_s'] for x in data]
from bisect import bisect_left
def val(s):
 r=s['tag_residual']; _,f,l,age=s['tag']
 i=bisect_left(times,s['control_s']-age)
 if abs(times[i-1]-s['control_s']+age)<abs(times[i]-s['control_s']+age):i-=1
 a=data[i];x,y,yaw=a['pose']
 ds=0.
 for j in range(i,5123):
  q,p=data[j],data[j+1]
  ds+=math.dist(q['odom'][:2],p['odom'][:2])*p['distance_scale']*sin(q['pose'][2])
 cx,cy=n.h['base_from_camera'][:2]
 k=s['visual_params'][7]
 forward=f*sin(yaw)+l*cos(yaw)
 scaled=(cx+(f-cx)*k)*sin(yaw)+(cy+(l-cy)*k)*cos(yaw)
 return [s['control_s'],r['predicted_m'],r['observed_m'],k,ds,forward-.252-ds,scaled-.252-ds,r['range_error_m'],r['wall_normal_m']]
rows=[val(x) for x in data if x['tag_residual'] and x['leg']==8 and x['vision']=='accepted' and x['tag_residual']['observed_m']<1.7]
out={'sample':5124,'estimated_y':end['pose'][1],'map_vertex_y':3.01,'tag_plane_y':3.262,
     'assumed_clear_half_width':.252,'last_frame':rows[-1],'groups':[]}
for lo,hi in [(.37,.65),(.65,1),(1,1.7)]:
 b=[x for x in rows if lo<=x[2]<hi]
 out['groups'].append(dict(min_range=lo,max_range=hi,n=len(b),medians=[median(v) for v in zip(*b)]))
out['columns']=['time_s','predicted_range','observed_range','learned_tag_gain','travel_y','remaining_from_camera','remaining_after_gain','range_residual','normal_residual']
print(out['groups'][0])
(ROOT/'reports/range411.json').write_text(json.dumps(out,indent=2))

