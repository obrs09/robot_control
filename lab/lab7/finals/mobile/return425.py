from decisions424 import sample,ROOT
import json,math
from field import setup
from panels import load
from navigation import Navigator
from survey import configure
from straight import load_start
import station
p=ROOT/'evidence/field424'
rows=[json.loads(s) for s in (p/'robot.jsonl').read_bytes().splitlines()]
ss=[q for q in rows if q['event']=='sample']
# Historical fixture only. Reproduce the old post-release handoff so
# this test still reaches the later, independent route-verification event.
from unittest.mock import patch
@patch('station.needs_turn_space',lambda n:False)
def recorded():
 f,h,r=setup(p/'config')
 prior=load_start(p/'config')
 configure(h,r,prior)
 n=Navigator(f,h,r,straight=prior,trial=True,panels=load(p/'config'))
 prev=None
 for i,q in enumerate(ss):
  cmd=sample(n,q,prev)
  if q['state']!=n.state or math.dist(cmd,q['cmd'])>1.e-7 or q['state']=='look_brake':break
  n.events.clear()
  prev=cmd
 return n,cmd,q,ss[:i],'20261208-182340-1943d7be'

from statistics import median
from empirical import Plant,model
from unittest.mock import patch
from return422 import branch
from replay import compare

def inspect():
 views=[q for q in ss if q['state']=='look_fix' and q.get('tag')]
 residuals=[q['tag_residual'] for q in views if q.get('tag_residual')]
 return dict(views=len(views),checked=len(residuals),rejected=sum(q['vision']=='landmark residual rejected' for q in views),
             dr=median(r['range_error_m'] for r in residuals),da=median(r['bearing_error_rad'] for r in residuals))

def stress(seed,j):
 # A sensitivity check only. The residual may combine pose and camera errors.
 # Test its persistence at the new view, never feed it into calibration.
 dr,da=[inspect()[key] for key in ('dr','da')]
 original=Plant.camera
 def bias(b,k,wanted):
  obs=original(b,k,wanted)
  if not obs or obs[0]!='1':return obs
  key,u,v,age=obs
  g=b.panels[key][0]
  d=math.hypot(u-b.xcam,v-b.ycam)-dr*g
  a=math.atan2(v-b.ycam,u-b.xcam)-da
  return key,b.xcam+d*math.cos(a),b.ycam+d*math.sin(a),age
 with patch.object(Plant,'camera',bias):
  return branch(seed,j)

def main():
 n,cmd,q,h,source=recorded()
 assert len(h)==2919 and q['state']=='look_brake' and n.state=='drive' and cmd[0]>0
 seed=n,cmd,len(h),ss
 out=dict(source=source,replay=compare(p/'robot.jsonl'),old_view=inspect(),return_check=station.retrace(n)[1],
          profiles=[branch(seed,j) for j in range(len(model()['profiles']))],
          stress=[stress(seed,j) for j in range(15,20)],
          blind=branch(seed,19,True),restored=branch(seed,19,True,restore=True))
 print(out['old_view'])
 for key in ('profiles','stress'):
  print(key,sum(r['success'] for r in out[key]),[(r['index'],r['result'],r['reason'],r['first']) for r in out[key] if not r['success']])
 print('blind and restored',out['blind']['first'],out['restored']['success'])
 (ROOT/'reports/return425.json').write_text(json.dumps(out,indent=1))
 assert all(r['success'] for r in out['profiles'])
 assert out['blind']['first'] is None and out['restored']['success']
if __name__=='__main__':main()
