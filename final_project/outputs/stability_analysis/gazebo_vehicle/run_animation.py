from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import subprocess,os
p=Path(__file__).resolve().parent
out=p/'animation';out.mkdir(exist_ok=True)
def run(c):
 w=p/('D_bump.sdf' if c=='D' else 'abcd/'+c+'_bump.sdf')
 with (out/(c+'.log')).open('w') as f:
  subprocess.run([str(p/'build/animation_runner'),str(w),str(out/(c+'.csv')),'straight','.25','.0002','28'],stdout=f,stderr=f,env=dict(os.environ,IGN_PARTITION='anim_'+c),check=True)
 print('DONE '+c,flush=True)
with ThreadPoolExecutor(max_workers=4) as pool:list(pool.map(run,'ABCD'))
