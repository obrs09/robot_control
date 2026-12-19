import time,json,subprocess,os,glob,pathlib,urllib.request
def sh(*args):
 return subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True).stdout.strip()
def state():
 with urllib.request.build_opener(urllib.request.ProxyHandler({})).open('http://192.168.0.5:8780/api/state',timeout=2) as r:
  return json.load(r)
start=time.monotonic()
previous=None;nextlog=0;maxage=0;bad=0;count=0;pid=sh('systemctl','--user','show','lighting-console','--value','-p','MainPID')
while True:
 s=state();b=s['base'];t=time.monotonic()
 if s['control']!='free' or b.get('direction') or s['stop_pending']:print('busy');break
 signature=(b['online'],b['stream_losses'],b['serial_reopens'],b.get('charger'),b.get('requested_wheels'))
 count+=1;bad+=not b['online'];maxage=max(maxage,b.get('last_valid_ms') or 0)
 if previous!=signature or t>=nextlog or t-start>=182:
  d=dict(clock=time.strftime('%T'),mono=round(t,3),elapsed=round(t-start,2),online=b['online'],losses=b['stream_losses'],retries=b['stream_retries'],reopens=b['serial_reopens'],last_age=b.get('last_valid_ms'),max_age=maxage,wheels=b.get('requested_wheels'),enc=b.get('encoders'),charger=b.get('charger'),samples=count,offline_samples=bad)
  print(json.dumps(d),flush=True);previous=signature;nextlog=t+30
 if t-start>=182:break
 time.sleep(.5)
print(json.dumps(dict(same_pid=pid==sh('systemctl','--user','show','lighting-console','--value','-p','MainPID'),service=sh('systemctl','--user','is-active','lighting-console'),page=urllib.request.build_opener(urllib.request.ProxyHandler({})).open('http://192.168.0.5:8780/',timeout=3).status,power=sh('vcgencmd','get_throttled'))),flush=True)
