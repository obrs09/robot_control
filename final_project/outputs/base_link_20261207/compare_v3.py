import time,json,subprocess,os,glob,pathlib,urllib.request
def sh(*args):
 return subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True).stdout.strip()
def state():
 with urllib.request.build_opener(urllib.request.ProxyHandler({})).open('http://192.168.0.5:8780/api/state',timeout=2) as r:
  return json.load(r)

import serial,signal,struct,statistics,math,collections,ast
now=time.monotonic
def log(event,**kw):
 print(json.dumps(dict(clock=time.strftime('%T'),mono=round(now(),3),event=event,**kw),separators=(',',':')),flush=True)
svc='lighting-console.service'
def ctl(*args):
 return subprocess.run(['systemctl','--user',*args],capture_output=True,timeout=22).returncode
def check():
 s=state();b=s['base']
 if s['control']!='free' or s['stop_pending'] or s['vision']['mode']!='off' or any(s[h]['enabled']!=[False,False] for h in ('camera_head','lamp_head')) or s['lift']['direction']!=0 or b.get('direction') or b.get('zero_pending'):raise RuntimeError('busy')
 if not b.get('online'):return False
 if b['requested_wheels']!=[0,0] or b['charger'] or b['mode'] not in (1,2) or b['percent']<25:raise RuntimeError('not stationary off dock')
 return True
wd=sh('systemctl','--user','show',svc,'--value','-p','WorkingDirectory')
src=pathlib.Path(wd,'roomba.py').read_text()
fields=next(ast.literal_eval(n.value) for n in ast.parse(src).body if isinstance(n,ast.Assign) and getattr(n.targets[0],'id',None)=='FIELDS')
assert len(fields)==42
small=[7,8,9,10,11,12,13,14,22,34,35,41,42,43,44,45]
devices=glob.glob('/dev/serial/by-id/*FTDI*')
assert len(devices)==1
def run_group(u,tag,keys,period,duration):
 fmt=struct.Struct('>'+''.join(fields[k] for k in keys))
 size=3+len(keys)+fmt.size if not period else fmt.size
 def tx(x):
  assert x[0] in (128,148,149,150)
  if u.write(bytes(x))!=len(x):raise RuntimeError("short write")
 def init():
  tx([128]);time.sleep(.1)
  if not period:tx([148,len(keys),*keys]);tx([150,1])
 start=now()
 log('start',test=tag,N=len(keys),frame=size,period=period,seconds=duration)
 init()
 discard=bytearray();buf=bytearray();tail=b'';gaps=[];latencies=[];modes=collections.Counter()
 valid=bad=boots=resets=writes=0
 last=first=None;nextq=0;lastq=None;nextstat=start+30;segment=start;lastinit=now();gap=False;restart=None
 firstenc=lastenc=None;volts=[];hist=[];gapcount=0
 while True:
  t=now()
  if t-start>=duration and (not gap or t-start>duration+59):break
  if restart is not None and t>=restart:
   log('rearm',test=tag)
   tx([150,0]);init();lastinit=now();restart=None;buf.clear();lastq=None;nextq=0
  if period and restart is None and t>=nextq and (not gap or t-lastinit<4):
   if buf:bad+=1;buf.clear()
   lastq=now();tx([149,len(keys),*keys]);writes+=1;nextq=lastq+period
  block=u.read(max(1,min(4096,u.in_waiting)));t=now()
  if block:
   joined=tail+block
   for key in (b'Soft reset!',b'iRobotBoot',b'Roomba 600-STM32'):
    if joined.find(key,max(0,len(tail)-len(key)+1))>=0:
     log('marker',test=tag,name=key.decode(),elapsed=round(t-start,3),since_frame=round(t-last,3) if last else None)
     if key==b'Soft reset!':resets+=1;restart=t+17
     if key==b'iRobotBoot':
      boots+=1
      if restart is None:restart=t+15.6
   tail=joined[-32:]
   if restart is None:buf.extend(block)
  while len(buf)>=size:
   if not period:
    if buf[:2]!=bytes([19,size-3]) or sum(buf[:size])%256:
     discard.append(buf[0]);del buf[0];bad+=1;continue
    data=bytes(buf[:size]);del buf[:size]
    p={};i=2
    for k in keys:
     if data[i]!=k:break
     p[k]=struct.unpack_from('>'+fields[k],data,i+1)[0];i+=1+struct.calcsize(fields[k])
    if len(p)!=len(keys):bad+=1;continue
   else:
    if lastq is None or len(buf)!=size:bad+=1;buf.clear();continue
    p=dict(zip(keys,fmt.unpack(buf)));buf.clear()
   if not (5000<=p[22]<=22000 and p[35] in (1,2,3) and p[34]<=3 and all(p[k] in (0,1) for k in [8,9,10,11,12,13])):
    bad+=1;continue
   if p[41] or p[42] or p[34] or p[35]==3:raise RuntimeError('stationary guard')
   if period:latencies.append(t-lastq);lastq=None
   enc=[p[43],p[44]]
   if not first or gap:
    log('valid',test=tag,delay=round(t-(last or start),3),mode=p[35],mv=p[22],enc=enc)
    if first is None:first=t;firstenc=enc
    segment=t;gap=False
   if last is not None:gaps.append(t-last)
   last=t;lastenc=enc;valid+=1;volts.append(p[22]);modes[p[35]]+=1
  if last and t-last>.45 and not gap:
   gap=True;gapcount+=1
   log('loss',test=tag,last=round(last,3),run=round(last-segment,3),enc=lastenc,valid=valid)
  if (not last or gap) and restart is None and t-lastinit>4 and t-(last or start)>4:
   if t-(last or start)>58:
    log('silence_abort',test=tag,valid=valid,losses=gapcount,boots=boots,resets=resets,requests=writes);break
   log('retry',test=tag)
   tx([150,0]);init();lastinit=now();buf.clear();lastq=None;nextq=0
  if t>=nextstat:
   log('progress',test=tag,elapsed=round(t-start,1),valid=valid,resets=resets,boots=boots,gaps=gapcount,invalid=bad)
   nextstat+=30
 def ms(vals):
  a=sorted(vals)
  return [round(1000*a[int(q*(len(a)-1))],2) for q in (.5,.95,.99,1)] if a else []
 import re
 keywords=[b'watchdog',b'panic',b'error',b'assert',b'fault',b'sleep',b'battery',b'debug',b'timeout',b'reset',b'charging',b'exception',b'overflow',b'underflow',b'button',b'baud',b'fail',b'cmd',b'wifi',b'warning',b'reboot',b'idle',b'STM32',b'boot',b'dock']
 log('discard_stats',test=tag,n=len(discard),ascii=sum(32<=ch<=126 for ch in discard),markers={k.decode():discard.lower().count(k.lower()) for k in keywords if k.lower() in discard.lower()},lengths=collections.Counter(map(len,re.findall(rb'[ -~]{4,}',discard))).most_common(5))
 log('result',test=tag,seconds=round(now()-start,3),valid=valid,requests=writes,invalid=bad,resets=resets,boots=boots,losses=gapcount,mode=dict(modes),enc=[firstenc,lastenc],mv=[min(volts),max(volts)] if volts else [],gap_ms=ms(gaps),latency_ms=ms(latencies),long_gaps=[round(d,3) for d in gaps if d>.45])
 if gap:raise RuntimeError('no telemetry '+tag)
 if not period:tx([150,0])
 time.sleep(.2);u.reset_input_buffer()
def guard(sig,frm):raise InterruptedError()
for sig in [signal.SIGHUP,signal.SIGTERM,signal.SIGINT]:signal.signal(sig,guard)

import sys
def silent():
 if check():raise RuntimeError('already online')
 s=state();b=s['base']
 entered=int(sh('systemctl','--user','show',svc,'--value','-p','ActiveEnterTimestampMonotonic'))/1e6
 if not(2164<entered<2166 and 90<now()-2103.328<240 and b['last_rx_ms'] is None and b['last_valid_ms'] is None and b['stream_retries']>=10 and b['status'].startswith('等待 Roomba') and s['control']=='free'):raise RuntimeError('guard')
if not check():
 while now()-2103.328<91:
  if check():raise RuntimeError('already online')
  time.sleep(1)
 silent()
 sys.path.insert(0,wd)
 from clean_button import configured_address,CONFIG,press_bot
 sent=False
 def commit(send):
  global sent
  silent()
  if sent:raise RuntimeError('duplicate')
  sent=True;log('press_once');send()
 press_bot(configured_address(CONFIG),commit)
 log('press_ack')

for i in range(36):
 if check():break
 time.sleep(1)
else:raise RuntimeError('not online')
b=state()['base'];log('before_test',enc=b.get('encoders'),wheels=b.get('requested_wheels'),charger=b.get('charger'),mode=b.get('mode'))
name='base-check-restore-'+str(os.getpid())
subprocess.run(['systemd-run','--user','--quiet','--collect','--unit='+name,'--on-active=11m','--timer-property=AccuracySec=1s','/usr/bin/systemctl','--user','start',svc],check=True)
assert ctl('is-active','--quiet',name+'.timer')==0
stop=False
try:
 if not check():raise RuntimeError('state changed')
 stop=True
 if ctl('stop',svc) or ctl('is-active','--quiet',svc)==0:raise RuntimeError('stop failed')
 log('console_stopped')
 with serial.Serial(devices[0],115200,timeout=.006,write_timeout=.15,exclusive=True) as u:
  u.reset_input_buffer()
  run_group(u,'poll5',small,.2,240)
  run_group(u,'compact',small,0,240)
finally:
 if stop:
  ctl('start',svc)
 if ctl('is-active','--quiet',svc)==0:
  ctl('stop',name+'.timer')
  log('console_active')

