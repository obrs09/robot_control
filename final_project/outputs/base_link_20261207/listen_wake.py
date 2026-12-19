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
def guard(sig,frm):raise InterruptedError()
for sig in [signal.SIGHUP,signal.SIGTERM,signal.SIGINT]:signal.signal(sig,guard)

import sys
def silent():
 if check():raise RuntimeError('already online')
 s=state();b=s['base']
 entered=int(sh('systemctl','--user','show',svc,'--value','-p','ActiveEnterTimestampMonotonic'))/1e6
 if not(2676<entered<2679 and 90<now()-2615.886<240 and b['last_rx_ms'] is None and b['last_valid_ms'] is None and b['stream_retries']>=10 and b['status'].startswith('等待 Roomba') and s['control']=='free'):raise RuntimeError('guard')
if not check():
 while now()-2615.886<91:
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
subprocess.run(['systemd-run','--user','--quiet','--collect','--unit='+name,'--on-active=5m','--timer-property=AccuracySec=1s','/usr/bin/systemctl','--user','start',svc],check=True)
assert ctl('is-active','--quiet',name+'.timer')==0
stop=False
try:
 if not check():raise RuntimeError('state changed')
 stop=True
 if ctl('stop',svc) or ctl('is-active','--quiet',svc)==0:raise RuntimeError('stop failed')
 log('console_stopped')
 with serial.Serial(devices[0],115200,timeout=.05,write_timeout=.15,exclusive=True) as u:

  t0=now();data=bytearray();progress=t0+30;last=None
  marks=[b'Soft reset!',b'iRobotBoot',b'Roomba 600-STM32',b'watchdog',b'panic',b'assert',b'fault',b'sleep',b'battery',b'timeout',b'exception',b'overflow',b'wifi',b'reboot',b'bootloader',b'charging',b'brownout']
  log('listen',tx_bytes=0,seconds=180)
  while now()-t0<180:
   d=u.read(max(1,min(4096,u.in_waiting)))
   if d:
    old=len(data);data.extend(d)
    for key in marks:
     if data.lower().find(key.lower(),max(0,old-len(key)+1))>=0:log('marker',name=key.decode(),elapsed=round(now()-t0,3))
    if last is None or now()-last>.45:log('burst',elapsed=round(now()-t0,3),rx=len(data))
    last=now()
   if now()>=progress:
    log('progress',elapsed=round(now()-t0,2),rx=len(data));progress+=30
  log('listen_end',tx_bytes=0,rx=len(data),resets=data.count(b'Soft reset!'),boots=data.count(b'iRobotBoot'))
finally:
 if stop:
  ctl('start',svc)
 if ctl('is-active','--quiet',svc)==0:
  ctl('stop',name+'.timer')
  log('console_active')

