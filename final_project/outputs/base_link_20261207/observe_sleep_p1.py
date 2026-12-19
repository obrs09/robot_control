import time,json,subprocess,os,glob,pathlib,urllib.request
def sh(*args):
 return subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True).stdout.strip()
def state():
 with urllib.request.build_opener(urllib.request.ProxyHandler({})).open('http://192.168.0.5:8780/api/state',timeout=2) as r:
  return json.load(r)
start=time.monotonic();prev=None;nextlog=0
while time.monotonic()<6530:
 s=state();b=s['base'];t=time.monotonic()
 sig=(b['link_state'],b.get("reset_count"),b.get("stream_losses"),b['wake_allowed'],s['control'])
 if sig!=prev or t>=nextlog:
  print(json.dumps(dict(clock=time.strftime('%T'),mono=round(t,3),control=s["control"],button=s["clean_button"]["phase"],**{k:b.get(k) for k in ('online','link_state','reset_count','reset_marker','last_reset_s','recovered_s','wake_allowed','wake_sent_s','last_valid_ms','last_rx_ms','stream_losses','serial_reopens','discarded_bytes','discarded_zero','discarded_ff','charger','requested_wheels','encoders','volts','percent')})),flush=True)
  nextlog=t+45;prev=sig
 if b['link_state']=='sleep_suspected' and b['wake_allowed']:break
 if s['control']!='free':break
 time.sleep(.75)
print(json.dumps(dict(verified=sh('systemctl','--user','is-active','lighting-console'),page=urllib.request.build_opener(urllib.request.ProxyHandler({})).open('http://192.168.0.5:8780/',timeout=3).status)),flush=True)
