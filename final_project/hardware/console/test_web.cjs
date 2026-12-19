"use strict";
const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const source = fs.readFileSync(path.join(__dirname,"web/app.js"),"utf8");
const tick = () => new Promise(resolve=>setImmediate(resolve));

async function consolePage(hostname="localhost",access="paired"){
 const nodes=new Map(),requests=[],listeners={},beacons=[],timers=new Map();
 let timerId=0;
 const node=id=>{
  if(!nodes.has(id))nodes.set(id,{id,value:"",dataset:{},classList:{add(){},remove(){},toggle(){}},
   style:{},setPointerCapture(){},setAttribute(k,v){this[k]=v;}});
  return nodes.get(id);
 };
 for(const kind of ["person","face"])node("choose"+kind).dataset.target=kind;
 for(const [id,dir] of [["arcCcw","ccw"],["arcCw","cw"]])node(id).dataset.arc=dir;
 node("forward").dataset.drive="forward";
 for(const name of ["camera","lamp"]){
  for(const axis of ["pan","tilt"]){
   const key=name+"Head"+axis,r=node(key);
   r.dataset={head:name,axis};r.tagName="INPUT";r.value="0";
   node(key+"Aim").dataset.aim=key;
   for(const step of [-5,5])node(key+step).dataset={step:String(step),slider:key};
  }
  node(name+"Center").dataset.center=name;
 }
 function matches(n,s){
  if(s.startsWith("#"))return n.id===s.slice(1);
  const m=/^(input)?\[data-([a-z]+)(?:="([^"]+)")?\]$/.exec(s);
  return m&&(!m[1]||n.tagName==="INPUT")&&Object.hasOwn(n.dataset,m[2])&&(m[3]===undefined||n.dataset[m[2]]===m[3]);
 }
 const doc={getElementById:node,querySelector:node,querySelectorAll:s=>[...nodes.values()].filter(n=>s.split(",").some(p=>matches(n,p))),
  addEventListener:(name,fn)=>listeners[name]=fn};
 const ctx=vm.createContext({document:doc,window:{addEventListener:(name,fn)=>listeners[name]=fn},
  location:{hostname,origin:"http://"+hostname+":8780",hash:""},navigator:{sendBeacon:url=>{beacons.push(url);return true;}},
  fetch:(url,opts)=>new Promise((resolve,reject)=>requests.push({url,body:opts.body&&JSON.parse(opts.body),resolve,reject})),
  performance:{now:()=>100},setInterval:(fn,ms)=>{timers.set(++timerId,{fn,ms});return timerId;},
  clearInterval:id=>timers.delete(id),AbortSignal,URLSearchParams,Blob});
 const run=code=>vm.runInContext(code,ctx);
 vm.runInContext(source,ctx);
 const render=run("render");
 // Render the real ownership controls. The sensor and video displays do not participate in these races.
 run("render=()=>renderOwner()");
 const head=()=>({ready:true,enabled:[false,false],position:[null,null],target:[null,null],parked:[null,null],limits:[[-90,90],[-30,30]]});
 const status=control=>({control,stamp:1,base:{online:true},vision:{},lift:{ready:true,can_target:true},camera_head:head(),lamp_head:head()});
 const reply=(name,data)=>{
  const idx=requests.findIndex(r=>r.url==="/api/"+name);
  assert.ok(idx>=0,"expected "+name);
  const req=requests.splice(idx,1)[0];req.resolve({ok:true,status:200,json:async()=>data});return req.body;
 };
 reply("state",{...status("free"),access});await tick();
 return {run,reply,status,node,requests,listeners,beacons,render,timers};
}

test("both Wi-Fi consoles open and share a plain phone link without pairing or claiming",async()=>{
 for(const [host,access] of [["192.168.0.5","home"],["192.168.50.1","hotspot"]]){
  const p=await consolePage(host,access);
  assert.equal(p.node("shell").hidden,false);
  assert.equal(p.node("pairScreen").hidden,true);
  p.node("linkDialog").showModal=()=>{};
  const link=p.node("pairPhone").onclick();
  assert.equal(p.requests.length,0);await link;
  assert.equal(p.node("phoneCode").hidden,true);
  assert.equal(p.node("phoneExpiry").hidden,true);
  assert.equal(p.node("phoneUrl").href,"http://"+host+":8780");
  assert.doesNotMatch(p.node("phoneInstructions").textContent,/配对/);
  p.node("pairInput");
  const denied=p.run("poll()");
  p.requests.shift().resolve({ok:false,status:403,json:async()=>({error:"Wi-Fi"})});await denied;
  assert.equal(p.node("pairInput").hidden,true);
  assert.equal(p.run("needsPairing"),false);
  const retry=p.run("poll()");p.reply("state",{...p.status("free"),access});await retry;
  assert.equal(p.node("shell").hidden,false);
  assert.equal(p.requests.length,0);
 }
});

test("the sensor panel separates targets, writes, OI echoes and encoder estimates",async()=>{
 const p=await consolePage();
 p.run("document.createElement=()=>({children:[],append(...items){this.children.push(...items)}})");
 p.node("summaryMetrics").replaceChildren=()=>{};
 const rows=new Map();
 p.node("sensorGroups").replaceChildren=(...groups)=>{
  for(const section of groups)for(const row of section.children[1].children){
   rows.set(row.children[0].textContent,row.children[1].textContent);
  }
 };
 p.run("Object.assign(state.base,{target_wheels:[75,75],sent_wheels:[45,49],requested_wheels:[43,50],encoder_mm_s:[75.1,74.9],center_travel_mm:510}); renderSensors('test')");
 assert.equal(rows.get("目标轮速 左 / 右"),"75 mm/s / 75 mm/s");
 assert.equal(rows.get("串口下发 左 / 右"),"45 mm/s / 49 mm/s");
 assert.equal(rows.get("车身回报请求 左 / 右"),"43 mm/s / 50 mm/s");
 assert.equal(rows.get("编码器估速 左 / 右"),"75.1 mm/s / 74.9 mm/s");
 assert.equal(rows.get("轮轴中点累计路程估计"),"510 mm");
 p.run("state.base={online:false}; renderSensors('offline')");
 assert.equal(rows.get("编码器估速 左 / 右"),"—");
});

async function arcPage(){
 const p=await consolePage(),claim=p.node("take").onclick();
 p.reply("lease",{lease:"fixture-arc"});await tick();
 const s=p.status("yours");
 Object.assign(s,{arc:{mode:"manual"},lamp_sync:{mode:"off",error:"",note:""}});
 s.camera_head.position=[0,0];s.camera_head.enabled=[true,true];s.lift.height_referenced=true;
 p.reply("state",s);await claim;p.node("arcRadius").value="3";p.node("speed").value="75";
 return {p,s};
}

async function followPage(){
 const {p,s}=await arcPage();
 s.base_mode="follow";s.arc={mode:"follow"};s.follow={mode:"follow",ready:true,goal_m:3,lock_id:null,run_id:null};
 p.node("followGoal").value="3";p.node("followReference").value="2.5";
 const poll=p.run("poll()");p.reply("state",s);await poll;
 return {p,s};
}

test("subject selection is explicit, cannot change on the move, and shows filtered diagnostics",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 Object.assign(s.vision,{target:"person",selection:"highest",model_live:true,selected_score:.87});
 await show();
 const policy=p.node("personSelection");
 assert.equal(policy.value,"highest");
 policy.value="locked";
 const req=policy.onchange();await tick();
 const payload=p.reply("command",{});
 assert.equal(payload.action,"person_selection");assert.equal(payload.selection,"locked");
 Object.assign(s.vision,{selection:"locked",track_state:"ambiguous",selected_score:null});
 await tick();p.reply("state",s);await req;
 assert.match(p.node("selectionStatus").textContent,/重新选人/);
 assert.equal(p.node("reselectPerson").hidden,false);
 Object.assign(s.vision,{track_state:"tracking",selected_score:.68});
 Object.assign(s.follow,{lock_id:8,run_id:10,raw_m:3.21,estimated_m:3.18,range_rate_m_s:.12,range_quality:"normal"});
 await show();
 assert.equal(policy.disabled,true);
 assert.equal(p.node("reselectPerson").disabled,true);
 assert.match(p.node("followMeasure").textContent,/3.18/);
 assert.match(p.node("followStatus").textContent,/3.21.*\+0.12/);
 assert.match(p.node("selectionStatus").textContent,/68%/);
});

test("recovery shows a stopped preview and needs a new explicit start",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 Object.assign(s.follow,{recovering:true,reference_m:2.5,ready:false,reason:"等待人体进入画面"});
 await show();
 assert.match(p.node("followStatus").textContent,/找回后需手动开始/);
 assert.equal(p.node("followStart").disabled,true);
 assert.equal(p.node("followLock").textContent,"取消找回");
 assert.equal(p.node("followGoal").disabled,true);
 Object.assign(s.follow,{recovering:false,ready:true,lock_id:-123,reason:"",estimated_m:2.54,motion:"保持间距"});
 await show();
 assert.equal(p.node("followStart").disabled,false);
 assert.equal(p.node("followReference").value,"2.5");
 assert.equal(p.requests.length,0);
});

test("request calibration with a single box during reconnect, preview never enables motion",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 Object.assign(s.base,{online:false,last_valid_ms:6400});
 Object.assign(s.follow,{ready:false,samples:1,reason:"等待相机姿态"});
 await show();assert.equal(p.node("followLock").disabled,false);
 assert.match(p.node("followStatus").textContent,/人体框.*等待相机姿态/);
 assert.equal(p.node("followStart").disabled,true);
 const request=p.node("followLock").onclick();await tick();
 assert.equal(p.reply("command",{}).action,"follow_lock");await tick();
 Object.assign(s.follow,{calibrating:true,calibration_seconds:11});p.reply("state",s);await request;
 assert.match(p.node("followLock").textContent,/取消/);
 Object.assign(s.follow,{calibrating:false,preview_only:true,estimated_m:2.5,bearing_deg:0});
 await show();assert.match(p.node("followMeasure").textContent,/2.50 m/);
 assert.equal(p.node("followStart").disabled,true);assert.equal(p.node("followLamp").disabled,true);
 assert.equal(p.requests.length,0);
});

test("detector cutoff under 30 can be submitted separately and explains missing boxes",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 const field=p.node("personPercent"),floor=p.node("detectorPercent"),button=p.node("applyPersonPercent");
 Object.assign(s.vision,{target:"person",model_live:true,detector_percent:30,person_percent:30,best_person_score:.2});
 await show();assert.equal(floor.value,"30");
 assert.match(p.node("personConfidenceStatus").textContent,/20%.*未达检测/);
 for(const value of ["","0","31","101","1.5"]){
  floor.value=value;floor.oninput();assert.equal(button.disabled,true);
 }
 floor.value="15";floor.oninput();assert.equal(button.disabled,false);
 field.value="25";field.oninput();await show();
 assert.equal(floor.value,"15");assert.equal(field.value,"25");
 const saving=p.node("personConfidenceForm").onsubmit({preventDefault(){}});
 const req=p.reply("command",{});assert.deepEqual([req.detector_percent,req.percent],[15,25]);
 await tick();Object.assign(s.vision,{detector_percent:15,person_percent:25});p.reply("state",s);await saving;
 assert.match(p.node("personConfidenceStatus").textContent,/15%.*25%.*20%.*未达跟随/);
 s.follow.run_id=42;await show();assert.equal(floor.disabled,true);
});
test("background score cannot masquerade as a passing person score",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 Object.assign(s.vision,{target:"person",model_live:true,detector_percent:30,person_percent:45,
  best_person_score:.91,background_rejected:1,candidate_score:null});
 await show();
 const status=p.node("personConfidenceStatus");
 assert.match(status.textContent,/排除 1 个疑似背景框.*无人体候选/);
 assert.doesNotMatch(status.textContent,/已达跟随门槛/);
 s.vision.candidate_score=.38;
 await show();assert.match(status.textContent,/剩余最高分 38%.*未达跟随门槛/);
});

test("confidence edit survives polling, requires apply and shows below-threshold score",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 const field=p.node("personPercent"),button=p.node("applyPersonPercent");
 Object.assign(s.vision,{target:"person",model_live:true,detector_percent:30,person_percent:45,best_person_score:.38});
 await show();assert.equal(field.value,"45");
 assert.match(p.node("personConfidenceStatus").textContent,/45%.*38%.*未达/);
 for(const value of ["","29","101","30.5"]){
  field.value=value;field.oninput();assert.equal(button.disabled,true);
 }
 field.value="35";field.oninput();await show();
 assert.equal(field.value,"35");assert.equal(button.disabled,false);assert.equal(p.requests.length,0);
 const saving=p.node("personConfidenceForm").onsubmit({preventDefault(){}});
 const req=p.reply("command",{});assert.deepEqual([req.action,req.percent],["person_confidence",35]);
 await tick();s.vision.person_percent=35;p.reply("state",s);await saving;
 assert.match(p.node("personConfidenceStatus").textContent,/35%.*38%.*已达/);
 s.follow.run_id=42;await show();assert.equal(field.disabled,true);
 s.follow.run_id=null;s.vision.target="face";await show();
 assert.equal(p.node("personConfidencePanel").hidden,true);
 s.control="busy";s.vision.target="person";await show();assert.equal(field.disabled,true);
});

test("box follow shows a first estimate without a three-frame or landmark gate",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 Object.assign(s.follow,{range_method:"box_scale",ready:false,samples:0,reason:"等待人体进入画面"});
 await show();
 assert.doesNotMatch(p.node("followStatus").textContent,/\/3|肩|踝/);
 assert.equal(p.node("followLock").disabled,false);
 Object.assign(s.follow,{calibrating:true,calibration_seconds:11,samples:1,estimated_m:2.5,bearing_deg:null,reason:"正在确认目标稳定"});
 await show();assert.match(p.node("followMeasure").textContent,/人体框.*2.50/);
 assert.equal(p.node("followStart").disabled,true);
 Object.assign(s.follow,{ready:true,calibrating:false,lock_id:17,reference_m:2.5,estimated_m:2.4,bearing_deg:3,reason:"",motion:"保持间距"});
 await show();assert.equal(p.node("followStart").disabled,false);
 assert.equal(p.requests.length,0);
});

test("phone shows one geometry warning and the active ranging method",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 Object.assign(s.follow,{ready:false,reason:"人体框跳变",last_stop:"人体框跳变，请重新标定"});
 await show();assert.equal(p.node("followStatus").textContent.match(/人体框跳变/g).length,1);
 Object.assign(s.follow,{ready:true,reason:"",last_stop:"",lock_id:12,range_method:"box_scale",
   reference_m:2.5,estimated_m:2.5,bearing_deg:0,motion:"保持间距"});
 await show();assert.match(p.node("followMeasure").textContent,/人体框/);
 assert.equal(p.node("followStart").disabled,false);
});

test("follow explains the missing sample, a cached reading and base silence separately",async()=>{
 const {p,s}=await followPage();
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 Object.assign(s.follow,{ready:false,samples:2,age_ms:740});
 await show();assert.match(p.node("followStatus").textContent,/已检测到人体框.*740 ms/);
 Object.assign(s.follow,{ready:true,lock_id:9,waiting_frame:true,age_ms:960});
 await show();assert.equal(p.node("followStart").disabled,true);
 assert.match(p.node("followStatus").textContent,/等待新画面/);
 s.base={online:false,last_valid_ms:4400,last_rx_ms:4400};
 await show();assert.match(p.node("followStatus").textContent,/4.4 秒没有回包/);
 assert.equal(p.node("followStart").disabled,true);assert.equal(p.requests.length,0);
});

test("experiment controls work in viewing mode without taking control or sending motion commands",async()=>{
 const p=await consolePage(),s=p.status("free");
 s.recording={active:false};
 const poll=p.run("poll()");p.reply("state",s);await poll;
 p.node("recordName").value=" ARC_2M_CCW_01 ";p.node("speed").value="65";
 assert.equal(p.node("recordStart").disabled,false);
 const start=p.node("recordStart").onclick();
 assert.equal(p.node("recordStart").disabled,true);
 await p.node("recordStart").onclick();
 assert.equal(p.requests.length,1);
 s.recording={active:true,name:"ARC_2M_CCW_01",id:"current",samples:1,elapsed_s:0,marks:0};
 assert.deepEqual(p.reply("recordings/start",s.recording),{name:"ARC_2M_CCW_01",speed:65});
 await tick();p.reply("state",s);await start;
 assert.equal(p.node("recordBadge").textContent,"记录中");
 assert.equal(p.node("recordStart").hidden,true);
 assert.equal(p.node("recordMark").disabled,false);
 const mark=p.node("recordMark").onclick();
 s.recording={...s.recording,marks:1,elapsed_s:61,samples:611};
 assert.deepEqual(p.reply("recordings/mark",s.recording),{id:"current"});
 await tick();p.reply("state",s);await mark;
 assert.match(p.node("recordCount").textContent,/1:01.*611.*1 个标记/);
 const stop=p.node("recordStop").onclick();
 assert.deepEqual(p.reply("recordings/stop",{...s.recording,saving:true}),{id:"current"});
 await tick();assert.equal(p.node("recordStop").disabled,true);
 s.recording={...s.recording,active:false,saving:false};p.reply("state",s);await stop;
 assert.equal(p.node("recordBadge").textContent,"已保存");
 assert.equal(p.run("lease"),null);
 assert.equal(p.requests.length,0);
});

test("a failed recording request leaves driving lease intact and never retries automatically",async()=>{
 const {p,s}=await arcPage();
 s.recording={active:true,id:"from-pc",name:"ABC",elapsed_s:1,samples:10};
 const poll=p.run("poll()");p.reply("state",s);await poll;
 const stop=p.node("recordStop").onclick();
 const req=p.requests.shift();
 assert.equal(req.url,"/api/recordings/stop");
 req.reject(new Error("lost response"));await tick();
 p.reply("state",s);await stop;
 assert.match(p.node("recordWarning").textContent,/未收到确认/);
 assert.equal(p.run("active()"),true);
 assert.equal(p.requests.length,0);
});

test("follow calibration is a stationary preview and only an explicit start renews one run",async()=>{
 const {p,s}=await followPage();
 assert.equal(p.requests.length,0);assert.equal(p.node("baseMode").value,"follow");
 assert.equal(p.node("forward").disabled,true);assert.equal(p.node("followStart").disabled,true);
 const lock=p.node("followLock").onclick();await tick();
 const setup=p.reply("command",{});assert.deepEqual([setup.action,setup.reference_m,setup.distance_m],["follow_lock",2.5,3]);
 await tick();Object.assign(s.follow,{lock_id:setup.seq,reference_m:2.5,estimated_m:2.5,bearing_deg:-8,motion:"人靠近，原地等待"});
 p.reply("state",s);await lock;await tick();
 assert.equal(p.requests.length,0);assert.match(p.node("followMeasure").textContent,/2.50 m.*右 8.0/);
 assert.match(p.node("followStatus").textContent,/静止预览/);assert.equal(p.node("followStart").disabled,false);
 const start=p.node("followStart").onclick(),req=p.reply("command",{});
 assert.equal(req.action,"follow_start");assert.equal(req.lock_id,setup.seq);await tick();
 const ping=p.reply("command",{});assert.deepEqual([ping.action,ping.lock_id,ping.run_id],["follow_keepalive",setup.seq,req.seq]);await start;
 s.follow.run_id=req.seq;s.follow.speed=75;
 let poll=p.run("poll()");p.reply("state",s);await poll;
 const timer=[...p.timers.values()].find(t=>t.ms===150);
 const pulse=timer.fn();assert.equal(p.reply("command",{}).run_id,req.seq);await pulse;
 const paused=p.node("followPause").onclick();assert.equal(p.reply("command",{}).action,"drive_stop");await tick();
 s.follow.run_id=null;p.reply("state",s);await paused;
 await timer.fn();assert.equal(p.requests.length,0);
 assert.equal(p.node("followStart").disabled,false);
});

test("a lost follow-start reply after page hide never arms the next session",async()=>{
 const {p,s}=await followPage();
 Object.assign(s.follow,{lock_id:7,reference_m:2.5,estimated_m:2.5,bearing_deg:0,motion:"保持间距"});
 let poll=p.run("poll()");p.reply("state",s);await poll;
 const start=p.node("followStart").onclick();
 p.listeners.pagehide();p.reply("command",{});await start;
 assert.ok(p.beacons.includes("/api/release"));assert.equal(p.run("followRun"),null);
 poll=p.run("poll()");p.reply("state",{...s,control:"free",follow:null,base_mode:"manual"});await poll;
 assert.equal(p.requests.length,0);assert.equal(p.node("followReference").value,"");
});

test("polling someone else's active follow shows status without adopting their keepalive",async()=>{
 const {p,s}=await followPage();
 Object.assign(s.follow,{lock_id:9,run_id:14,reference_m:3,estimated_m:3.5,bearing_deg:2,motion:"向前跟随",speed:55});
 const poll=p.run("poll()");p.reply("state",{...s,control:"busy"});await poll;
 assert.equal(p.requests.length,0);assert.equal(p.run("followRun"),null);
 assert.equal(p.node("followStart").disabled,true);assert.equal(p.node("followPause").disabled,true);
});

test("arc selection and radius lock are stationary, a held pointer renews one press and cancel stops it",async()=>{
 const {p,s}=await arcPage(),mode=p.node("baseMode"),lock=p.node("arcLock"),button=p.node("arcCw");
 assert.equal(p.requests.length,0);
 mode.value="arc";const change=mode.onchange();await tick();
 assert.equal(p.node("forward").disabled,true);
 assert.equal(p.reply("command",{}).action,"base_mode");await tick();
 s.arc={mode:"arc",ready:true,lock_id:null};p.reply("state",s);await change;
 assert.equal(button.disabled,true);
 assert.equal(p.node("forward").disabled,false);
 const submit=lock.onclick();await tick();const req=p.reply("command",{});
 assert.equal(req.action,"arc_lock");assert.equal(req.radius_m,3);await tick();
 s.arc={...s.arc,lock_id:req.seq,radius_m:3,estimated_m:3.01,sweep_deg:-12.5};p.reply("state",s);
 await submit;assert.equal(p.node("forward").disabled,true);assert.equal(p.node("arcRadius").disabled,true);
 assert.match(p.node("arcMeasure").textContent,/3.01 m.*-12.5°/);assert.equal(p.requests.length,0);
 Object.assign(s.arc,{aligning:true,align_deg:32.6,camera_limited:true});
 const progress=p.run("poll()");p.reply("state",s);await progress;
 assert.match(p.node("arcStatus").textContent,/33°.*减速等待相机/);
 button.onpointerdown({button:0,pointerId:7,preventDefault(){}});const first=p.reply("command",{});
 assert.deepEqual([first.action,first.direction,first.lock_id,first.press,first.speed],
  ["arc_drive","cw",req.seq,first.seq,75]);
 await tick();const timer=[...p.timers.values()].find(t=>t.ms===150);
 const renewal=timer.fn();const next=p.reply("command",{});await renewal;
 assert.equal(next.press,first.press);assert.ok(next.seq>first.seq);
 button.onpointercancel();assert.equal(p.reply("command",{}).action,"drive_stop");
 await tick();await timer.fn();assert.equal(p.requests.length,0);
 assert.equal(p.run("hold"),null);
});

test("detour preview is stationary, ignores stale replies and binds one direction and endpoint",async()=>{
 const {p,s}=await arcPage(),lock=p.node("arcLock"),toggle=p.node("useDetour");
 const show=async()=>{const poll=p.run("poll()");p.reply("state",s);await poll;};
 s.arc={mode:"arc",ready:true,lock_id:null};await show();
 assert.equal(Boolean(toggle.checked),false);
 toggle.checked=true;toggle.onchange();
 for(const [id,value] of Object.entries({Direction:"ccw",Length:"520",Near:"240",Depth:"20",Width:"10",Inner:"0",Outer:"95"})){
  p.node("detour"+id).value=value;
 }
 const preview=p.node("detourPreview"),confirm=p.node("detourChecked");
 const info={side:"外侧",direction:"ccw",length_cm:520,start_cm:43,rejoin_cm:457,offset_cm:40,speed_limit:50};
 assert.equal(lock.disabled,true);
 const stale=preview.onclick();
 p.node("detourInner").oninput();p.reply("arc-preview",info);await stale;
 assert.equal(p.node("detourConfirm").hidden,true);
 const check=preview.onclick();const sent=p.reply("arc-preview",info);await check;
 assert.equal(sent.detour.near_cm,240);
 assert.equal(lock.disabled,true);assert.equal(p.requests.length,0);
 assert.match(p.node("detourResult").textContent,/右方.*外侧.*并回.*520/);
 confirm.checked=true;confirm.onchange();assert.equal(lock.disabled,false);
 const save=lock.onclick();await tick();const req=p.reply("command",{});await tick();
 assert.equal(req.action,"arc_lock");assert.equal(req.detour.checked,true);
 const detour={...info,phase:"沿原弧",progress_cm:0};
 Object.assign(s.arc,{lock_id:req.seq,radius_m:3,estimated_m:3,sweep_deg:0,detour});
 p.reply("state",s);await save;
 assert.equal(p.node("arcCw").disabled,true);assert.equal(p.node("arcCcw").disabled,false);
 assert.equal(p.requests.length,0);
 Object.assign(detour,{phase:"终点停车已确认",progress_cm:519,finished:true,blocked:true});
 await show();assert.equal(p.node("arcCcw").disabled,true);
 assert.match(p.node("detourProgress").textContent,/519.*520/);
 assert.match(p.node("arcStatus").textContent,/停车已确认/);
});

test("compact mode needs its own preview and room confirmation",async()=>{
 const {p,s}=await arcPage(),toggle=p.node("useDetour"),mode=p.node("detourCompact");
 s.arc={mode:"arc",ready:true,lock_id:null};
 const poll=p.run("poll()");p.reply("state",s);await poll;
 toggle.checked=true;toggle.onchange();mode.checked=true;mode.onchange();
 const route={side:"内侧",compact:true,direction:"ccw",length_cm:180,start_cm:0,rejoin_cm:159,offset_cm:-41,speed_limit:40};
 let work=p.node("detourPreview").onclick();
 const req=p.reply("arc-preview",route);await work;
 assert.equal(req.detour.compact,true);assert.equal(p.node("compactHelp").hidden,false);
 assert.match(p.node("detourResult").textContent,/向人靠近 41/);
 const check=p.node("detourChecked");check.checked=true;check.onchange();
 assert.equal(p.node("arcLock").disabled,false);
 mode.checked=false;mode.onchange();
 assert.equal(p.node("arcLock").disabled,true);assert.equal(check.checked,false);
 assert.equal(p.requests.length,0);
});

test("arc obstacles block a fresh press, and a keyboard release stops even before the first HTTP reply",async()=>{
 const {p,s}=await arcPage(),button=p.node("arcCcw");
 s.arc={mode:"arc",lock_id:8,radius_m:2,estimated_m:2,sweep_deg:0,ready:true};
 s.base.arc_guard="圆弧遇到近障";let poll=p.run("poll()");p.reply("state",s);await poll;
 const key={key:" ",repeat:false,preventDefault(){}};
 assert.equal(button.disabled,true);assert.match(p.node("arcStatus").textContent,/近障/);
 button.onkeydown(key);assert.equal(p.requests.length,0);
 s.base.arc_guard="";poll=p.run("poll()");p.reply("state",s);await poll;
 button.onkeydown(key);button.onkeydown({...key,repeat:true});button.onkeyup(key);
 assert.deepEqual(p.requests.map(r=>r.body.action),["arc_drive","drive_stop"]);
 assert.equal(p.reply("command",{}).direction,"ccw");p.reply("command",{});await tick();
 button.onlostpointercapture();assert.equal(p.requests.length,0);
});

test("an active arc touch survives a short detection miss but ends on position timeout",async()=>{
 const {p,s}=await arcPage(),button=p.node("arcCw");
 s.arc={mode:"arc",lock_id:8,radius_m:2.2,estimated_m:2.2,sweep_deg:0,ready:true};
 let poll=p.run("poll()");p.reply("state",s);await poll;
 button.onpointerdown({button:0,pointerId:4,preventDefault(){}});
 const first=p.reply("command",{});await tick();
 const renew=[...p.timers.values()].find(t=>t.ms===150).fn;
 Object.assign(s.arc,{using_last:true,position_left_ms:207,direction:"cw"});
 poll=p.run("poll()");p.reply("state",s);await poll;
 assert.match(p.node("arcStatus").textContent,/上次定位.*207/);
 assert.equal(p.requests.length,0);
 const next=renew();assert.equal(p.reply("command",{}).press,first.seq);await next;
 Object.assign(s.arc,{using_last:false,ready:false,reason:"0.5 秒没有新的有效定位"});
 poll=p.run("poll()");p.reply("state",s);await poll;
 assert.equal(p.reply("command",{}).action,"drive_stop");await tick();
 await renew();assert.equal(p.requests.length,0);
});

test("an arc fault ends an active touch even if the disabled button never receives pointerup",async()=>{
 const {p,s}=await arcPage(),button=p.node("arcCw");
 s.arc={mode:"arc",lock_id:8,radius_m:3,estimated_m:3,sweep_deg:0,ready:true};
 let poll=p.run("poll()");p.reply("state",s);await poll;
 button.onpointerdown({button:0,pointerId:4,preventDefault(){}});
 assert.equal(p.reply("command",{}).action,"arc_drive");await tick();
 const renewal=[...p.timers.values()].find(t=>t.ms===150).fn;
 s.base.arc_guard="近障";poll=p.run("poll()");p.reply("state",s);await poll;
 assert.equal(p.reply("command",{}).action,"drive_stop");await tick();
 s.base.arc_guard="";poll=p.run("poll()");p.reply("state",s);await poll;
 assert.equal(button.disabled,false);await renewal();assert.equal(p.requests.length,0);
});

test("a pre-claim free response cannot erase the granted lease",async()=>{
 const p=await consolePage(),oldPoll=p.run("poll()");
 const claim=p.node("take").onclick();
 p.reply("lease",{lease:"fixture-a"});await claim;
 p.reply("state",p.status("free"));await oldPoll;
 assert.equal(p.run("lease"),"fixture-a");
 assert.equal(p.node("take").textContent,"释放控制");
 const request=p.run("command('drive_stop')");p.reply("command",{});assert.equal(await request,true);
});

test("page hide during claim relinquishes the late grant",async()=>{
 const p=await consolePage(),claim=p.node("take").onclick();
 p.listeners.pagehide();p.reply("lease",{lease:"fixture-b"});await tick();
 assert.equal(p.reply("release",{}).lease,"fixture-b");await claim;
 assert.equal(p.run("lease"),null);
 const poll=p.run("poll()");p.reply("state",p.status("free"));await poll;
 assert.equal(p.node("take").disabled,false);
});

test("release and global stop discard older ownership polls",async()=>{
 for(const action of ["take","panic"]){
  const p=await consolePage(),claim=p.node("take").onclick();
  p.reply("lease",{lease:"fixture-c"});await tick();p.reply("state",p.status("yours"));await claim;
  const stale=p.run("poll()"),stop=p.node(action).onclick();
  p.reply(action==="take"?"release":"stop",{});await stop;
  p.reply("state",p.status("yours"));await stale;
  const next=p.run("poll()");p.reply("state",p.status("free"));await next;
  assert.equal(p.run("lease"),null);assert.equal(p.node("take").disabled,false);
 }
});

test("a cold console selects targets without prompting or moving on claim",async()=>{
 const p=await consolePage(),claim=p.node("take").onclick();
 p.reply("lease",{lease:"fixture-head"});await tick();
 const state=p.status("yours");state.camera_head.parked=[-20,null];state.lift.can_target=false;
 p.reply("state",state);await claim;
 p.run('drawHead("camera",state.camera_head);drawHead("lamp",state.lamp_head);');
 assert.equal(p.requests.length,0);
 assert.equal(p.node("cameraHeadpanValue").textContent,"上次停放 -20°");
 assert.equal(p.node("lampHeadtiltValue").textContent,"起始目标 0°");
 assert.equal(p.node("cameraHeadpanAim").disabled,false);
 assert.equal(p.node("liftGo").disabled,true);
 let move=p.node("cameraHeadpan5").onclick(),body=p.reply("command",{});
 assert.deepEqual([body.action,body.head,body.axis,body.degrees],["head","camera","pan",-15]);
 await move;
 move=p.node("lampHeadtiltAim").onclick();body=p.reply("command",{});
 assert.deepEqual([body.head,body.axis,body.degrees],["lamp","tilt",0]);await move;
 const slider=p.node("lampHeadpan");slider.value="35";slider.oninput();
 assert.equal(p.requests.length,0);
 move=slider.onchange();body=p.reply("command",{});
 assert.deepEqual([body.head,body.axis,body.degrees],["lamp","pan",35]);await move;
 assert.equal(p.requests.length,0);
});

test("offline heads and a mechanically locked tilt disable only the affected controls",async()=>{
 const p=await consolePage(),claim=p.node("take").onclick();
 p.reply("lease",{lease:"fixture-lock"});await tick();
 const state=p.status("yours");state.camera_head.available_axes=[true,false];state.lamp_head.ready=false;
 p.reply("state",state);await claim;
 assert.equal(p.node("cameraHeadpan").disabled,false);
 assert.equal(p.node("cameraHeadtilt5").disabled,true);
 assert.equal(p.node("cameraHeadtiltAim").disabled,true);
 assert.equal(p.node("cameraCenter").disabled,true);
 assert.equal(p.node("lampHeadpan").disabled,true);
 assert.equal(p.requests.length,0);
});

test("the dashboard distinguishes missing USB, an open port without telemetry, stale data and recovery",async()=>{
 const p=await consolePage();
 p.node("feed").hasAttribute=()=>false;
 const show=async base=>{
  const poll=p.run("poll()"),data=p.status("free");
  data.base=base;p.reply("state",data);await poll;p.render();
  return [p.node("baseBadge").textContent,p.node("quickAge").textContent,p.node("baseGuard").textContent];
 };
 let [badge,detail,hint]=await show({online:false,status:"串口未连接或已占用"});
 assert.equal(badge,"串口不可用");assert.match(detail,/未连接或已占用/);assert.doesNotMatch(hint,/CLEAN|Error 14/);
 [badge,detail,hint]=await show({online:false,confirming:true,last_valid_ms:20});
 assert.equal(badge,"底盘确认中");assert.match(detail,/连续回包/);
 const waiting={online:false,status:"等待 Roomba，应答前请短按 CLEAN 唤醒",age_ms:null};
 [badge,detail,hint]=await show(waiting);
 assert.equal(badge,"等待车身数据");assert.match(detail,/串口已打开/);
 assert.match(hint,/自动重试/);assert.doesNotMatch(detail+hint,/尘盒|Error 14|CLEAN/);
 [,,hint]=await show({...waiting,guard:"底盘停车尚未确认"});
 assert.equal(hint,"底盘停车尚未确认");
 [badge,detail,hint]=await show({online:false,status:"已连接",age_ms:640});
 assert.equal(badge,"遥测中断");assert.match(detail,/640 ms/);assert.doesNotMatch(hint,/尘盒/);
 [badge,detail,hint]=await show({online:true,status:"已连接",age_ms:18,forward_guard:"前方近障，可后退或转向"});
 assert.equal(badge,"底盘在线");assert.match(detail,/18 ms/);assert.match(hint,/前方近障/);
 assert.equal(p.requests.length,0);
});

test("a held manual direction cannot renew into a new odometry session",async()=>{
 const p=await consolePage(),s=p.status("yours");
 s.base.odom_epoch=7;
 const claim=p.node("take").onclick();p.reply("lease",{lease:"test"});await tick();
 p.reply("state",s);await claim;
 p.node("forward").onpointerdown({button:0,pointerId:1,preventDefault(){}});
 const drive=p.reply("command",{});assert.equal(drive.odom_epoch,7);await tick();
 const poll=p.run("poll()");p.reply("state",{...s,base:{online:true,odom_epoch:8}});await poll;
 assert.equal(p.reply("command",{}).action,"drive_stop");await tick();
 assert.equal(p.run("hold"),null);assert.equal(p.requests.length,0);
});

test("online CLEAN confirmation keeps polls alive, uses a fresh stamp and expires on a link change",async()=>{
 const p=await consolePage(),btn=p.node("pressClean"),confirm=p.node("cleanConfirm");
 const claim=p.node("take").onclick();p.reply("lease",{lease:"test"});await tick();
 const s={...p.status("yours"),clean_button:{can_press:true},base:{online:true,link_state:"online",clean_allowed:true,odom_epoch:4}};
 p.reply("state",s);await claim;
 await btn.onclick();assert.equal(p.requests.length,0);assert.equal(confirm.hidden,false);
 const heart=[...p.timers.values()].find(t=>t.ms===500).fn();p.reply("heartbeat",{});await heart;
 let poll=p.run("poll()");p.reply("state",{...s,stamp:5});await poll;
 const send=confirm.onclick();await confirm.onclick();
 assert.equal(p.requests.length,1);
 const packet=p.reply("command",{});assert.equal(packet.action,"press_clean");assert.equal(packet.stamp,5);
 await tick();p.reply("state",s);await send;
 p.run("performance.now=()=>6100;lastAt=6100;renderOwner()");
 await btn.onclick();assert.equal(confirm.hidden,false);
 poll=p.run("poll()");p.reply("state",{...s,base:{online:false,link_state:"silent",wake_allowed:true}});await poll;
 assert.equal(confirm.hidden,true);await confirm.onclick();assert.equal(p.requests.length,0);
});

test("return from follow stops only, and a near warning disables forward alone",async()=>{
 const p=await consolePage(),back=p.node("back"),btn=p.node("pressClean");
 back.dataset.drive="back";
 const claim=p.node("take").onclick();p.reply("lease",{lease:"test"});await tick();
 const s={...p.status("yours"),clean_button:{can_press:true},base:{online:true,link_state:"online",clean_allowed:true,forward_guard:"前方近障（左中）"}};
 p.reply("state",{...s,base_mode:"follow",arc:{mode:"follow"},follow:{}});await claim;
 assert.equal(btn.disabled,true);assert.match(p.node("cleanStatus").textContent,/手动/);
 const change=p.node("returnManual").onclick();await tick();
 assert.equal(p.reply("command",{}).action,"base_mode");await tick();p.reply("state",s);await change;
 assert.equal(btn.disabled,false);assert.equal(p.node("forward").disabled,true);assert.equal(back.disabled,false);
 assert.equal(p.requests.length,0);
});

test("wake prompt cannot survive expiry, cancel or loss of control; countdown explains disabled state",async()=>{
 const p=await consolePage(),btn=p.node("pressClean"),confirm=p.node("cleanConfirm");
 const s={...p.status("yours"),clean_button:{can_press:true},base:{online:false,link_state:"waiting",wake_wait_s:35}};
 const claim=p.node("take").onclick();p.reply("lease",{lease:"test"});await tick();
 p.reply("state",s);await claim;
 assert.equal(btn.disabled,true);assert.match(p.node("cleanStatus").textContent,/35 秒/);
 s.base={online:false,link_state:"silent",wake_allowed:true};p.run("renderOwner()");
 btn.onclick();assert.equal(confirm.hidden,false);
 p.run("performance.now=()=>10200;lastAt=10200");await confirm.onclick();
 assert.equal(confirm.hidden,true);assert.equal(p.requests.length,0);
 btn.onclick();p.node("cleanCancel").onclick();await confirm.onclick();assert.equal(p.requests.length,0);
 btn.onclick();p.listeners.pagehide();await confirm.onclick();assert.equal(p.requests.length,0);
 assert.equal(btn.disabled,true);assert.equal(confirm.hidden,true);
});

test("reboot blocks CLEAN, sleep offers a single guarded wake, stop takes priority",async()=>{
 const p=await consolePage("192.168.0.5","home"),btn=p.node("pressClean");
 p.node("feed").hasAttribute=()=>false;
 const s={...p.status("yours"),clean_button:{can_press:true},base:{online:false,link_state:"rebooting",wake_allowed:false}};
 const claim=p.node("take").onclick();p.reply("lease",{lease:"test"});await tick();
 p.reply("state",s);await claim;p.render();
 assert.equal(btn.disabled,true);assert.match(p.node("baseBadge").textContent,/重启/);
 s.base={online:false,link_state:"sleep_suspected",wake_allowed:true};p.render();
 assert.match(p.node("baseBadge").textContent,/休眠/);assert.match(btn.textContent,/唤醒/);
 assert.equal(p.requests.length,0);
 s.base.zero_pending=true;p.render();assert.equal(btn.disabled,true);
 s.base.zero_pending=false;p.render();assert.equal(btn.disabled,false);
 btn.onclick();assert.equal(p.requests.length,0);
 const click=p.node("cleanConfirm").onclick();await p.node("cleanConfirm").onclick();
 assert.equal(p.requests.length,1);assert.equal(p.reply("command",{}).action,"wake_base");
 await tick();p.reply("state",{...s,base:{online:true,link_state:"observing"}});await click;
 assert.equal(btn.disabled,true);assert.match(p.run("baseConnection(state.base).badge"),/观察/);
});

test("CLEAN is manual and usable with an offline base only in the controlling window",async()=>{
 const p=await consolePage(),btn=p.node("pressClean"),drive=p.node("forward");
 drive.dataset.drive="forward";
 const status=(control,online,can_press=true,message="")=>({...p.status(control),base:{online,wake_allowed:!online,clean_allowed:online},
  clean_button:{can_press,message}});
 let poll=p.run("poll()");p.reply("state",status("free",false));await poll;
 assert.equal(btn.disabled,true);await btn.onclick();assert.equal(p.requests.length,0);
 const claim=p.node("take").onclick();p.reply("lease",{lease:"fixture-bot"});await tick();
 p.reply("state",status("yours",false));await claim;
 assert.equal(btn.disabled,false);assert.equal(drive.disabled,true);assert.equal(p.requests.length,0);
 btn.onclick();const first=p.node("cleanConfirm").onclick();await btn.onclick();
 assert.equal(p.requests.length,1);assert.equal(btn.disabled,true);
 const action=p.reply("command",{});assert.equal(action.action,"wake_base");
 assert.equal(action.lease,"fixture-bot");assert.equal(action.seq,1);assert.equal(action.stamp,1);
 await tick();p.reply("state",status("yours",false,false,"正在连接 SwitchBot…"));await first;
 assert.equal(btn.disabled,true);assert.match(p.node("cleanStatus").textContent,/正在连接/);
 poll=p.run("poll()");p.reply("state",status("yours",false,false,"上次按压已收到 SwitchBot 成功回执"));await poll;
 assert.match(p.node("cleanStatus").textContent,/成功回执/);assert.equal(drive.disabled,true);
 assert.equal(p.requests.length,0);
});

test("an online base permits a manual CLEAN press and a lost HTTP response is never replayed",async()=>{
 const p=await consolePage(),btn=p.node("pressClean"),claim=p.node("take").onclick();
 p.reply("lease",{lease:"fixture-online"});await tick();
 const s={...p.status("yours"),base:{online:true,clean_allowed:true},clean_button:{can_press:true,message:""}};
 p.reply("state",s);await claim;
 assert.equal(btn.disabled,false);btn.onclick();const first=p.node("cleanConfirm").onclick();
 const req=p.requests.shift();assert.equal(req.body.action,"press_clean");
 req.reject(new TypeError("simulated connection loss"));await tick();
 assert.match(p.node("notice").textContent,/未收到驾驶台确认/);
 p.reply("state",s);await first;await btn.onclick();
 assert.equal(p.requests.length,0);assert.equal(btn.disabled,true);
 p.listeners.pagehide();assert.equal(btn.disabled,true);
});

test("target selection carries only the chosen subject; viewers cannot select and the stream changes with the subject",async()=>{
 const p=await consolePage(),face=p.node("chooseface"),person=p.node("chooseperson");
 assert.equal(face.disabled,true);
 const claim=p.node("take").onclick();p.reply("lease",{lease:"fixture-face"});await tick();
 const state=p.status("yours");state.vision={mode:"detect",target:"person",model_live:true,live:true};
 p.reply("state",state);await claim;
 assert.equal(face.disabled,false);p.node("feed").hasAttribute=()=>false;
 p.render();assert.equal(person["aria-pressed"],"true");assert.equal(p.run("shownFeed"),"person");
 const select=face.onclick(),body=p.reply("command",{});
 assert.equal(body.action,"vision_target");assert.equal(body.target,"face");assert.equal(body.mode,undefined);
 await select;
 state.vision={...state.vision,mode:"follow",target:"face",faces:1,target_errors:{person:"缺少人体模型"}};
 state.camera_head.tracking="waiting";state.camera_head.track_reason="等待人脸进入画面";
 const poll=p.run("poll()");p.reply("state",state);await poll;p.render();
 assert.equal(face["aria-pressed"],"true");assert.equal(person.disabled,true);
 assert.equal(p.run("shownFeed"),"face");assert.match(p.node("camStats").textContent,/人脸 1 张/);
 assert.match(p.node("camStats").textContent,/等待人脸/);
});

test("lamp readouts distinguish the mechanical centre from beam elevation and use the fitted range",async()=>{
 const p=await consolePage(),s=p.status("free");
 Object.assign(s.lamp_head,{
  center_elevation_deg:30,max_elevation_deg:90,beam_elevation_deg:null,
  limits:[[-135,135],[-90,60]]
 });
 const poll=p.run("poll()");p.reply("state",s);await poll;
 p.run('drawHead("lamp",state.lamp_head)');
 assert.equal(Number(p.node("lampHeadtilt").max),60);
 assert.match(p.node("lampHeadRange").textContent,/回中上仰 30°.*上仰 90°/);
 assert.doesNotMatch(p.node("lampHeadtiltValue").textContent,/光束估计/);
 s.lamp_head.position=[0,0];s.lamp_head.target=[0,0];s.lamp_head.beam_elevation_deg=30;
 const next=p.run("poll()");p.reply("state",s);await next;
 p.run('drawHead("lamp",state.lamp_head)');
 assert.match(p.node("lampHeadtiltValue").textContent,/指令 0°.*光束估计上仰 30°/);
 assert.equal(p.requests.length,0);
});

test("lamp sync is opt-in, meters convert to mm, and closing it leaves camera controls independent",async()=>{
 const p=await consolePage(),mode=p.node("syncMode"),distance=p.node("syncDistance"),toggle=p.node("syncToggle");
 mode.value="point";distance.value="1.25";
 const s=p.status("free");
 s.lamp_sync={mode:"off",angles:null,error:"",note:""};
 s.camera_head.position=[15,-8];s.camera_head.enabled=[true,true];
 s.lift.height_referenced=true;
 let poll=p.run("poll()");p.reply("state",s);await poll;
 assert.equal(toggle.disabled,true);
 const claim=p.node("take").onclick();p.reply("lease",{lease:"fixture-sync"});await tick();
 p.reply("state",{...s,control:"yours"});await claim;
 assert.equal(toggle.disabled,false);assert.equal(p.requests.length,0);
 distance.value="";distance.oninput();assert.equal(toggle.disabled,true);
 distance.value="1.25";distance.oninput();
 const start=toggle.onclick();await toggle.onclick();
 const request=p.reply("command",{});
 assert.deepEqual([request.action,request.mode,request.distance_mm],["lamp_sync","point",1250]);
 await tick();
 const on={...s,control:"yours",lamp_sync:{mode:"point",distance_mm:1250,angles:[12.3,-46.7],beam_elevation_deg:-16.7,error:"",note:""}};
 p.reply("state",on);await start;
 assert.equal(toggle.textContent,"关闭同步");assert.equal(mode.disabled,true);
 assert.equal(p.node("lampHeadpan").disabled,true);assert.equal(p.node("cameraHeadpan").disabled,false);
 assert.match(p.node("syncStatus").textContent,/12.3°/);
 assert.match(p.node("syncStatus").textContent,/俯仰 -46.7°.*光束目标下俯 16.7°/);
 const stop=toggle.onclick();const off=p.reply("command",{});
 assert.equal(off.mode,"off");await tick();
 const unknown={...s,control:"yours",lift:{...s.lift,height_referenced:false}};
 p.reply("state",unknown);await stop;
 assert.equal(toggle.disabled,true);assert.equal(p.node("lampHeadpan").disabled,false);
 mode.value="parallel";mode.onchange();assert.equal(toggle.disabled,false);
 assert.equal(p.node("syncDistanceRow").hidden,true);assert.equal(p.requests.length,0);
 const parallel=toggle.onclick();const next=p.reply("command",{});
 assert.equal(next.mode,"parallel");assert.equal(next.distance_mm,undefined);
 await tick();p.reply("state",{...on,lamp_sync:{mode:"parallel",distance_mm:null,angles:[15,8]}});await parallel;
 p.listeners.pagehide();assert.equal(p.run("lease"),null);assert.equal(toggle.disabled,true);
});
