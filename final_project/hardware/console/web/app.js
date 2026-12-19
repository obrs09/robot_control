"use strict";
const el = id => document.getElementById(id);
const all = selector => [...document.querySelectorAll(selector)];
const txt = (id,value) => { el(id).textContent = value; };
const present = v => v !== null && v !== undefined;
const unit = (v,u="") => present(v) ? String(v)+u : "—";
const icons = {
 drive:"M5 16l-2-4 3-1 2-5h8l2 5 3 1-2 4M5 16h14v3h-2v-2H7v2H5zM7 12h10",
 cam:"M4 6h12v12H4zM16 10l5-3v10l-5-3z",wave:"M2 13h5l3-8 4 14 3-8 2 2h3",
 phone:"M7 2h10v20H7zM10 18h4",stop:"M6 6h12v12H6z",focus:"M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5M9 12a3 3 0 1 0 6 0a3 3 0 1 0-6 0",
 up:"M12 19V5m-6 6 6-6 6 6",down:"M12 5v14m-6-6 6 6 6-6",left:"M19 12H5m6-6-6 6 6 6",right:"M5 12h14m-6-6 6 6-6 6",
 gimbal:"M6 6h12v8H6zM3 9v7a2 2 0 0 0 2 2h14a2 2 0 0 0 2-2V9M12 18v3m-4 0h8",
 lamp:"M4 20h9m-5 0V11l6-5m-3 2 6 5 4-7-6-4zm8 8 2 2m-5 0 1 3",
 lift:"M8 21h8M9 19V9h6v10M11 9V3h2v6M6 3h2m8 0h2"
};
function paintIcons() {
 all("[data-icon]").forEach(i=>{
  const name=i.dataset.icon;
  i.innerHTML='<svg aria-hidden="true" viewBox="0 0 24 24" fill="'+(name==="stop"?"currentColor":"none")+'" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"><path d="'+icons[name]+'"/></svg>';
 });
}
let state=null, lease=null, serial=0, busyPoll=false, lastAt=0, flashUntil=0, wantedFeed="", shownFeed="", retryFeed=0;
let connected=false, page="drive", hold=null, heartPending=false, needsPairing=false, claiming=false, sessionVersion=0;
function help(message,ms=4500){ flashUntil=Date.now()+ms; txt("notice",message); el("notice").hidden=!message; }
async function api(path,data,opts={}){
 const res=await fetch("/api/"+path,{method:data===undefined?"GET":"POST",headers:data===undefined?{}:{"Content-Type":"application/json"},body:data===undefined?undefined:JSON.stringify(data),cache:"no-store",...opts});
 const result=await res.json();
 if(!res.ok){const e=new Error(result.error||"连接失败"); e.status=res.status; throw e;}
 return result;
}
const fieldPage=location.hostname==="192.168.50.1";
const homePage=location.hostname==="192.168.0.5";
const wifiPage=fieldPage||homePage;
const pairHint=document.querySelector("#pairForm p").textContent;
function showLogin(msg=""){
 el("pairScreen").hidden=false;el("shell").hidden=true;txt("pairError",msg);
 const direct=wifiPage&&!needsPairing;
 document.querySelector("#pairForm p").textContent=direct?
  (fieldPage?"连接 LightingRobot 后，驾驶台会自动打开。":"请连接与树莓派相同的家庭 Wi-Fi，驾驶台会自动重试。"):pairHint;
 all("#pairForm label,#pairInput,#pairForm button").forEach(n=>n.hidden=direct);
}
async function pair(code){
 needsPairing=true;sessionVersion++;
 try{await api("pair",{code});needsPairing=false;el("pairScreen").hidden=true;el("pairInput").value="";await poll();}
 catch(e){showLogin(e.message);}
}
el("pairForm").onsubmit=e=>{e.preventDefault();pair(el("pairInput").value.trim());};
function active(){return Boolean(lease&&connected&&performance.now()-lastAt<1500);}
function dropHeld(){
 if(!hold) return null;
 const old=hold;hold=null;clearInterval(old.timer);if(old.btn)old.btn.classList.remove("held");
 return old;
}
function postCommand(action,params,options){
 return api("command",{...params,action,lease,seq:++serial,stamp:state?.stamp},options);
}
async function command(action,params={},quiet=false){
 const stopping=["drive_stop","lift_stop","head_stop"].includes(action)||(action==="lamp_sync"&&params.mode==="off");
 if(!lease||(!stopping&&!active())){if(!quiet)help("请先接管控制，并确认树莓派已连接");return false;}
 try{await postCommand(action,params);return true;}
 catch(e){if(!quiet||(stopping&&e.status===503))help(e.message);return false;}
}
let cleanSending=false, nextCleanTap=0, cleanPrompt=null;
function cleanBlock(own){
 const b=state?.base,c=state?.clean_button;
 if(!own)return "请先接管控制";
 if(state.base_mode==="follow"||state.arc?.mode==="arc"||baseSending)return "请先停车并切回手动，切换不会按键";
 if(cleanSending)return "正在提交按键请求…";
 if(c?.pending)return c.phase==="connecting"?"请保持页面在前台，等待蓝牙连接":c.phase==="cancelled"?"正在断开蓝牙":"";
 if(c?.cooldown_s)return "按键冷却还剩 "+c.cooldown_s+" 秒";
 if(!c?.can_press)return c?.message||"按键暂不可用";
 if(hold||b?.direction||b?.zero_pending||b?.requested_wheels?.some(v=>v!==0))return "请先松手并等车停稳";
 if(b?.wake_wait_s)return "等待确认车身静默，还需 "+b.wake_wait_s+" 秒";
 if(b?.watch_left_s)return "唤醒观察还剩 "+b.watch_left_s+" 秒，请勿重复按键";
 if(b?.wake_allowed!==true&&b?.clean_allowed!==true)return b?baseConnection(b).detail+"，暂不能按键":"等待车身状态";
 if(performance.now()<nextCleanTap)return "请先核对上次按压结果";
 return "";
}
function renderClean(own){
 const b=state?.base,c=state?.clean_button,wake=b?.wake_allowed===true;
 const manual=state?.base_mode!=="follow"&&state?.arc?.mode!=="arc";
 const block=cleanBlock(own),disabled=!!block||!c?.can_press||c?.pending;
 if(cleanPrompt&&(disabled||lease!==cleanPrompt.lease||wake!==cleanPrompt.wake||page!=="drive"||
     cleanPrompt.epoch!==b?.odom_epoch||performance.now()>=cleanPrompt.until))cleanPrompt=null;
 el("returnManual").hidden=manual;el("returnManual").disabled=!own||baseSending||manual;
 txt("pressClean",wake?"唤醒底盘":"按一次 CLEAN");
 el("pressClean").disabled=!!disabled||!!cleanPrompt;
 el("cleanCancel").hidden=el("cleanConfirm").hidden=el("cleanConfirm").disabled=!cleanPrompt;
 txt("cleanHint",(wake?"请确认车身灯已灭。":"")+"SwitchBot 按 CLEAN 可能启动清扫并移动车轮。"+
     (cleanPrompt?"请确认周围安全，10 秒内确认一次。":""));
 const status=[block,c?.message].filter((v,i,a)=>v&&a.indexOf(v)===i).join(" · ");
 if(el("cleanStatus").textContent!==status)txt("cleanStatus",status);
}
el("returnManual").onclick=()=>{
 if(!el("returnManual").disabled)return changeBase("base_mode",{mode:"manual"});
};
el("pressClean").onclick=()=>{
 renderClean(active());
 if(el("pressClean").disabled)return;
 cleanPrompt={lease,wake:state.base.wake_allowed===true,epoch:state.base.odom_epoch,until:performance.now()+10000};
 renderClean(active());
};
el("cleanCancel").onclick=()=>{cleanPrompt=null;renderClean(active());};
el("cleanConfirm").onclick=async()=>{
 renderClean(active());
 if(!cleanPrompt||document.hidden)return;
 const {wake}=cleanPrompt;
 cleanPrompt=null;cleanSending=true;renderOwner();
 try{
  await postCommand(wake?"wake_base":"press_clean",{},{signal:AbortSignal.timeout(3000)});
  nextCleanTap=performance.now()+5000;
 }catch(e){
  if(!e.status)nextCleanTap=performance.now()+5000;
  help(e.status?e.message:"未收到驾驶台确认，请先查看按键状态和车身。");
 }
 finally{cleanSending=false;renderOwner();}
 await poll();
};
function endHold(){
 const old=dropHeld();if(!old)return;
 return command(old.kind==="lift"?"lift_stop":"drive_stop",{},true);
}
function beginHold(btn,kind,dir){
 if(!active()||btn.disabled||hold)return;
 if(kind==="drive")clearDetourPreview();
 cleanPrompt=null;renderClean(active());
 hold={btn,kind,dir,press:serial+1,lockId:state?.arc?.lock_id,epoch:state?.base?.odom_epoch,pending:false,timer:null};
 const current=hold;
 btn.classList.add("held");
 const pulse=async()=>{
  if(current!==hold||current.pending)return;
  current.pending=true;
  const params={direction:dir};
  if(kind==="drive")params.odom_epoch=current.epoch;
  if(kind!=="lift")params.speed=Number(el("speed").value);
  if(kind==="arc_drive")Object.assign(params,{press:current.press,lock_id:current.lockId});
  const okay=await command(kind,params);
  current.pending=false;
  if(!okay&&current===hold)endHold();
 };
 current.timer=setInterval(pulse,150);pulse();
}
function clearControl(){
 sessionVersion++;
 dropHeld();dropFollow();
 const prev=lease;lease=null;renderOwner();
 return prev;
}
function releaseQuiet(){
 const prev=clearControl();if(!prev)return;
 const data=new Blob([JSON.stringify({lease:prev})],{type:"application/json"});
 if(!navigator.sendBeacon||!navigator.sendBeacon("/api/release",data))api("release",{lease:prev},{keepalive:true}).catch(()=>{});
}
el("take").onclick=async()=>{
 if(lease){
  const prev=clearControl();
  try{await api("release",{lease:prev});await poll();}
  catch(e){help(e.status ? e.message : "释放请求未送达，请检查连接");}
  return;
 }
 if(claiming)return;
 const version=++sessionVersion;claiming=true;renderOwner();
 try{
  const granted=(await api("lease",{})).lease;
  if(sessionVersion!==version){await api("release",{lease:granted});return;}
  sessionVersion++;lease=granted;serial=0;await poll();
 }catch(e){if(sessionVersion===version)help(e.message);}
 finally{claiming=false;renderOwner();}
};
el("panic").onclick=async()=>{
 clearControl();
 try{await api("stop",{});help("已确认停止输出，继续操作请重新接管");await poll();}
 catch(e){help(e.status ? e.message : "停止请求未送达，请检查连接");}
};
el("pairPhone").onclick=async()=>{
 try{
  const hotspot=state?.access==="hotspot";
  const direct=hotspot||state?.access==="home";
  el("phoneCode").hidden=el("phoneExpiry").hidden=direct;
  txt("phoneInstructions",direct?
   (hotspot?"手机连入 LightingRobot，":"手机连入与树莓派相同的家庭 Wi-Fi，")+"直接打开下面的地址即可。可以把它加入手机书签。":
   "手机连入与树莓派相同的网络，打开以下地址并输入配对码。");
  if(!direct){const data=await api("pair-code",{});txt("phoneCode",data.code.slice(0,4)+" "+data.code.slice(4));}
  el("phoneUrl").textContent=location.origin;el("phoneUrl").href=location.origin;el("linkDialog").showModal();}
 catch(e){help(e.message);}
};
el("dialogClose").onclick=()=>el("linkDialog").close();
all("[data-page]").forEach(btn=>btn.onclick=()=>{
 if(btn.dataset.page!=="drive"&&followRun)pauseFollow();
 endHold();page=btn.dataset.page;all("[data-page]").forEach(b=>b.classList.toggle("active",b===btn));
 el("drivePage").hidden=page!=="drive";el("sensorPage").hidden=page!=="sensors";txt("pageTitle",page==="drive"?"驾驶台":"传感器");updateFeed();
});
function makeHead(name,title,icon,caption){
 const card=el(name+"HeadCard");
 const head=name+"Head";
 let contents='<div class="card-title"><span><i data-icon="'+icon+'"></i><h2>'+title+'</h2></span><span class="badge" id="'+head+'Badge"></span></div>';
 for(const [id,label] of [["pan","水平"],["tilt","俯仰"]]){
  const key=head+id;
  contents+='<div class="angle"><label for="'+key+'">'+label+'</label><output id="'+key+'Value">—</output><div class="adjust">'+
   '<button aria-label="'+label+'目标减五度" data-step="-5" data-slider="'+key+'">−</button><input type="range" min="-90" max="90" step="1" value="0" id="'+key+'" data-head="'+name+'" data-axis="'+id+'"><button aria-label="'+label+'目标加五度" data-step="5" data-slider="'+key+'">+</button></div><button class="text-btn" id="'+key+'Aim" data-aim="'+key+'" hidden></button></div>';
 }
 card.innerHTML=contents+'<div class="duo"><button data-center="'+name+'">回中</button><button data-relax="'+name+'">释放舵机</button></div><p class="help">'+caption+' <span id="'+head+'Range"></span></p>';
}
makeHead("camera","相机云台","gimbal","角度按指令和标定换算。俯仰负值抬头，正值低头。");
makeHead("lamp","灯光云台","lamp","滑条显示相对机械中位的指令角。水平轴回中朝车头。");
paintIcons();
let syncSending=false;
function elevationText(degrees){
 const angle=Number(degrees.toFixed(1));
 if(angle===0)return "水平 0°";
 return (angle>0?"上仰 ":"下俯 ")+Math.abs(angle)+"°";
}
function renderSync(own){
 const sync=state?.lamp_sync, running=Boolean(sync&&sync.mode!=="off");
 const mode=el("syncMode"),distance=el("syncDistance"),toggle=el("syncToggle");
 if(running){
  mode.value=sync.mode;
  if(sync.mode==="point")distance.value=String(sync.distance_mm/1000);
 }
 const locked=Number.isInteger(state?.arc?.lock_id);
 const followed=Number.isInteger(state?.follow?.lock_id);
 el("arcSyncOption").hidden=!locked;
 el("followSyncOption").hidden=!followed;
 if(!running&&((mode.value==="arc"&&!locked)||(mode.value==="follow"&&!followed)))mode.value="point";
 const point=mode.value==="point", arc=mode.value==="arc", follow=mode.value==="follow", meters=Number(distance.value);
 const camera=state?.camera_head,lift=state?.lift;
 let reason=sync?.error||"";
 if(!reason&&!state?.lamp_head?.ready)reason="等待灯光云台就绪";
 if(!reason&&(!camera?.ready||!camera.position.every(Number.isFinite)||!camera.enabled.every(Boolean)))reason="请先将相机云台回中或调准两轴";
 if(!reason&&(point||arc||follow)&&(!lift?.ready||!lift.height_referenced))reason="请在伸缩杆卡片核对高度，或选择平行同步";
 if(!reason&&arc&&!state?.arc?.ready)reason="等待有效的圆弧人体观测";
 if(!reason&&follow&&(!state?.follow?.ready||state.follow.waiting_frame||!state.base.online))reason="等待有效的人体测距";
 if(!reason&&point&&!(Number.isFinite(meters*1000)&&meters>0))reason="请输入镜头到目标的正距离";
 mode.disabled=running||syncSending;
 distance.disabled=running||syncSending||!point;
 el("syncDistanceRow").hidden=!point;
 toggle.textContent=running?"关闭同步":"开启同步";
 toggle.disabled=syncSending||!sync||(running?!lease:!own||Boolean(reason));
 const angles=sync?.angles;
 const beam=Number.isFinite(sync?.beam_elevation_deg)?"　光束目标"+elevationText(sync.beam_elevation_deg):"";
 const status=running?(angles?"舵机目标　水平 "+angles[0].toFixed(1)+"°　俯仰 "+angles[1].toFixed(1)+"°"+beam:"正在计算灯头目标"):
  reason||sync?.note||(follow?"按人体框上部、滤波间距和推杆估高瞄准。":arc?"按锁定站位和人体在画面中的位置瞄准。":point?"按填写的距离和推杆估高对准画面中心。":"灯光与镜头朝同一方向。");
 if(el("syncStatus").textContent!==status)txt("syncStatus",status);
}
el("syncMode").onchange=el("syncDistance").oninput=()=>renderOwner();
async function setSync(mode){
 if(syncSending)return;
 const params={mode};
 if(mode==="point")params.distance_mm=Number(el("syncDistance").value)*1000;
 if(mode==="arc")params.lock_id=state?.arc?.lock_id;
 if(mode==="follow")params.lock_id=state?.follow?.lock_id;
 syncSending=true;renderOwner();
 try{if(await command("lamp_sync",params))await poll();}
 finally{syncSending=false;renderOwner();}
}
el("syncToggle").onclick=()=>{if(!el("syncToggle").disabled)return setSync(state?.lamp_sync?.mode!=="off"?"off":el("syncMode").value);};
el("arcLamp").onclick=()=>{if(!el("arcLamp").disabled)return setSync(state?.lamp_sync?.mode==="arc"?"off":"arc");};
el("followLamp").onclick=()=>{if(!el("followLamp").disabled)return setSync(state?.lamp_sync?.mode==="follow"?"off":"follow");};

let baseSending=false;
async function changeBase(action,params){
 if(baseSending)return;
 if(["base_mode","follow_unlock"].includes(action))dropFollow();
 baseSending=true;renderOwner();
 try{await endHold();await command(action,params);await poll();}
 finally{baseSending=false;renderOwner();}
}
el("baseMode").onchange=()=>changeBase("base_mode",{mode:el("baseMode").value});
const detourInputs={length_cm:"detourLength",near_cm:"detourNear",depth_cm:"detourDepth",
 half_width_cm:"detourWidth",inner_clear_cm:"detourInner",outer_clear_cm:"detourOuter"};
let previewRevision=0,previewKey="",previewPending=false;
function detourParams(){
 const detour={direction:el("detourDirection").value,compact:Boolean(el("detourCompact").checked)};
 for(const [key,id] of Object.entries(detourInputs)){
  const raw=el(id).value;
  detour[key]=raw===""?null:Number(raw);
 }
 return {radius_m:Number(el("arcRadius").value),detour};
}
function clearDetourPreview(){
 previewRevision++;previewKey="";previewPending=false;
 el("detourChecked").checked=false;el("detourConfirm").hidden=true;
 txt("detourResult","");
}
function detourChanged(){clearDetourPreview();renderOwner();}
for(const id of ["arcRadius",...Object.values(detourInputs)])el(id).oninput=detourChanged;
el("useDetour").onchange=el("detourCompact").onchange=el("detourDirection").onchange=detourChanged;
el("detourChecked").onchange=()=>renderOwner();
function describeDetour(d){
 const right=(d.direction==="ccw")===(d.offset_cm>0);
 return (d.direction==="ccw"?"逆时针":"顺时针")+(d.compact?"，向人靠近 ":"，向车头"+(right?"右":"左")+"方的"+d.side+"绕行 ")+
  Math.abs(d.offset_cm)+" cm。原弧 "+d.start_cm+" cm 处离开，"+d.rejoin_cm+" cm 处并回，终点 "+
  d.length_cm+" cm。轮速上限 "+d.speed_limit+" mm/s。";
}
el("detourPreview").onclick=async()=>{
 if(el("detourPreview").disabled)return;
 clearDetourPreview();
 const revision=previewRevision, params=detourParams();
 previewPending=true;renderOwner();
 try{
  const result=await api("arc-preview",params);
  if(revision!==previewRevision)return;
  if(!Number.isFinite(result.rejoin_cm)||Boolean(result.compact)!==params.detour.compact)throw new Error("驾驶台未返回有效路线");
  previewKey=JSON.stringify(params);
  txt("detourResult",describeDetour(result));
 }catch(e){if(revision===previewRevision)txt("detourResult",e.message);}
 finally{if(revision===previewRevision){previewPending=false;renderOwner();}}
};
el("arcLock").onclick=()=>{
 if(el("arcLock").disabled)return;
 if(Number.isInteger(state?.arc?.lock_id))return changeBase("arc_unlock",{});
 if(!el("useDetour").checked)return changeBase("arc_lock",{radius_m:Number(el("arcRadius").value)});
 const params=detourParams();
 if(previewKey!==JSON.stringify(params)||!el("detourChecked").checked)return;
 params.detour.checked=true;
 return changeBase("arc_lock",params);
};
el("arcStop").onclick=()=>{if(hold?.kind!=="lift")dropHeld();return command("drive_stop");};
function renderArc(own){
 const arc=state?.arc,on=arc?.mode==="arc",locked=on&&Number.isInteger(arc.lock_id);
 const following=state?.base_mode==="follow";
 el("baseMode").value=following?"follow":on?"arc":"manual";el("baseMode").disabled=!own||!arc||baseSending;
 el("arcPanel").hidden=!on;el("manualPad").hidden=el("manualHelp").hidden=Boolean(locked||following);
 el("arcMotion").hidden=!locked;el("arcHelp").hidden=Boolean(locked);
 const help=arc?.adjusting?"保持原站位，用方向键移车到新半径，停稳并重新量距。":"保持一人站定，开启人体云台跟随，停稳后填写轮轴中点到人的实测距离。";
 if(on&&el("arcHelp").textContent!==help)txt("arcHelp",help);
 const radius=el("arcRadius");
 if(locked)radius.value=String(arc.radius_m);
 radius.disabled=!own||locked||baseSending;
 const toggle=el("useDetour"),route=locked&&arc.detour;
 if(!on||!own||locked){
  if(previewKey||previewPending||el("detourChecked").checked)clearDetourPreview();
  if(!on||locked)toggle.checked=el("detourCompact").checked=false;
 }
 if(on&&!locked&&(state.base?.direction||state.base?.zero_pending)&&(previewKey||previewPending))clearDetourPreview();
 el("detourSetup").hidden=Boolean(locked);
 toggle.disabled=!own||baseSending;
 el("detourFields").hidden=!toggle.checked;
 el("compactHelp").hidden=!el("detourCompact").checked;
 for(const id of ["detourCompact","detourDirection","detourChecked",...Object.values(detourInputs)])el(id).disabled=!own||baseSending;
 el("detourPreview").disabled=!own||baseSending||previewPending||Boolean(hold);
 const checkedRoute=toggle.checked&&previewKey===JSON.stringify(detourParams());
 el("detourConfirm").hidden=!checkedRoute;
 el("arcLock").textContent=locked?"停车并解锁":toggle.checked?"锁定绕行路线":"锁定圆心与半径";
 const validRadius=Number(radius.value)>=1.5&&Number(radius.value)<=3.5;
 el("arcLock").disabled=!own||baseSending||!on||(!locked&&(!validRadius||!arc.ready||!state.base.online||
  (toggle.checked&&(!checkedRoute||!el("detourChecked").checked||Boolean(hold)))));
 const obstacle=state?.base?.arc_guard;
 const blocked=dir=>Boolean(route&&(route.blocked||dir!==route.direction));
 if(hold?.kind==="arc_drive"&&(!own||!locked||hold.lockId!==arc.lock_id||!arc.ready||!state.base.online||obstacle||blocked(hold.dir)))endHold();
 all("[data-arc]").forEach(b=>b.disabled=!own||!locked||!arc.ready||!state.base.online||Boolean(obstacle)||baseSending||blocked(b.dataset.arc));
 el("detourProgress").hidden=!route;
 if(route)txt("detourProgress",route.phase+" · 原弧进度 "+route.progress_cm+" / "+route.length_cm+" cm。"+
  (route.failure||describeDetour(route)));
 if(locked||following||baseSending)all("[data-drive]").forEach(b=>b.disabled=true);
 el("arcStop").disabled=!lease;
 const lampOn=state?.lamp_sync?.mode==="arc";
 el("arcLamp").textContent=lampOn?"关闭灯光跟踪":"灯光对准人";
 el("arcLamp").disabled=syncSending||(lampOn?!lease:!own||!locked||!arc.ready||!state.lamp_head.ready||
  !state.lift.height_referenced||Boolean(state.lamp_sync?.error));
 const measure=locked?"估算半径 "+arc.estimated_m.toFixed(2)+" m　累计 "+arc.sweep_deg.toFixed(1)+"°":"";
 if(el("arcMeasure").textContent!==measure)txt("arcMeasure",measure);
 const aligning=(route?.compact?route.phase:"正在原地对准切线")+(Number.isFinite(arc?.align_deg)?"，还需转约 "+Math.ceil(arc.align_deg)+"°":"")+(arc?.camera_limited?"，已减速等待相机":"");
 const status=on?(obstacle||route?.failure||(route?.finished?"已按里程回到原弧终点，停车已确认。":arc.reason)||(arc.using_last?"短暂丢检 · 沿用上次定位，剩余 "+arc.position_left_ms+" 毫秒":
  arc.last_stop?"上次按压已停止 · "+arc.last_stop:arc.aligning?aligning:arc.direction?(route?route.phase:"正沿圆弧行驶"):
  locked?"俯视方向，按住行驶，松手停车。正角为逆时针。":arc.ready?"站位已就绪，可以锁定。":"等待同一人的三次新曝光。")):"";
 if(el("arcStatus").textContent!==status)txt("arcStatus",status);
}
let followRun=null, displayedFollowLock=null;
function dropFollow(){
 if(!followRun)return;
 clearInterval(followRun.timer);followRun=null;
}
async function pauseFollow(){
 dropFollow();renderOwner();
 const result=await command("drive_stop");await poll();return result;
}
el("followPause").onclick=pauseFollow;
el("followReference").oninput=el("followGoal").oninput=()=>renderOwner();
el("followGoal").onchange=()=>{
 const f=state?.follow;
 if(Number.isInteger(f?.lock_id)&&!f.run_id&&!el("followGoal").disabled)
  return changeBase("follow_goal",{lock_id:f.lock_id,distance_m:Number(el("followGoal").value)});
};
el("followLock").onclick=()=>{
 if(el("followLock").disabled)return;
 const f=state?.follow;
 if(Number.isInteger(f?.lock_id)||f?.calibrating||f?.preview_only||f?.recovering)return changeBase("follow_unlock",{});
 return changeBase("follow_lock",{reference_m:Number(el("followReference").value),distance_m:Number(el("followGoal").value)});
};
el("followStart").onclick=async()=>{
 if(el("followStart").disabled||followRun||!active())return;
 const run={lease,lock:state.follow.lock_id,id:serial+1,pending:false,seen:false,timer:null};
 followRun=run;renderOwner();
 const ok=await command("follow_start",{lock_id:run.lock,speed:Number(el("speed").value)});
 if(followRun!==run)return;
 if(!ok){await pauseFollow();return;}
 const renew=async()=>{
  if(followRun!==run||run.pending)return;
  if(!active()||lease!==run.lease||document.hidden||page!=="drive"){await pauseFollow();return;}
  run.pending=true;
  const ok=await command("follow_keepalive",{lock_id:run.lock,run_id:run.id});
  run.pending=false;if(!ok&&followRun===run)await pauseFollow();
 };
 run.timer=setInterval(renew,150);await renew();
};
function renderFollow(own){
 const f=state?.follow,locked=Number.isInteger(f?.lock_id),running=Number.isInteger(f?.run_id);
 el("followPanel").hidden=!f;
 const speedTitle=f?"跟随最高轮速":"移动速度";
 if(el("speedTitle").textContent!==speedTitle)txt("speedTitle",speedTitle);
 if(followRun){
  if(f?.run_id===followRun.id)followRun.seen=true;
  if(!own||f?.lock_id!==followRun.lock||(followRun.seen&&f?.run_id!==followRun.id))dropFollow();
 }
 const reference=el("followReference"),goal=el("followGoal");
 const collecting=Boolean(f?.calibrating),preview=Boolean(f?.preview_only),recovering=Boolean(f?.recovering),configured=locked||preview||recovering;
 if(displayedFollowLock!==null&&(!own||!f))reference.value="";
 displayedFollowLock=locked?f.lock_id:null;
 if(configured&&present(f.reference_m)){reference.value=String(f.reference_m);if(document.activeElement!==goal&&!baseSending)goal.value=String(f.goal_m);}
 const busy=running||Boolean(followRun),validGoal=Number(goal.value)>=1.5&&Number(goal.value)<=4;
 reference.disabled=!own||!f||configured||collecting||baseSending;goal.disabled=!own||!f||busy||collecting||preview||recovering||baseSending;
 const offline=!state?.base?.online||state?.base?.zero_pending;
 const validReference=Number(reference.value)>=1&&Number(reference.value)<=5;
 const stopping=Boolean(state?.base?.zero_pending||state?.base?.direction||state?.base?.requested_wheels?.some(v=>v!==0));
 el("followLock").disabled=!own||!f||busy||baseSending||(!configured&&!collecting&&(stopping||!validReference||!validGoal));
 el("followLock").textContent=recovering?"取消找回":collecting?"取消标定":preview?"结束预览":locked?"解除标定":"标定并预览距离";el("followHelp").hidden=configured;
 const guard=state?.base?.follow_guard||state?.base?.guard;
 el("followStart").disabled=!own||!locked||!f.ready||f.waiting_frame===true||busy||offline||stopping||Boolean(guard)||!validGoal||Number(goal.value)!==f.goal_m||baseSending;
 el("followPause").disabled=!lease||!f;
 const lit=state?.lamp_sync?.mode==="follow";
 el("followLamp").textContent=lit?"关闭灯光跟踪":"灯光对准人";
 el("followLamp").disabled=syncSending||(lit?!lease:!own||!locked||offline||!f.ready||f.waiting_frame===true||!state.lamp_head.ready||!state.lift.height_referenced||Boolean(state.lamp_sync?.error));
 if(f){
  el("speed").disabled=busy;
  if(busy&&running){el("speed").value=String(f.speed);txt("speedLabel",f.speed+" mm/s");}
 }
 const angle=Number.isFinite(f?.bearing_deg)?"　方位 "+(f.bearing_deg>=0?"左 ":"右 ")+Math.abs(f.bearing_deg).toFixed(1)+"°":"";
 const measure=(configured||collecting)&&Number.isFinite(f.estimated_m)?"人体框 · "+(collecting?"标定基准 ":"估算间距 ")+f.estimated_m.toFixed(2)+" m"+angle:"";
 if(el("followMeasure").textContent!==measure)txt("followMeasure",measure);
 const lines=[];
 if(f){
  if(!own)lines.push("请先接管");
  if(recovering)lines.push("已暂停，正在确认原目标。找回后需手动开始");
  if(!configured){
   if(!validReference||!validGoal)lines.push(!validReference?"请输入当前实测距离 1–5 m":"目标间距须为 1.5–4 m");
   if(collecting)lines.push("正在标定，请站稳（剩 "+f.calibration_seconds+" 秒）");
   else if(f.samples)lines.push("已检测到人体框"+(validReference&&validGoal&&!stopping&&own?"，可点标定":""));
  }
  const sameReason=Boolean(f.reason&&f.last_stop?.startsWith(f.reason));
  if(f.reason)lines.push((locked?"测距暂停，":"")+(sameReason?f.last_stop:f.reason));
  else if(configured)lines.push(f.waiting_frame?"标定已保留，等待新画面再开始":preview?"仅相机预览":(running?"跟随中 · ":"静止预览 · ")+f.motion);
  if(!state.base.online)lines.push(baseConnection(state.base).detail+"，只能静止预览，恢复后须重新标定");
  else if(stopping&&!running)lines.push("正在确认车轮已停止");
  else if(guard)lines.push("无法开始跟随 · "+guard);
  if(present(f.age_ms))lines.push("画面 "+f.age_ms+" ms 前");
  if(locked&&!f.waiting_frame&&Number.isFinite(f.raw_m)){
   lines.push("原始间距 "+f.raw_m.toFixed(2)+" m");
   if(f.range_quality==="reduced")lines.push("框形不稳，暂不行驶");
   else if(Number.isFinite(f.range_rate_m_s))lines.push("间距变化 "+(f.range_rate_m_s>0?"+":"")+f.range_rate_m_s.toFixed(2)+" m/s");
  }
  if(f.last_stop&&!running&&!sameReason)lines.push("上次停止 · "+f.last_stop);
 }
 const status=lines.join("　");
 if(el("followStatus").textContent!==status)txt("followStatus",status);
}
const editing=new Set(), pendingHead=new Map();
function headTarget(h,i){
 return h.target[i] ?? h.parked?.[i] ?? Math.min(h.limits[i][1],Math.max(h.limits[i][0],0));
}
async function sendHead(r,degrees){
 const request={},version=sessionVersion;
 pendingHead.set(r.id,request);
 r.value=degrees;txt(r.id+"Value","目标 "+degrees+"°");
 const head=r.dataset.head,axis=r.dataset.axis;
 const ok=await command("head",{head,axis,degrees});
 if(pendingHead.get(r.id)!==request)return;
 pendingHead.delete(r.id);
 if(version!==sessionVersion||!state)return;
 const h=state[head+"_head"];
 if(ok)h.target[axis==="pan"?0:1]=degrees;
 drawHead(head,h);
}
all("input[data-head]").forEach(r=>{
 r.oninput=()=>{editing.add(r.id);txt(r.id+"Value","目标 "+r.value+"°");};
 r.onchange=()=>{editing.delete(r.id);return sendHead(r,Number(r.value));};
 r.onblur=()=>editing.delete(r.id);
});
all("[data-step]").forEach(b=>b.onclick=()=>{
 const r=el(b.dataset.slider);
 const d=Math.min(Number(r.max),Math.max(Number(r.min),Number(r.value)+Number(b.dataset.step)));
 return sendHead(r,Math.round(d*10)/10);
});
all("[data-aim]").forEach(b=>b.onclick=()=>{const r=el(b.dataset.aim);return sendHead(r,Number(r.value));});
all("[data-center]").forEach(b=>b.onclick=()=>command("center",{head:b.dataset.center}));
all("[data-relax]").forEach(b=>b.onclick=()=>command("head_stop",{head:b.dataset.relax}));
all("[data-mode]").forEach(b=>b.onclick=()=>command("vision",{mode:b.dataset.mode}));
all("[data-target]").forEach(b=>b.onclick=()=>command("vision_target",{target:b.dataset.target}));
el("focus").onclick=()=>command("focus");el("baseStop").onclick=()=>{dropHeld();command("drive_stop");};
el("liftStop").onclick=()=>{dropHeld();command("lift_stop");};
el("liftGo").onclick=()=>{if(el("height").value!=="")command("lift_target",{mm:Number(el("height").value)});};
el("zero").onclick=()=>el("zeroDialog").showModal();
el("zeroCancel").onclick=()=>el("zeroDialog").close();
el("zeroConfirm").onclick=()=>{el("zeroDialog").close();command("lift_zero");};
let saveReference=null;
function askReference(title,limits,save){
 const version=sessionVersion;
 saveReference=value=>{if(version===sessionVersion&&active())save(value);else help("控制权已变化，请重新核对");};
 txt("referenceTitle",title);const input=el("referenceValue");
 input.min=limits[0];input.max=limits[1];input.value="";el("referenceDialog").showModal();
}
el("liftCheck").onclick=()=>askReference("核对当前推杆高度（mm）",[0,state.lift.travel],mm=>command("lift_reference",{mm}));
el("liftUnknown").onclick=()=>command("lift_reference",{mm:null});
el("referenceCancel").onclick=()=>el("referenceDialog").close();
el("referenceForm").onsubmit=e=>{e.preventDefault();const value=el("referenceValue").valueAsNumber;el("referenceDialog").close();saveReference(value);};
el("speed").oninput=()=>txt("speedLabel",el("speed").value+" mm/s");
all("[data-drive],[data-lift],[data-arc]").forEach(b=>{
 b.onpointerdown=e=>{if(e.button!==0)return;e.preventDefault();b.setPointerCapture(e.pointerId);beginHold(b,b.dataset.arc?"arc_drive":b.dataset.drive?"drive":"lift",b.dataset.arc||b.dataset.drive||b.dataset.lift);};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=()=>{if(hold?.btn===b)endHold();};
 b.oncontextmenu=e=>e.preventDefault();
});
all("[data-arc]").forEach(b=>{
 b.onkeydown=e=>{if(e.key===" "||e.key==="Enter"){e.preventDefault();if(!e.repeat)beginHold(b,"arc_drive",b.dataset.arc);}};
 b.onkeyup=e=>{if((e.key===" "||e.key==="Enter")&&hold?.btn===b)endHold();};
});
const keys={w:"forward",a:"left",s:"back",d:"right",arrowup:"forward",arrowleft:"left",arrowdown:"back",arrowright:"right"};
window.addEventListener("keydown",e=>{
 if(page!=="drive"||!active()||document.querySelector("dialog[open]")||e.altKey||e.ctrlKey||e.metaKey||e.target.matches("input,textarea,select"))return;
 const dir=keys[e.key.toLowerCase()];
 if(dir){e.preventDefault();if(!e.repeat)beginHold(document.querySelector('[data-drive="'+dir+'"]'),"drive",dir);}
 if(e.code==="Space"&&!e.repeat&&e.target.tagName!=="BUTTON"&&e.target.tagName!=="SUMMARY"){e.preventDefault();el("panic").click();}
});
window.addEventListener("keyup",e=>{if(keys[e.key.toLowerCase()]===hold?.dir)endHold();});
window.addEventListener("blur",releaseQuiet);
document.addEventListener("visibilitychange",()=>{if(document.hidden)releaseQuiet();updateFeed();});
window.addEventListener("pagehide",releaseQuiet);
function badge(id,text,kind){const node=el(id);node.textContent=text;node.className="badge "+(kind||"");}
let recordSending=false, recordMessage="", historyVersion=0, historyKey="";
function renderRecording(){
 const rec=state?.recording, running=Boolean(rec?.active), saving=running&&Boolean(rec.saving);
 const ready=connected&&rec&&!recordSending&&!saving;
 const seconds=Math.floor(rec?.elapsed_s||0);
 const duration=Math.floor(seconds/60)+":"+String(seconds%60).padStart(2,"0");
 badge("recordBadge",!connected?"已离线":rec?.error?"记录中断":saving?"保存中":running?"记录中":rec?.id?"已保存":"待机",
  !connected||rec?.error?"warn":running?"good":"");
 txt("recordSummary",rec?.id?duration+" · "+rec.samples+" 条 · "+rec.name:"Experiment Recording");
 el("recordStart").hidden=el("recordLabel").hidden=el("recordName").hidden=running;
 el("recordLive").hidden=el("recordMark").hidden=el("recordStop").hidden=!running;
 el("recordStart").disabled=!ready||running;
 el("recordMark").disabled=el("recordStop").disabled=!ready||!running;
 el("recordRefresh").disabled=!connected;
 txt("recordCurrent",rec?.name||"");
 txt("recordCount",duration+" · "+(rec?.samples||0)+" 条数据 · "+(rec?.marks||0)+" 个标记");
 const issues=[recordMessage,rec?.error,rec?.reason&&rec.reason!=="手动结束"?rec.reason:"",
  rec?.missed?"跳过 "+rec.missed+" 个采样周期":"",rec?.dropped?"丢失 "+rec.dropped+" 条事件":""].filter(Boolean);
 el("recordWarning").hidden=!issues.length;
 txt("recordWarning",issues.join(" · "));
 const key=rec?.id+(running?"-active":"-done");
 if(connected&&el("recordPanel").open&&historyKey!==key){historyKey=key;loadRecordings();}
}
async function loadRecordings(){
 const version=++historyVersion;
 try{
  const {files}=await api("recordings",undefined,{signal:AbortSignal.timeout(4000)});
  if(version!==historyVersion)return;
  el("recordFiles").replaceChildren(...files.map(file=>{
   const row=document.createElement("div"),info=document.createElement("div"),meta=document.createElement("small");
   row.className="record-file";info.textContent=file.name;
   meta.textContent=(file.partial?"中断 · 可恢复部分数据 · ":"")+new Date(file.updated).toLocaleString()+" · "+(file.bytes/1024).toFixed(1)+" KB";
   const link=document.createElement("a");link.textContent="导出 CSV";
   link.href="/api/recordings/"+encodeURIComponent(file.id);
   link.download=file.name+"_"+file.id+(file.partial?"-partial.csv":".csv");
   link.setAttribute("aria-label","导出 "+file.name+" 的 CSV");
   info.append(meta);row.append(info,link);return row;
  }));
  txt("recordListNote",files.length?"":"暂无已保存的实验");
 }catch(e){if(version===historyVersion)txt("recordListNote","无法读取列表，请刷新重试");}
}
async function recordAction(action){
 const rec=state?.recording;
 if(!connected||!rec||recordSending||rec.saving||Boolean(rec.active)!==(action!=="start"))return;
 const data=action==="start"?{name:el("recordName").value.trim(),speed:Number(el("speed").value)}:{id:rec.id};
 recordSending=true;recordMessage="";renderRecording();
 try{
  const result=await api("recordings/"+action,data,{signal:AbortSignal.timeout(4000)});
  state.recording=result;
  if(action==="start")el("recordName").value="";
 }catch(e){recordMessage=e.status?e.message:"未收到确认，请核对记录状态后再操作";}
 finally{recordSending=false;renderRecording();await poll();}
}
el("recordPanel").ontoggle=()=>{if(el("recordPanel").open){historyKey="";renderRecording();}};
el("recordRefresh").onclick=loadRecordings;
el("recordStart").onclick=()=>recordAction("start");
el("recordMark").onclick=()=>recordAction("mark");
el("recordStop").onclick=()=>recordAction("stop");
let confidenceDirty=false,confidenceSending=false;
let selectingPerson=false;
async function selectPerson(selection){
 if(!active()||selectingPerson||el("personSelection").disabled)return;
 selectingPerson=true;renderConfidence(active());
 try{
  if(await command("person_selection",{selection}))await poll();
 }finally{selectingPerson=false;renderConfidence(active());}
}
el("personSelection").onchange=()=>selectPerson(el("personSelection").value);
el("reselectPerson").onclick=()=>selectPerson("locked");
function renderConfidence(own){
 const v=state?.vision,field=el("personPercent"),button=el("applyPersonPercent");
 const detector=el("detectorPercent"),floor=v?.detector_percent;
 const person=v?.target==="person",applied=v?.person_percent;
 el("personConfidencePanel").hidden=!person;
 if(!own||!person)confidenceDirty=false;
 const loaded=Number.isInteger(floor)&&Number.isInteger(applied);
 if(!confidenceDirty&&loaded){field.value=String(applied);detector.value=String(floor);}
 const value=Number(field.value),cutoff=Number(detector.value);
 const valid=[value,cutoff].every(n=>Number.isInteger(n)&&n>=1&&n<=100);
 const changed=value!==applied||cutoff!==floor;
 const driving=Number.isInteger(state?.follow?.run_id)||Boolean(followRun);
 const arcLocked=Number.isInteger(state?.arc?.lock_id);
 const policy=el("personSelection"),again=el("reselectPerson"),locked=v?.selection==="locked";
 if(!selectingPerson)policy.value=locked?"locked":"highest";
 policy.disabled=again.disabled=!own||!person||selectingPerson||confidenceSending||driving||arcLocked;
 again.hidden=!locked;
 const selectionText={tracking:"已锁定绿框目标",missing:"目标暂失，等待原目标",lost:"目标丢失，请重新选人",ambiguous:"多人重叠，请分开后重新选人"};
 const scoreText=Number.isFinite(v?.selected_score)?" · "+Math.round(v.selected_score*100)+"%":"";
 txt("selectionStatus",(locked?(selectionText[v.track_state]||"等待锁定最高分人体"):"每帧选择最高分人体")+scoreText+
   (driving?" · 暂停后可切换":arcLocked?" · 解锁圆心后可切换":state?.follow?.reference_m?" · 重新选人需重标":""));
 detector.disabled=field.disabled=!own||!person||!loaded||confidenceSending||driving||arcLocked;
 button.disabled=field.disabled||!valid||cutoff>value||!changed;
 button.textContent=confidenceSending?"保存中":"应用";
 if(!person)return;
 const rejected=v.background_rejected||0;
 const score=rejected?v.candidate_score:v.best_person_score;
 const detail=(rejected?"已排除 "+rejected+" 个疑似背景框，":"")+
  (Number.isFinite(score)?(rejected?"剩余最高分 ":"过滤前最高分 ")+(Math.floor(score*1000)/10)+"%"+
  (score<floor/100?"，未达检测门槛":score<applied/100?"，未达跟随门槛":"，已达跟随门槛"):
  v.model_live?"本帧无人体候选":"等待人体检测");
 const tip=driving?"暂停底盘后可修改":arcLocked?"解锁圆心后可修改":
  !valid?"请输入 1–100 的整数":cutoff>value?"检测最低分不能高于跟随最低分":
  confidenceDirty&&changed&&(state.follow?.calibrating||state.follow?.preview_only||Number.isInteger(state.follow?.lock_id))?"应用后需重新标定":
  "可填 1–100。灰框仅预览，绿框用于跟随。调低更容易误认。";
 txt("personConfidenceStatus","当前检测 "+unit(floor,"%")+" · 跟随 "+unit(applied,"%")+" · "+detail+"　"+tip);
}
el("detectorPercent").oninput=el("personPercent").oninput=()=>{confidenceDirty=true;renderConfidence(active());};
el("personConfidenceForm").onsubmit=async e=>{
 e.preventDefault();renderConfidence(active());
 if(el("applyPersonPercent").disabled||confidenceSending)return;
 const percent=Number(el("personPercent").value),detector_percent=Number(el("detectorPercent").value);
 confidenceSending=true;renderConfidence(active());
 try{
  if(await command("person_confidence",{percent,detector_percent})){
   confidenceDirty=false;
   await poll();
   help("已保存检测最低分 "+detector_percent+"%，跟随最低分 "+percent+"%");
  }
 }finally{confidenceSending=false;renderConfidence(active());}
};
function renderOwner(){
 const own=active(),busy=state?.control==="busy"||(!lease&&state?.control==="yours");
 renderRecording();
 renderSync(own);
 const b=state?.base;
 const blocked=dir=>b?.guard||(dir==="forward"?b?.forward_guard:dir==="back"?b?.back_guard:b?.turn_guard);
 if(hold?.kind==="drive"&&(!b?.online||b.zero_pending||hold.epoch!==b.odom_epoch||blocked(hold.dir)))endHold();
 renderClean(own);
 txt("take",state?.stop_pending?.length?"等待停机确认":own?"释放控制":busy?"控制已占用":"接管控制");
 el("take").disabled=claiming||!connected||(!own&&busy);
 all("[data-drive],[data-lift],[data-mode],[data-target],[data-center],[data-step],[data-aim],input[data-head],#focus,#height,#liftGo,#zero,#liftCheck,#liftUnknown").forEach(n=>{n.disabled=!own;});
 all("[data-relax],#liftStop,#baseStop").forEach(n=>{n.disabled=!lease;});
 if(own&&state){
  const lampSynced=Boolean(state.lamp_sync&&state.lamp_sync.mode!=="off");
  all("[data-drive]").forEach(n=>n.disabled=!b.online||!!b.zero_pending||!!blocked(n.dataset.drive));
  if(!state.lift.ready)all("[data-lift],#zero,#liftCheck,#liftUnknown").forEach(n=>n.disabled=true);
  el("height").disabled=el("liftGo").disabled=!state.lift.ready||!state.lift.can_target;
  if(state.lift.direction)all("#zero,#liftCheck,#liftUnknown").forEach(n=>n.disabled=true);
  all("input[data-head]").forEach(r=>{
   const h=state[r.dataset.head+"_head"],i=r.dataset.axis==="pan"?0:1;
   r.disabled=!h.ready||h.available_axes?.[i]===false||(r.dataset.head==="lamp"&&lampSynced);
   all('[data-slider="'+r.id+'"],[data-aim="'+r.id+'"]').forEach(n=>n.disabled=r.disabled);
  });
  all("[data-center]").forEach(n=>{
   const h=state[n.dataset.center+"_head"];
   n.disabled=!h.ready||h.available_axes?.includes(false)||h.limits.some(([lo,hi])=>lo>0||hi<0)||(n.dataset.center==="lamp"&&lampSynced);
  });
  all("[data-mode]").forEach(n=>{
   const missing=state.vision.unavailable?.[n.dataset.mode]||(n.dataset.mode==="follow"&&!state.camera_head.ready?"相机云台未就绪":"");
   n.disabled=Boolean(missing);n.title=missing;
  });
  all("[data-target]").forEach(n=>{
   const missing=state.vision.target_errors?.[n.dataset.target]||"";
   n.disabled=Boolean(missing);n.title=missing;
  });
  el("focus").disabled=!state.vision.live;
 }
 el("speed").disabled=false;
 renderArc(own);renderFollow(own);renderConfidence(own);
}
function updateFeed(){
 const v=state?.vision;
 wantedFeed=connected&&!document.hidden&&page==="drive"&&v&&(v.mode==="live"?v.live:v.model_live)?(v.mode==="live"?"raw":v.target||"person"):"";
 const img=el("feed");
 if(!wantedFeed){
  if(shownFeed||img.hasAttribute("src"))img.removeAttribute("src");
  shownFeed="";img.hidden=true;el("viewEmpty").hidden=false;return;
 }
 if(shownFeed!==wantedFeed&&performance.now()>=retryFeed){
  shownFeed=wantedFeed;img.hidden=false;el("viewEmpty").hidden=true;
  img.src="/api/video?t="+Date.now();
 }
}
el("feed").onerror=()=>{if(!shownFeed)return;shownFeed="";retryFeed=performance.now()+900;el("feed").hidden=true;el("viewEmpty").hidden=false;};
const trackWords={waiting:"等待目标",follow:"正在调整",settling:"等待云台稳定",centered:"已居中",limit:"已到限位",axis_hold:"保持角度",acquiring:"正在确认目标"};
function drawHead(name,h){
 const id=name+"Head",tracking=name==="camera"&&state.vision.mode==="follow";
 const first=h.position.some((p,i)=>!present(p)&&h.available_axes?.[i]!==false);
 const notes=[];
 if(first&&h.ready)notes.push("首次操作会直接转到所选目标，实际转幅可能超过 5°。");
 if(name==="lamp"&&Number.isFinite(h.center_elevation_deg)&&Number.isFinite(h.max_elevation_deg))
  notes.push("俯仰回中"+elevationText(h.center_elevation_deg)+"，当前最高可设到"+elevationText(h.max_elevation_deg)+"。");
 if(name==="lamp"&&h.range_source==="nominal")notes.push("脉宽按标称值换算。");
 txt(id+"Range",notes.join(""));
 badge(id+"Badge",h.error|| (tracking?(trackWords[h.tracking]||"跟随中"):h.enabled.some(Boolean)?"已输出":h.ready?"已释放":"未就绪"),h.error?"warn":tracking||h.enabled.some(Boolean)?"good":"");
 ["pan","tilt"].forEach((axis,i)=>{
  const key=id+axis,r=el(key);r.min=h.limits[i][0];r.max=h.limits[i][1];r.step=".1";
  if(editing.has(key)||pendingHead.has(key))return;
  const target=headTarget(h,i),pos=h.position[i],aim=el(key+"Aim");
  r.value=target;aim.hidden=present(pos)||!h.ready||h.available_axes?.[i]===false;
  aim.textContent="转到 "+target+"°";
  const label=h.available_axes?.[i]===false?"装配限位锁定":present(pos)?
   ("指令 "+pos+"°"+(target===pos?"":" → 目标 "+target+"°")):
   ((present(h.target[i])?"目标 ":present(h.parked?.[i])?"上次停放 ":"起始目标 ")+target+"°");
  const beam=name==="lamp"&&axis==="tilt"&&Number.isFinite(h.beam_elevation_deg)?"　光束估计"+elevationText(h.beam_elevation_deg):"";
  txt(key+"Value",label+beam);
 });
}
function baseConnection(b){
 if(b.zero_pending)return {badge:"停车待确认",detail:"等待双轮零速回包",hint:"停车尚未确认，请勿按 CLEAN 或移动车辆。"};
 const manual="请确认车身灯已灭且周围安全，接管后切回手动驾驶，点「唤醒底盘」。";
 switch(b.link_state){
  case "rebooting":return {badge:"车身重启中",detail:"已收到车身启动信息",hint:"正在等待连续零速回包，请勿按 CLEAN。恢复后需重新操作。"};
  case "sleep_suspected":return {badge:"疑似休眠",detail:"离座静置后长时间无回包",hint:manual};
  case "silent":return {badge:"车身无回包",detail:"串口已打开，持续静默",hint:b.wake_allowed?"可能休眠或接线异常。"+manual:"请检查供电和接线，暂不允许按键。"};
  case "waking":return {badge:"等待唤醒",detail:"已发出按压请求",hint:"正在等待车身回包，请勿重复按键。"};
  case "observing":return {badge:"唤醒观察中",detail:"已恢复回包",hint:"刚唤醒，车身可能再次重启。建议等观察结束再行驶。"};
  case "non_telemetry":return {badge:"串口有数据",detail:"未收到有效传感器帧",hint:"正在重新同步，暂不允许按 CLEAN。"};
  case "port_down":return {badge:"串口不可用",detail:"等待 USB 串口",hint:"请检查 USB 转接线及端口占用情况。"};
 }
 if(b.online)return {badge:"底盘在线",detail:b.status||"已连接"};
 if(b.confirming)return {badge:"底盘确认中",detail:"已收到数据，正在确认连续回包"};
 if(b.status==="串口未连接或已占用")return {
  badge:"串口不可用",detail:b.status,hint:"检查树莓派上的 USB 转接线，以及是否有其他程序在使用串口。"
 };
 if(present(b.last_valid_ms)){
  const gap=(b.last_valid_ms/1000).toFixed(1);
  const detail=present(b.last_rx_ms)&&b.last_rx_ms<450?"收到串口数据，但没有有效车身帧":"车身已 "+gap+" 秒没有回包";
  return {badge:"底盘重连中",detail,hint:"本次服务已断流 "+(b.stream_losses??1)+" 次，正在自动重连。恢复后请重新核对站位和标定，车辆不会自行恢复行驶。"};
 }
 if(present(b.age_ms))return {badge:"遥测中断",detail:"末次底盘数据 "+b.age_ms+" ms 前"};
 if(b.status?.startsWith("等待 Roomba"))return {
  badge:"等待车身数据",detail:"串口已打开，等待有效的车身数据",
  hint:"驾驶台通过串口单独控制车轮。请检查车身端的串口连接，驾驶台会自动重试。"
 };
 return {badge:"底盘待连接",detail:b.status||"等待底盘状态"};
}
function render(){
 const b=state.base,v=state.vision,l=state.lift;
 const link=baseConnection(b);
 txt("network","");el("network").innerHTML='<i class="dot online"></i> 树莓派在线';
 badge("baseBadge",link.badge,b.online&&!b.zero_pending&&b.link_state!=="observing"?"good":"warn");
 txt("quickBase",b.online&&link.badge==="底盘在线"?"Roomba 在线":link.badge);el("baseDot").classList.toggle("online",b.online);
 txt("quickBattery",unit(b.percent,"%"));txt("quickTemp",unit(state.pi_c," °C"));
 txt("quickAge",b.online?"底盘数据 "+b.age_ms+" ms 前":link.detail);
 const guard=b.guard||b.forward_guard||link.hint||"";txt("baseGuard",guard);el("baseGuard").hidden=!guard;
 badge("camBadge",v.mode==="off"?"已关闭":(v.mode==="live"?v.live:v.model_live)?"实时":"启动中",v.live?"good":"");
 txt("viewMsg",v.mode==="off"?"相机已关闭":"等待实时画面");txt("viewHint",v.mode==="off"?"选择「实时画面」打开相机":"IMX708 · 树莓派视频输入");
 all("[data-mode]").forEach(b=>{const on=b.dataset.mode===v.mode;b.classList.toggle("on",on);b.setAttribute("aria-pressed",String(on));});
 all("[data-target]").forEach(b=>{const on=b.dataset.target===(v.target||"person");b.classList.toggle("on",on);b.setAttribute("aria-pressed",String(on));});
 const parts=["采集 "+unit(v.fps," fps")];
 if(v.mode==="detect"||v.mode==="follow")parts.push("检测 "+unit(v.detect_fps," fps"),"模型 "+unit(v.inference_ms," ms"),v.target==="face"?"人脸 "+unit(v.faces," 张"):"人体 "+unit(v.people," 个"));
 if(v.model_live&&Number.isFinite(v.frame_age_ms))parts.push("画面延迟 "+v.frame_age_ms+" ms");
 if(v.model_live&&v.detector_size)parts.push("输入 "+v.detector_size+
  (v.detector_height&&v.detector_height!==v.detector_size?" × "+v.detector_height:"")+" px"+(v.arc_crop?" · 圆弧中央取景":""));
 if(v.mode==="follow")parts.push(state.camera_head.track_reason||trackWords[state.camera_head.tracking]);
 if(v.mode==="follow"&&state.camera_head.offset)parts.push("中心误差 "+state.camera_head.offset.join(" / ")+" px");
 txt("camStats",v.error||v.unavailable?.[v.mode]||(v.mode==="off"?"IMX708 Wide":parts.filter(Boolean).join("　·　")));
 drawHead("camera",state.camera_head);drawHead("lamp",state.lamp_head);
 txt("liftMm",unit(l.mm));el("liftBar").style.width=(l.mm||0)/2+"%";
 badge("liftBadge",!l.ready?"未就绪":l.direction>0?"伸出中":l.direction<0?"缩回中":l.can_target?"可按高度到位":"可按住点动",l.direction?"good":"");
 txt("liftReferenceNote",!l.ready?l.error:l.can_target?"已核对高度，可选择目标。":l.direction?"高度按通电时间估算，松手可停止点动。":"可按住伸出或缩回。按高度自动到位前，请在完全缩回时设零，或输入实测高度。"+(l.reference_reason?.includes("异常")||l.reference_reason?.includes("上限")?l.reference_reason:""));
 if(Date.now()>flashUntil){const message=state.notice;el("notice").hidden=!message;if(message)txt("notice",message);}
 if(page==="sensors")renderSensors(link.detail);
 renderOwner();updateFeed();
}
function renderSensors(serialStatus){
 const b=state.base,v=state.vision,vals=(a,u="")=>Array.isArray(a)?a.map(v=>unit(v,u)).join(" / "):"—";
 const flags=(v,labels)=>!present(v)?"—":labels.filter(([bit])=>v&bit).map(a=>a[1]).join("、")||"正常";
 const switchVal=v=>present(v)?(v?"触发":"正常"):"—";
 const safeText=!b.online?"—":b.mode===b.passive_mode?"被动遥测":b.mode===b.passive_mode+1?"Safe 驱动":"未知";
 const hero=[["底盘电量",unit(b.percent,"%"),unit(b.volts," V")],["树莓派温度",unit(state.pi_c," °C"),"CPU 温度"],["轮端累计路程",present(b.travel_mm)?(b.travel_mm/1000).toFixed(2)+" m":"—","本次服务运行期间"]];
 el("summaryMetrics").replaceChildren(...hero.map(([name,v,sub])=>{const d=document.createElement("div");d.className="stat";["span","strong","small"].forEach((tag,i)=>{const n=document.createElement(tag);n.textContent=[name,v,sub][i];d.append(n);});return d;}));
 const charge=["未充电","恢复充电","充电中","涓流充电","等待","故障"];
 const groups=[
 ["底盘通信",[["连接状态",baseConnection(b).badge],["重启次数",unit(b.reset_count)],["断流次数",unit(b.stream_losses)],["上次有效帧",unit(b.last_valid_ms," ms 前")]]],
 ["底盘与电池",[["串口",serialStatus],["控制模式",safeText],["电量 / 容量",vals(b.online?[b.charge_mah,b.capacity_mah]:null," mAh")],["电池电流",unit(b.ma," mA")],["电池温度",unit(b.battery_c," °C")],["充电状态",charge[b.charge_state]||"—"],["充电来源",!present(b.charger)?"—":b.charger?flags(b.charger,[[1,"充电口"],[2,"充电座"]]):"未连接"]]],
 ["接触与防跌落",[["前碰撞条",flags(b.bump,[[1,"右"],[2,"左"]])],["落轮",flags(b.bump,[[4,"右轮"],[8,"左轮"],[16,"万向轮"]])],["悬崖 左 / 左前 / 右前 / 右",b.cliff?b.cliff.map(switchVal).join(" / "):"—"],["悬崖信号",vals(b.cliff_signals)],["墙面 / 虚拟墙",b.online?[b.wall,b.virtual_wall].map(switchVal).join(" / "):"—"],["墙面信号",unit(b.wall_signal)],["驱动轮过流",flags(b.overcurrent,[[8,"右轮"],[16,"左轮"]])]]],
 ["红外与近障",[["近障触发",flags(b.near,[[1,"左"],[2,"左前"],[4,"左中"],[8,"右中"],[16,"右前"],[32,"右"]])],["左 / 左前 / 左中",vals(b.near_signals?.slice(0,3))],["右中 / 右前 / 右",vals(b.near_signals?.slice(3))],["红外码 全向 / 左 / 右",vals(b.ir)],["灰尘信号",unit(b.dirt)],["机身按钮位图",unit(b.buttons)]]],
 ["里程与驱动",[["编码器 左 / 右",vals(b.encoders)],["目标轮速 左 / 右",vals(b.target_wheels," mm/s")],["串口下发 左 / 右",vals(b.sent_wheels," mm/s")],["车身回报请求 左 / 右",vals(b.requested_wheels," mm/s")],["编码器估速 左 / 右",vals(b.encoder_mm_s," mm/s")],["估速窗口",unit(b.velocity_window_ms," ms")],["轮轴中点累计路程估计",unit(b.center_travel_mm," mm")],["估算 X / Y",vals(b.odom_mm," mm")],["估算航向",unit(b.heading_deg,"°")],["左 / 右轮电流",vals(b.motor_ma?.slice(0,2)," mA")],["主刷 / 边刷电流",vals(b.motor_ma?.slice(2)," mA")],["行走检测位图",unit(b.stasis)]]],
 ["相机与光照",[["相机帧率",unit(v.fps," fps")],["检测帧率",unit(v.detect_fps," fps")],["检测输入",unit(v.detector_size," px")],["取图方式",({shared:"共享内存",jpeg:"JPEG"})[v.frame_transport]||"—"],["取图耗时",unit(v.fetch_ms," ms")],["模型耗时",unit(v.inference_ms," ms")],["曝光到检测完成",unit(v.result_age_ms," ms")],["最近检测帧龄",unit(v.frame_age_ms," ms")],["对焦状态",v.focus||"—"],["光照 宽光谱 / 红外",vals(state.ambient)],["光照单位","TSL2591 原始计数"]]],
 ["推杆与附件",[["估算高度",unit(state.lift.mm," mm")],["设定目标",unit(state.lift.target," mm")],["伸缩速度设定",unit(state.lift.rate," mm/s")],["相机云台指令",vals(state.camera_head.position,"°")],["灯光云台指令",vals(state.lamp_head.position,"°")],["灯 / 移动电源电量","无遥测接线"]]]
 ];
 const wrap=el("sensorGroups");wrap.replaceChildren(...groups.map(([title,rows])=>{
  const section=document.createElement("section");section.className="card";const h=document.createElement("h2");h.textContent=title;section.append(h);
  const dl=document.createElement("dl");for(const [name,value] of rows){const div=document.createElement("div");div.className="reading";const dt=document.createElement("dt"),dd=document.createElement("dd");dt.textContent=name;dd.textContent=value;div.append(dt,dd);dl.append(div);}section.append(dl);return section;
 }));
}
async function poll(){
 if(busyPoll)return;busyPoll=true;
 const version=sessionVersion;
 try{
  const data=await api("state",undefined,{signal:AbortSignal.timeout(1800)});
  if(version!==sessionVersion)return;
  state=data;connected=true;lastAt=performance.now();if(lease&&data.control!=="yours"){dropHeld();lease=null;}
  el("pairScreen").hidden=true;el("shell").hidden=false;render();
 }catch(e){
  if(version!==sessionVersion)return;
  connected=false;dropHeld();dropFollow();lease=null;
  if(e.status===403&&wifiPage){needsPairing=false;showLogin(e.message);}
  else if(e.status===401){needsPairing=!fieldPage;showLogin();}
  else if(!el("shell").hidden){
   help("树莓派连接中断，页面保留上次读数。恢复后请重新接管");
   txt("network","树莓派离线");txt("quickBase","底盘状态未知");txt("quickAge","等待树莓派重新连接");
   el("baseDot").classList.remove("online");badge("baseBadge","数据中断","warn");badge("camBadge","数据中断","warn");
   updateFeed();renderOwner();
  }
  else showLogin("暂时连不到树莓派，正在重试");
 }finally{busyPoll=false;}
}
setInterval(async()=>{
 if(!lease||heartPending||document.hidden)return;
 heartPending=true;const last=lease;
 try{await api("heartbeat",{lease:last},{signal:AbortSignal.timeout(1000)});}
 catch(e){if(lease===last){lease=null;dropHeld();renderOwner();help(e.message);}}
 finally{heartPending=false;}
},500);
const codeFromLink=new URLSearchParams(location.hash.slice(1)).get("pair");
if(codeFromLink)history.replaceState(null,"",location.pathname);
if(codeFromLink&&!fieldPage)pair(codeFromLink);else poll();
setInterval(()=>{if(!document.hidden&&!needsPairing)poll();},350);
