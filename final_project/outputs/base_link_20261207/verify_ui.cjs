const {chromium}=require(require("path").join(process.env.USERPROFILE,".cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright"));
(async()=>{
 const browser=await chromium.launch({headless:true,executablePath:"C:/Program Files/Google/Chrome/Application/chrome.exe"});
 try{
  for(const [width,height] of [[360,800],[1440,940]]){
   const page=await browser.newPage({viewport:{width,height},isMobile:width<400,hasTouch:width<400});
   const faults=[];
   page.on("pageerror",e=>faults.push(e.name));
   await page.route("**/*",route=>{
    const req=route.request(),u=new URL(req.url());
    if(req.method()==="GET"&&u.origin==="http://192.168.0.5:8780"&&["/","/app.js","/style.css","/icon.svg","/api/state"].includes(u.pathname))return route.continue();
    return route.abort();
   });
   const res=await page.goto("http://192.168.0.5:8780/",{timeout:9000});
   await page.locator("#shell").waitFor({state:"visible",timeout:6000});
   await page.waitForFunction(()=>document.getElementById("baseBadge").textContent!=="等待读数",undefined,{timeout:5000});
   const card=page.locator(".drive-card");
   const read=await card.evaluate(n=>({badge:n.querySelector("#baseBadge").textContent,button:n.querySelector("#pressClean").textContent,disabled:n.querySelector("#pressClean").disabled,overflow:document.documentElement.scrollWidth>innerWidth+1,cardOverflow:n.scrollWidth>n.clientWidth+1}));
   console.log(JSON.stringify({width,http:res.status(),faults,...read}));
   if (faults.length||!read.disabled||read.overflow||read.cardOverflow)throw Error("UI verification failed");
   await card.screenshot({path:require("path").join(__dirname,"base_"+(read.button==="唤醒底盘"?"wake_":"state_")+width+".png"),timeout:5000});
   await page.close();
  }
 }finally{await browser.close()}
})().catch(e=>{console.error(e.message.slice(0,340));process.exitCode=1});
