"use strict";
const el=id=>document.getElementById(id), msg=s=>{el("msg").textContent=s};
const ui=window.pilotUI={compact:false,exit:0,rtt:0,view:"fusion",tilt:53};
const views=["fusion","cameras","model"];
function selectView(view){
  ui.view=view;
  for(const b of document.querySelectorAll("[data-view]"))b.setAttribute("aria-pressed",String(b.dataset.view===view));
  el("viewnote").textContent={
    fusion:"立体双臂与相机深度点，配合三路原图。未观测到的区域留空。",
    cameras:"只看头部和两腕图像，保留操作状态。无额外立体模型。",
    model:"直接显示完整仿真物体和双臂，作为对照。"
  }[view];
}
for(const b of document.querySelectorAll("[data-view]"))b.onclick=()=>selectView(b.dataset.view);
selectView(ui.view);
const hints={
  free:"正对前方进入。左右手分别控制同侧夹爪的位置、朝向和开合。",
  targets:"分别将青色指尖移入两个光环，同时保持半秒。目标半径 18 mm。",
  carry:"手腕朝向固定。双手下移约 4 cm，夹爪对准把手。两扳机扣到底并保持，抬起、前推至框内、放低，缓松扳机等箱子落稳。",
  gauge:"先以张开状态对准两枚样件，再轻扣扳机调节爪距。左 28 mm、右 52 mm，保持半秒。只跟平移，工具朝向固定。",
  turn:"两个末端位置不动，左右手分别向外转腕 20°，青色指针对准橙色标记并保持半秒。",
  solo:"沿左右方向独立运动。松开侧握，短按 B 改变起点。",
  share:"固定朝向，在横向上重新分担运动。中点最多允许调整 50 mm。"
};
const pairedOnly=mode=>mode==="carry"||mode==="share";
ui.options=Array.from(el("mode").options,e=>({id:e.value,label:e.textContent,paired:pairedOnly(e.value)}));
ui.options.forEach((x,i)=>x.help=[
 "位置、转腕各自跟手","下移对准，扣紧并保持，搬到框内再松开",
 "左右爪距分别调到 28 和 52 mm","固定位置，双腕各向外转 20°",
 "两个青点各入一环，保持半秒","仅左右移动，各臂自行停止","仅左右移动，一侧受限时另一侧补位"
][i]);
el("video").checked=!sessionStorage.getItem("s5-eye-v5");
el("mode").onchange=el("independent").onchange=()=>{
  const mode=el("mode").value,paired=pairedOnly(mode);
  const solo=el("independent").checked&&!paired;
  el("hint").textContent=hints[mode];
  el("gripkey").textContent=solo?"分别侧握":"同时侧握";
  el("gripnote").textContent=paired
    ?"搬箱和协同横移始终需要双握，松开一侧即全停。此选项适用于其他任务。"
    :solo?"松开的一侧保持位置、朝向和爪距。两侧都握可同时控制双臂。"
         :"双手同时侧握才跟随，松开任意一侧即全停。";
};
el("mode").onchange();
el("real").onchange=()=>{
  const real=el("real").checked;
  el("mode").disabled=real;
  el("flat").disabled=real;
  el("video").disabled=real||el("flat").checked;
  el("allow").disabled=real;
};
el("flat").onchange=()=>{
  el("video").disabled=el("flat").checked||el("real").checked;
  el("ar").textContent=el("flat").checked?"二维透视":"3D 透视";
  el("go").textContent=el("flat").checked?"二维 VR":"3D VR";
};
let live=null, loading=false;
async function post(path,body){
  const res=await fetch(path,{method:"POST",headers:{"Content-Type":"application/json"},
    body:JSON.stringify(body),signal:AbortSignal.timeout(600)});
  if(!res.ok)throw new Error("HTTP "+res.status);
  return res;
}
const report=s=>post("/state",{event:String(s).slice(0,140)}).catch(()=>{});
async function refresh(){
  if(live||document.hidden)return;
  try{
    const stat=await (await fetch("/status",{cache:"no-store",signal:AbortSignal.timeout(1200)})).json();
    if(stat.version!=="pilot-5")throw new Error("wrong version");
    el("real").disabled=!stat.real_available;
    el("realnote").textContent=stat.real_available?"需要双臂反馈和三路相机":"需要在主机启用实机服务";
    el("online").textContent="●　仿真在线　 /　 MuJoCo";
    if(el("live").complete)el("live").src="/frame.jpg?v="+Date.now();
  }catch(_){el("online").textContent="电脑未连接 · 请重新运行启动脚本"}
}
setInterval(refresh,2200); refresh();
(async()=>{
 const [ar,vr]=await Promise.all(["immersive-ar","immersive-vr"].map(
   type=>navigator.xr?navigator.xr.isSessionSupported(type).catch(()=>false):false));
 el("go").hidden=!vr;el("ar").hidden=!ar;
 msg(ar||vr?"双手柄就绪后，选择透视或 VR。":"当前只预览。请在 Quest 浏览器中打开本页。");
 report("support ar="+ar+" vr="+vr);
})();
el("go").onclick=()=>enter(false);
el("ar").onclick=()=>enter(true);

async function enter(ar){
 if(live||loading)return;
 loading=true;
 const real=el("real").checked;
 const uid=Date.now(),spatial=real||!el("flat").checked,allow=!real&&el("allow").checked,mode=real?"free":el("mode").value;
 const video=!real&&spatial&&el("video").checked,independent=real||el("independent").checked;
 ui.real=real;if(real)selectView("cameras");
 ui.tilt=Number(el("tilt").value);ui.feed=null;ui.recent=null;ui.uid=uid;
 let session=null,draw=null,pending=null,sequence=0,exiting=false,failed=false,finishVideo=null;
 let current=mode,choose=null,disarm=true;
 const send=async data=>{
   const start=performance.now();
   try{
     const response=await post("/input",{...data,id:uid,seq:++sequence,spatial,mode,real,independent,record:allow,video,ms:ui.rtt,
       view:spatial?ui.view:"flat",tilt:ui.tilt,feed:ui.feed});
     if(spatial&&live===session&&draw){
       const packet=await response.json();
       if(live===session&&packet.session===uid){
         draw.update(packet);
         if(packet.modeId){
           current=packet.modeId;
           if(choose===current)choose=null;
           if(el("mode").value!==current){el("mode").value=current;el("mode").onchange()}
         }
       }
     }
     const ms=performance.now()-start;
     ui.rtt=ui.rtt ? .85*ui.rtt+.15*ms : ms;
   }catch(_){disarm=true;msg("电脑连接中断，请检查设备连接。")}
 };
 try{
   const s=session=await navigator.xr.requestSession(ar?"immersive-ar":"immersive-vr");
   live=s;ui.exit=0;ui.rtt=0;ui.compact=false;ui.menu=null;ui.video="";window.handHint="";
   el("recap").textContent="";
   report(ar?"entered AR":"entered VR");
   s.addEventListener("end",async()=>{
     exiting=true;
     if(pending)await pending;
     if(finishVideo)await finishVideo();
     try{
       const res=await post("/input",{id:uid,spatial:true,independent,record:allow,exit:true});
       const last=await res.json();
       el("recap").textContent="本次结束   ·   受阻 "+last.blocks+" 段　/　标记 "+last.marks+" 次　"+ui.video;
     }catch(_){}
     live=null;loading=false;
     if(!failed){report("ended");msg("已退出。可在本页重新选择练习。")}
     refresh();
   },{once:true});
   const ref=await s.requestReferenceSpace("local");
   draw=await (spatial?startArms:startView)(s,document.createElement("canvas"),ar);
   if(video)finishVideo=startPilotClip(uid,ui);
   let align=null,lastDiag="",latest=0,hold=null,wasX=false,shortB=false;
   const held=new Set(),released=new Set();
   let wasY=false,wasA=false,stickReady=true,suppressA=false;
   function feedback(t,value){
     if(t-latest>1200||(value!==lastDiag&&t-latest>160)){
       report("XR "+value);lastDiag=value;latest=t;
     }
   }
   ref.addEventListener("reset",()=>{align=null;disarm=true;draw.recenter?.()});
   s.addEventListener("visibilitychange",()=>{disarm=true;hold=null;shortB=false;ui.exit=0;ui.menu=null;choose=null});
   function loop(t,f){
     if(live!==s||exiting)return;
     s.requestAnimationFrame(loop);
     try{
       const drawnView=ui.view;
       const fresh=draw(f,ref),viewer=f.getViewerPose(ref);
       const packet={},diag=[];
       let stick=0;
       const visible=s.visibilityState==="visible"&&!!viewer;
       if(spatial)align=draw.align;
       if(!align&&viewer){
         const m=viewer.transform.matrix,half=-Math.atan2(m[8],m[10])/2;
         align=[Math.sin(half),Math.cos(half)];
       }
       const [v,w]=align||[0,1],c=w*w-v*v,h=2*v*w;
       for(const src of s.inputSources){
         const side=src.handedness;
         const grip=src.gripSpace?f.getPose(src.gripSpace,ref):null;
         const reason=!src.gripSpace?"no-space":!src.gamepad?"no-pad":src.hand?"hand":!grip?"no-pose":grip.emulatedPosition?"emulated":"ok";
         diag.push(side+"/"+reason);
         if(!["left","right"].includes(side)||reason!=="ok")continue;
         const p=grip.transform.position,q=grip.transform.orientation,b=src.gamepad.buttons;
         const vStick=src.gamepad.axes?.[3]??src.gamepad.axes?.[1]??0;
         if(Math.abs(vStick)>Math.abs(stick))stick=vStick;
         packet[side]={pose:[c*p.x+h*p.z,p.y,-h*p.x+c*p.z,w*q.x+v*q.z,w*q.y+v*q.w,w*q.z-v*q.x,w*q.w-v*q.y],
           grip:b[1]?.value||0,trigger:b[0]?.value||0,first:!!b[4]?.pressed,second:!!b[5]?.pressed};
       }
       const loose=visible&&(packet.left?.grip||0)<.4&&(packet.right?.grip||0)<.4;
       // Local-only exit works even when the host stops responding.
       const bDown=loose&&packet.right?.second;
       if(bDown){if(hold===null)hold=t}
       else{
         if(packet.right&&loose&&hold!==null)shortB=true;
         if(!packet.right||!loose)shortB=false;
         hold=null;
       }
       const since=hold;
       ui.exit=since===null?0:Math.min(1,(t-since)/1000);
       if(ui.exit>=1){exiting=true;s.end();return}
       if(!real&&spatial&&visible&&packet.left?.first&&!wasX&&ui.menu==null){
         selectView(views[(views.indexOf(ui.view)+1)%views.length]);
       }
       wasX=!!packet.left?.first;
       const y=!!packet.left?.second,a=!!packet.right?.first;
       if(!real&&spatial&&loose&&y&&!wasY&&packet.right){
         ui.menu=ui.menu==null?ui.options.findIndex(o=>o.id===current):null;
       }
       if(ui.menu!=null){
         if(Math.abs(stick)<.32)stickReady=true;
         if(stickReady&&Math.abs(stick)>.66){
           ui.menu=(ui.menu+ui.options.length+Math.sign(stick))%ui.options.length;
           stickReady=false;
         }
         if(a&&!wasA&&loose&&packet.left){
           choose=ui.options[ui.menu].id;ui.menu=null;suppressA=true;
         }
         if(shortB){shortB=false;ui.menu=null}
       }
       wasY=y;wasA=a;
       if(!a)suppressA=false;
       if(packet.right&&suppressA)packet.right.first=false;
       if((ui.menu!=null||choose)&&packet.left&&packet.right){
         if(choose&&loose)packet.choose=choose;
         if(!loose){ui.menu=null;choose=null;disarm=true}
       }
       const switching=drawnView!==ui.view;
       // Even while waiting for a reply, retain a dropped frame or a brief
       // release. A re-grip must never bridge the intervening hand motion.
       if(pending){
         if(!visible||!fresh||switching||draw.waitCamera||!packet.left||!packet.right)disarm=true;
         else for(const side of held)if(packet[side].grip<=.5)released.add(side);
         return;
       }
       if(packet.right){
         packet.right.second=shortB;
         shortB=false;
       }
       window.handHint=(packet.left?"左 ✓":"左 —")+"    "+(packet.right?"右 ✓":"右 —");
       const waitCamera=spatial&&visible&&(switching||draw.waitCamera);
       // An incomplete pair already stops the host. Forward the tracked hand
       // so the panel identifies which controller is missing.
       const valid=fresh&&visible&&!waitCamera&&(!disarm||!packet.left||!packet.right);
       held.clear();
       if(valid&&packet.left&&packet.right){
         for(const side of ["left","right"])if(packet[side].grip>.5){
           held.add(side);
           if(released.has(side))packet[side].regrip=true;
         }
       }
       released.clear();
       feedback(t,(spatial?ui.view+" ":"2D ")+(ar?"AR ":"VR ")+(valid?(diag.join(" ")||"wait"):"pause"));
       disarm=false;
       pending=send(waitCamera?{...packet,waitCamera:true}:valid?packet:{}).finally(()=>{pending=null});
     }catch(e){
       failed=true;exiting=true;msg("显示中断 · "+e.message);report("draw "+e.message);s.end();
     }
   }
   s.requestAnimationFrame(loop);
 }catch(e){
   failed=true;loading=false;msg("未进入 · "+e.message);report(e.name+" "+e.message);
   if(session)session.end().catch(()=>{});
 }
}
