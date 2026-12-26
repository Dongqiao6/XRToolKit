"use strict";
// A triptych and a local point sample are derived from the same camera frame.
// No scene graph objects from the simulator are drawn in these two views.
window.pilotScreen=function(view){
  const big=view==="cameras",H=big?1360:640, W=2048;
  const frames=big?[[544,74,960,540],[32,658,976,549],[1040,658,976,549]]:
    [[704,86,640,360],[28,86,640,360],[1380,86,640,360]];
  const pitch=big?.51:.18, width=big?2.16:1.78, d=big?1.33:1.41;
  const co=Math.cos(pitch),sn=Math.sin(pitch),vertices=[];
  function plane(kind,x,y,w,h,left,right){
    const points=[[0,0],[1,0],[1,1],[0,1]];
    for(const i of [0,1,2,0,2,3]){
      const [u,v]=points[i],a=(.5-(x+w*u)/W)*width,b=(H*.5-y-h*v)*width/W;
      vertices.push(kind,.078+d*co+b*sn,a,1.49-d*sn+b*co,
        left+(right-left)*u,v,0,1,1,1);
    }
  }
  plane(-2,0,0,W,H,0,1);
  frames.forEach(([x,y,w,h],i)=>plane(-3,x,y,w,h,(i+.001)/3,(i+.999)/3));
  return {W,H,frames,big,vertices:new Float32Array(vertices)};
};

window.pilotSensors=function(gl,ui,cloud){
  let ended=false,controller,lastFrame=null,mode=null,startSeq=-1;
  const rgb=gl.createTexture();
  gl.activeTexture(gl.TEXTURE1);gl.bindTexture(gl.TEXTURE_2D,rgb);
  for(const p of [gl.TEXTURE_MAG_FILTER,gl.TEXTURE_MIN_FILTER])gl.texParameteri(gl.TEXTURE_2D,p,gl.LINEAR);
  for(const p of [gl.TEXTURE_WRAP_S,gl.TEXTURE_WRAP_T])gl.texParameteri(gl.TEXTURE_2D,p,gl.CLAMP_TO_EDGE);
  gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,1,1,0,gl.RGBA,gl.UNSIGNED_BYTE,new Uint8Array([24,43,57,255]));
  gl.activeTexture(gl.TEXTURE0);
  async function poll(){
    const t=performance.now();
    let image,delay=64;
    try{
      if(ended)return;
      if(ui.view==="model"||mode!==ui.view){delay=100;return}
      controller=new AbortController();
      const timer=setTimeout(()=>controller.abort(),1100);
      let buf;
      try{
        const res=await fetch("/sensors",{cache:"no-store",signal:controller.signal});
        if(!res.ok||res.status===204){delay=90;return}
        buf=await res.arrayBuffer();
      }finally{clearTimeout(timer)}
      if(buf.byteLength<24)return;
      const header=new DataView(buf);
      const [seq,tilt,size,n,age,isCloud]=[0,4,8,12,16,20].map(k=>header.getUint32(k,true));
      if(seq<startSeq||tilt!==ui.tilt||!!isCloud!==(ui.view==="fusion")||
         size+24+n*16!==buf.byteLength||size>1500000||n>40000)return;
      image=await createImageBitmap(new Blob([new Uint8Array(buf,24,size)],{type:"image/jpeg"}));
      if(ended||seq<startSeq||mode!==ui.view||!!isCloud!==(mode==="fusion"))return;
      const at=t-age;
      if(performance.now()-at>450)return;
      gl.activeTexture(gl.TEXTURE1);gl.bindTexture(gl.TEXTURE_2D,rgb);
      gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,image);
      gl.activeTexture(gl.TEXTURE0);
      const points=new Float32Array(n*10);
      for(let i=0;i<n;i++){
        const k=10*i,off=24+size+16*i;
        points[k]=-4;
        for(let j=0;j<3;j++){
          points[k+1+j]=header.getFloat32(off+j*4,true);
          points[k+7+j]=header.getUint8(off+12+j)/255;
        }
      }
      cloud.load(points,gl.DYNAMIC_DRAW);
      lastFrame={at,seq,count:n};
    }catch(_){delay=180}
    finally{
      image?.close();
      if(!ended)setTimeout(poll,Math.max(4,delay-(performance.now()-t)));
    }
  }
  const update=data=>{
    if(mode!==ui.view||data.minCamera>startSeq||data.session!==ui.uid||data.view!==ui.view){
      mode=ui.view;startSeq=data.minCamera||0;lastFrame=null;
    }
    const age=lastFrame?performance.now()-lastFrame.at:Infinity;
    ui.feed=Number.isFinite(age)?Math.min(59999,Math.round(age)):null;
    ui.npoints=age<450?lastFrame.count:0;
    return age<450;
  };
  setTimeout(poll,0);
  return {update,close(){ended=true;controller?.abort();gl.deleteTexture(rgb)}};
};

window.drawCameraPanel=function(ctx,layout,p,live,ui,ok){
  const {W,H,big,frames}=layout,fg="#eef6fc",aqua="#65edd6",soft="#b4cadd",warn="#ffc078";
  const type=(x,y,s,size=32,col=fg,width=1900,bold=560)=>{
    ctx.fillStyle=col;ctx.font=bold+" "+size+"px system-ui, sans-serif";
    ctx.textAlign="left";ctx.textBaseline="middle";ctx.fillText(s,x,y,width);
  };
  const box=(x,y,w,h,c,r=16)=>{
    ctx.fillStyle=c;ctx.beginPath();ctx.roundRect(x,y,w,h,r);ctx.fill()
  };
  ctx.clearRect(0,0,W,H);
  box(0,0,W,H,"#0d1c2b",30);
  const tag=big?"三路相机":"融合";
  type(32,40,tag+"  ·  "+p.mode+"  ·  "+(p.independent?"独立侧握":"需双握"),34,aqua,490,730);
  const controls=p.control||[{},{}];
  const axis=["solo","share"].includes(p.modeId);
  const stat=p.saveError?"记录失败":p.limited?"记录达上限":p.record?"事件记录中":p.allowed?"准备记录":"记录关闭";
  const exit=ui.exit>0;
  const d=p.diagnostic||{},g=p.guide;
  const trail=p.flags?.includes("跟随限步");
  const lag=Math.max(...(p.lag||[0])),turn=Math.max(...(p.twist||[0]));
  const single=p.independent&&p.gripped&&p.activeHands?.includes(false);
  let line=single?(p.activeHands[0]?"左臂跟随　右臂保持":"左臂保持　右臂跟随"):p.rule,detail="";
  if(!live){line="数据中断，松开侧握";detail="检查电脑连接，恢复后重新侧握"}
  else if(exit){line="继续按住 B 返回浏览器";detail="松开 B 可取消"}
  else if(!ok){line=(p.real?"等待真实相机":"等待模拟相机")+" · 暂停跟随";detail="画面恢复后，先松开双侧 Grip 再握紧。"}
  else if(d.cause){line=d.cause;detail=(g?.kind==="recover"?g.hint:d.hint)||"原路退回或松开重握"}
  else if(!p.gripped){
    line=p.info.includes("跟踪")?"等待双手柄跟踪":p.independent?"先松开两侧，再握住要控制的一侧":"先松开两侧，再同时握紧";
    detail=p.independent?"松开的一侧保持位置、朝向和爪距":p.modeId==="carry"?"夹持中恢复跟随，请先扣紧双扳机":p.rule
  }else if(p.info==="练习完成"){line=p.info;detail="松开后短按 B 可重试"}
  else if(trail&&(lag>=10||turn>=6)){
    line="正在追赶 · "+(lag>=10?"位置差 "+lag+" mm":"角度差 "+turn+"°");
    detail="请稍停，等机械臂跟上"
  }else if(p.modeId==="carry"){line="对准把手  ·  扣紧两侧扳机";detail="一起抬起，放到框内后缓松扳机"}
  else if(p.modeId==="gauge")detail="左 28 mm · 右 52 mm，保持半秒";
  else if(p.modeId==="turn")detail="双腕分别向外转 20°，保持半秒";
  else if(p.modeId==="targets")detail="同时对准，保持半秒";
  else if(axis)detail=p.case+"  /  "+p.info;
  else detail=p.independent?"松开哪侧就停哪侧，爪距也保持不变":big?"轻扣扳机控制爪距":"青色实际 · 淡紫期望 · 绿色可行小步";
  if(!big && g?.kind==="recover" && ok && live && !exit)detail=g.hint;
  const danger=!ok||!live||exit||d.cause||trail&&(lag>=10||turn>=6);
  for(const [i,[x,y,w,h]] of frames.entries()){
    box(x-5,y-5,w+10,h+10,"#365064",7);
    ctx.clearRect(x,y,w,h);
    if(!ok){box(x,y,w,h,"#152c40",2);type(x+48,y+h/2,"等待画面",32,soft)}
    const name=[p.real?"真实头部":"头部   "+ui.tilt+"°"+(ui.tilt===53?" 假设":""),"左腕","右腕"][i];
    box(x+12,y+12,i===0?257:137,56,"rgba(11,25,40,.93)",9);
    type(x+32,y+41,name,31,fg,224,650);
  }
  const info=ok?(p.real?"真实相机  ":"模拟相机  ")+ui.feed+" ms":"相机未就绪";
  type(540,40,info+(big?"":"    /    "+ui.npoints+" 点"),29,ok?soft:warn,570);
  type(1130,40,stat+"  ·  受阻 "+p.blocks+"  ·  标记 "+p.marks,29,p.record?"#ffbaac":soft,550);
  type(1735,40,ui.video||(p.real?"实机":"仅仿真"),30,soft,280);
  if(big){
    for(let i=0;i<2;i++){
      const h=controls[i]||{},x=i?1555:48;
      const {tracked,active,text}=pilotHandState(p,i,live,ok);
      type(x,162,(i?"右臂":"左臂")+"   /   "+text,40,!tracked?warn:active?aqua:soft);
      type(x,260,p.real?"实机夹爪":Math.round(p.gaps[i])+" mm",p.real?40:68,fg,400,680);
      for(const [j,label,val] of [[0,"侧握",h.grip],[1,"扳机",h.trigger]]){
        const y=350+j*84;type(x,y,label,32,soft);
        box(x+104,y-10,310,20,"#304758",7);
        if(val>0)box(x+104,y-10,310*val,20,j?warn:aqua,7);
      }
      type(x,554,i?"长按 B 退出":(p.real?"松开侧握停止":"X 切换视图"),36,soft);
    }
  }else{
    for(let i=0;i<2;i++){
      const h=controls[i]||{},x=i?1590:32;
      const {tracked,active,text}=pilotHandState(p,i,live,ok);
      type(x,502,(i?"右":"左")+" · "+text,32,!tracked?warn:active?aqua:soft,191);
      type(x+203,502,"爪距 "+Math.round(p.gaps[i])+" mm",34,fg,225);
      box(x,546,419,12,"#355169",6);
      if(h.trigger>0)box(x,546,419*h.trigger,12,warn,6);
    }
  }
  const mid=big?1265:497;
  type(big?48:526,mid,line,big?45:42,danger?warn:aqua,big?935:1020,680);
  type(big?1030:526,big?mid:mid+50,detail,32,fg,big?980:995);
  type(34,H-36,"X  切视图     Y  任务     A  标记     B  "+(axis?"换起点":"复位")+"    /    长按 B 退出",29,soft,930);
  if(!big)type(1060,H-36,"青色实际    淡紫手柄    绿色预览",29,soft,520);
  type(1630,H-36,"往返 "+Math.round(ui.rtt||0)+" ms",29,soft,360);
  if(exit)box(22,H-11,(W-44)*ui.exit,7,warn,2);
};

// Intent is shown in the same unscaled frame as the measured wrist. A green
// suggestion is emitted only by the independent probe, never extrapolated here.
window.drawPilotGuide=function(out,p,tri,ball){
  const d=p.desired,g=p.guide;
  if(!d)return;
  const lilac=[.83,.69,1],green=[.51,1,.28];
  const dist=(a,b)=>Math.hypot(...a.map((x,j)=>x-b[j]));
  const mix=(a,b,k)=>a.map((x,j)=>x+k*(b[j]-x));
  function stroke(a,b,c,r=.0015){
    for(let k=0;k<3;k++){
      const v=(u,n)=>u.map((x,j)=>j===k?x+n*r:x);
      tri(out,v(a,1),v(a,-1),v(b,-1),c);
      tri(out,v(a,1),v(b,-1),v(b,1),c);
    }
  }
  function outline(v,R,gap,c){
    const at=(x,y,z)=>v.map((t,k)=>t+x*R[k][0]+y*R[k][1]+z*R[k][2]);
    const h=Math.max(0,gap*.0005)+.002;
    stroke(at(-h,0,-.031),at(h,0,-.031),c);
    for(const s of [-1,1]){
      stroke(at(h*s,0,-.031),at(h*s,0,.008),c);
      stroke(at(h*s,-.012,.008),at(h*s,.012,.008),c);
    }
    stroke(at(0,0,-.031),at(0,0,-.045),c);
  }
  for(let i=0;i<2;i++){
    if(p.activeHands?.[i]===false)continue;
    const a=p.actual[i],b=d.p[i],off=16*(i?31:15);
    const trace=d.r[i].reduce((sum,row,j)=>sum+row.reduce((x,y,k)=>x+y*p.bodies[off+4*k+j],0),0);
    const error=dist(a,b);
    if(error>.008 || trace<1+2*Math.cos(Math.PI/36) || Math.abs(p.gaps[i]-d.gaps[i])>6){
      outline(b,d.r[i],d.gaps[i],lilac);
      const count=Math.min(36,Math.ceil(error/.015));
      for(let j=0;j<count;j++)stroke(mix(a,b,j/count),mix(a,b,(j+.43)/count),lilac,.001);
    }
    if(!g?.mask?.[i])continue;
    const f=g.feasible[i],links=g.links[i];
    stroke(a,f,green,.002);
    ball(out,f,.004,green);
    if(g.kind==="recover"||dist(f,b)>.012){
      outline(f,g.feasibleR[i],p.gaps[i],green);
      for(let j=3;j<links.length;j++)stroke(links[j-1],links[j],green,.00085);
    }
    if(g.kind==="recover"){
      const h=mix(f,a,.45),u=f.map((x,j)=>x-a[j]);
      const k=Math.abs(u[1])>Math.abs(u[2])?2:1;
      for(const s of [-1,1])stroke(f,h.map((x,j)=>j===k?x+s*.005:x),green,.0018);
    }
  }
};
