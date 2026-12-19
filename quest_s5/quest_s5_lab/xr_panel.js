// Two projected models share the same live joint matrices as the user's arms.
// A small depth range keeps the auxiliary views inside their panel boundaries.
window.miniPose = function(first) {
  const yaw=first?0:Math.PI+.49, pitch=first?.71:.33;
  const c=Math.cos(yaw),s=Math.sin(yaw),v=Math.cos(pitch),w=Math.sin(pitch);
  const k=first?.201:.151, mid=first?[.225,0,1.235]:[.04,0,.84];
  const rows=[[.023*c*v,.023*s*v,-.023*w],[-k*s,k*c,0],[k*c*w,k*s*w,k*v]];
  const centre=[1.226,first?.621:-.621,1.61];
  const shift=rows.map((r,i)=>centre[i]-r.reduce((a,t,j)=>a+t*mid[j],0));
  return new Float32Array([rows[0][0],rows[1][0],rows[2][0],0,
    rows[0][1],rows[1][1],rows[2][1],0,rows[0][2],rows[1][2],rows[2][2],0,
    ...shift,1]);
};

// The host can pause both arms even when one or both side grips are held.
// Use its accepted input mask for all three views, never raw button pressure.
window.pilotHandState = function(p,i,live,ready=true){
  const tracked=!!(live&&p.control?.[i]?.tracked);
  const active=tracked&&ready&&(p.activeHands?.[i]??p.gripped);
  return {tracked,active,text:!tracked?"未跟踪":active?"跟随":"保持"};
};

window.drawPilotPanel = function(ctx,p,live,ui) {
  const cyan="#68e7ca",fg="#f4f8ff",pale="#b6c7dc",warn="#ffc56b",bg="#0d1c2c";
  const rect=(x,y,w,h,c,r=18)=>{
    ctx.fillStyle=c;ctx.beginPath();ctx.roundRect(x,y,w,h,r);ctx.fill();
  };
  function line(x,y,label,size,color=fg,weight=550,width=1000) {
    ctx.fillStyle=color;ctx.textAlign="left";ctx.textBaseline="middle";
    ctx.font=weight+" "+size+"px system-ui, sans-serif";
    ctx.fillText(label,x,y,width);
  }
  ctx.clearRect(0,0,2048,512);
  if(!ui.compact){
    for(const [x,title] of [[0,"同向全臂"],[1580,"整机姿态"]]){
      rect(x,0,468,512,bg,26);rect(x+12,69,444,429,"#263c50",19);
      rect(x+27,24,9,28,cyan,3);line(x+53,39,title,33,fg,650);
      line(x+342,39,x?"斜前方":"俯视",25,pale);
      for(let i=0;i<7;i++)rect(x+37+i*65,470,3,i===3?16:7,"#587083",1);
    }
  }
  rect(484,0,1080,512,bg,26);
  if(ui.menu!=null&&live&&!ui.exit){
    line(520,43,"选择任务",39,cyan,750);
    line(803,43,"上下拨摇杆　 A 进入　 Y 返回",30,pale);
    for(const [i,opt] of ui.options.entries()){
      const y=98+i*56,sel=i===ui.menu;
      rect(510,y-24,1025,49,sel?"#327266":"#192f43",12);
      line(530,y,(sel?"›  ":"   ")+opt.label+(i>=5?" · 对照":""),29,sel?fg:cyan,650,270);
      line(820,y,opt.help+(opt.paired?"  ·  需双握":""),26,sel?fg:pale,500,690);
    }
    return;
  }
  line(517,48,"S5",46,cyan,800);
  const axis=["share","solo"].includes(p.modeId);
  line(605,48,p.mode+(axis?"   /   "+p.case:""),36,fg,650,axis?429:218);
  if(ui.video)line(axis?1320:835,48,ui.video,26,"#ffc4ae",650,220);
  let saving=p.saveError?"写入失败":p.limited?"已达上限":p.record?"事件记录中":p.allowed?"待记录":"记录关闭";
  rect(1083,38,15,15,p.record?"#ff8177":pale,8);
  line(1110,48,saving,28,p.record?"#ffb1a6":pale,550,182);
  if(!axis||!ui.video)line(1320,48,"受阻 "+p.blocks+"   标记 "+p.marks,28,pale,550,216);
  const controls=p.control||[{},{}];
  for(let i=0;i<2;i++){
    const h=controls[i]||{},x=514+i*522;
    const {tracked:ok,active,text}=pilotHandState(p,i,live);
    rect(x,97,501,112,"#192f43");
    line(x+19,130,(i?"右臂":"左臂")+"  "+text,30,!ok?warn:active?cyan:pale,650,185);
    line(x+240,130,"爪距 "+Math.round(p.gaps[i])+" mm",29,fg,600,217);
    for(const [j,name,value] of [[0,"侧握",h.grip],[1,"扳机",h.trigger]]){
      const dx=x+19+j*234;
      line(dx,176,name,24,pale);rect(dx+65,169,148,13,"#344c5f",7);
      if(ok&&value>0)rect(dx+65,169,Math.max(4,Math.min(value,1)*148),13,j?warn:cyan,6);
    }
  }
  const diag=p.diagnostic||{},task=p.task||{},reason=diag.cause;
  const blocked=!!reason||task.phase==="blocked";
  const lag=p.lag||[0,0],ang=p.twist||[0,0],slow=p.flags?.includes("跟随限步");
  const trail=slow&&(Math.max(...lag)>=12||Math.max(...ang)>=6);
  const t=performance.now();
  if(reason){ui.recent=diag;ui.recentAt=t}
  const recent=!blocked&&ui.recent&&t-ui.recentAt<1150;
  let status=p.info,hint=task.hint||p.rule;
  if(!live){status="连接中断 · 机器人已停";hint="检查连接，再松开两侧 Grip 重握"}
  else if(ui.exit>0){status="继续按住，退出后回到浏览器";hint="松开 B 可取消"}
  else if(blocked){
    status=reason||p.info;
    hint=(p.guide?.kind==="recover"?p.guide.hint:diag.hint)||"向原路退回少许，或松开 Grip 后重新握住";
    if(diag.gap_mm!=null)hint+="　下一步间隙 "+diag.gap_mm.toFixed(1)+" / 需 10 mm";
  }else if(!p.gripped){
    if(p.info.includes("跟踪"))hint="请拿起左右手柄，再松开两侧 Grip";
    else if(task.held)hint="已暂停夹持，先扣紧两侧扳机，再双握";
    else hint=p.independent?"握左控左，握右控右。松开的一侧保持位置、朝向和爪距。":"双手同时侧握才跟随，松开任意一侧即全停。";
  }else if(axis){
    status=p.info==="双臂分担"?"一侧到限，另一侧正在补位":"只跟左右移动";
    hint=p.modeId==="solo"?"前后、高度和朝向固定，左右臂各自停在边界":"前后、高度和朝向固定，中点最多挪动 50 mm";
  }else if(task.phase){
    if(task.phase==="done")hint="松开侧握，B 重试或 Y 选择其他任务";
    else if(task.phase==="align")hint="双手下移约 4 cm，两个青点对准橙色把手";
    else if(task.phase==="ready")hint="手腕朝向固定　·　两扳机扣到底并保持";
    else if(task.contacts)hint="左爪 "+(task.contacts[0]&&task.contacts[1]?"已夹":"未夹")+"　右爪 "+(task.contacts[2]&&task.contacts[3]?"已夹":"未夹")+"　箱底"+(task.supported?"接触台面":"已离台");
  }else if(task.hint){
    status=task.hint;hint=p.rule;
  }else if(!trail){
    status=p.independent&&p.activeHands?.includes(false)
      ?(p.activeHands?.[0]?"左臂跟随　右臂保持":"左臂保持　右臂跟随"):"双臂跟手";
    hint="青色实际 · 淡紫手柄 · 绿色预览　"+(p.independent?"松开哪侧就停哪侧":"松开任一侧即全停");
  }
  if(live&&!ui.exit&&!blocked&&p.gripped){
    if(trail){
      const detail=Math.max(...lag)>6?"还差 "+lag[0]+" / "+lag[1]+" mm":"转腕还差 "+ang[0]+" / "+ang[1]+"°";
      if(p.modeId==="free"){
        status="正在追赶　左右"+detail;hint="稍停让机械臂跟上，松开 Grip 可立即停止追赶";
      }else hint="正在追赶　左右"+detail+"，请稍慢";
    }else if(recent)hint="刚才 · "+ui.recent.cause+"　"+ui.recent.hint;
  }
  line(520,255,status,39,!live||blocked||ui.exit||trail?warn:cyan,700,775);
  const dist=Math.hypot(...p.actual[0].map((q,i)=>q-p.actual[1][i]));
  line(1315,255,"间距 "+Math.round(1000*dist)+" mm",29,pale,520,213);
  line(521,311,hint,30,pale,500,985);
  rect(514,352,1020,2,"#344c5f",1);
  const buttons=[["X","切视图"],["Y","选任务"],["A","标记"],["B",axis?"换起点":"复位"]];
  buttons.forEach(([key,name],i)=>{
    const x=519+174*i,h=controls[i>>1];
    const pressed=i%2?h?.two:h?.one;
    rect(x,377,45,45,pressed?cyan:"#365169",23);line(x+12,400,key,27,pressed?bg:fg,700);
    line(x+54,400,name,26,fg,560);
  });
  rect(1219,371,315,66,"#562e34",16);
  line(1242,404,"长按 B  1 秒退出",31,"#ffd8d0",690,272);
  if(ui.exit>0)rect(1230,427,290*ui.exit,7,"#ffac84",3);
  line(520,465,(p.independent?"独立侧握":"需双握")+"  ·  扳机越紧爪距越小  ·  双手松开再退出",26,pale,500,780);
  line(1343,465,"往返 "+Math.round(ui.rtt||0)+" ms",24,pale,520,185);
};

// Small operators' aids in robot coordinates. The box follows MuJoCo contact state.
window.drawPilotTask = function(out,task,tri,ball){
  if(!task)return;
  const yellow=[1,.72,.22],green=[.2,.92,.72],blue=[.21,.55,.83];
  function cuboid(p,d,color){
    const corners=Array.from({length:8},(_,i)=>p.map((v,j)=>v+(i&(1<<j)?.5:-.5)*d[j]));
    [[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]].forEach(([a,b,c,f],i)=>{
      const col=color.map(v=>v*[.45,1,.64,.76,.88,.56][i]);
      tri(out,corners[a],corners[b],corners[c],col);
      tri(out,corners[a],corners[c],corners[f],col);
    });
  }
  function ring(p,r,color){
    for(const i of [0,1]){
      for(let j=0;j<36;j++){
        const v=Array.from(p);
        v[1]+=r*Math.cos(Math.PI*j/18);v[i?0:2]+=r*Math.sin(Math.PI*j/18);
        ball(out,v,.00195,color);
      }
    }
  }
  if(task.kind==="turn"){
    task.points.forEach((p,i)=>{
      const radial=(a,r)=>[p[0],p[1]+(i?-1:1)*r*Math.sin(a*Math.PI/180),p[2]+r*Math.cos(a*Math.PI/180)];
      for(let a=-45;a<=45;a+=3)ball(out,radial(a,.072),.0027,[.45,.62,.73]);
      for(let r=.052;r<=.086;r+=.004)ball(out,radial(20,r),.004,task.ok?.[i]?green:yellow);
      for(let r=0;r<=.068;r+=.004)ball(out,radial(task.angles[i],r),.0045,green);
      ball(out,p,.009,blue);
    });return;
  }
  if(task.kind==="gauge"){
    task.points.forEach((p,i)=>{
      const col=task.ok?.[i]?green:yellow;
      cuboid(p,[.052,task.widths[i]/1000,.023],col);
      const post=p[2]-.0115-.84;
      cuboid([p[0],p[1],.84+post/2],[.022,.022,post],blue);
      ring(p,.018,task.errors_mm?.[i]<=18?green:yellow);
    });return;
  }
  if(task.points){
    task.points.forEach((p,i)=>ring(p,.018,task.done||task.errors_mm?.[i]<=18?green:yellow));
    return;
  }
  const [x,y,z]=task.center,[u,v,w]=task.goal,[dx,dy,dz]=task.size;
  cuboid(task.center,task.size,task.done?green:blue);
  for(const sign of [-1,1]){
    cuboid([u+sign*dx/2,v,w-dz/2],[.008,dy+.008,.004],green);
    cuboid([u,v+sign*dy/2,w-dz/2],[dx,.008,.004],green);
    cuboid([x+sign*(dx/2-.007),y,z+dz/2],[.014,dy,.012],[.54,.79,.98]);
    cuboid([u+sign*dx/2,v,w+dz/2],[.006,dy,.004],green);
    cuboid([u,v+sign*dy/2,w+dz/2],[dx,.006,.004],green);
  }
  for(const p of task.handles){
    cuboid(p,[.114,.026,.022],task.held?green:yellow);
    for(const sign of [-1,1])cuboid([p[0]+sign*.049,p[1],p[2]-.021],[.015,.022,.046],blue);
    if(!task.held&&!task.done)ring(p,.016,yellow);
  }
};
