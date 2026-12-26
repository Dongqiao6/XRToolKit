// Physical scale throughout. The same initial yaw drives both the model
// transform and the inverse transform of controller positions and rotations.
// Shoulder pivots are 10.8 cm behind and 18.6 cm below the entry eye.
// This viewer anchor is independent of the physical camera extrinsics.
window.baseFrame=function(m, eye=[.078,0,1.49]){
  const yaw=Math.hypot(m[8],m[10])>.15?Math.atan2(m[8],m[10]):Math.atan2(-m[2],m[0]);
  const c=Math.cos(yaw), s=Math.sin(yaw);
  const [x,y,z]=eye;
  // MuJoCo (forward, left, up) -> WebXR (right, up, backward).
  return {align:[Math.sin(-yaw/2),Math.cos(-yaw/2)],
    model:new Float32Array([-s,0,-c,0, -c,0,s,0, 0,1,0,0,
       m[12]+s*x+c*y, m[13]-z, m[14]+c*x-s*y, 1])};
};

window.startArms=async function(session,canvas,ar){
  const gl=canvas.getContext("webgl2",{xrCompatible:true,alpha:ar,depth:true,antialias:true});
  if(!gl)throw new Error("请启用 WebGL 2");
  if(gl.makeXRCompatible)await gl.makeXRCompatible();
  const layer=new XRWebGLLayer(session,gl,{alpha:ar,depth:true,antialias:true,framebufferScaleFactor:.9});
  session.updateRenderState({baseLayer:layer,depthNear:.028,depthFar:8});
  let mirror=()=>{};
  try{mirror=window.startPilotMirror?.(session,gl,layer,window.pilotUI.uid)||mirror}catch(_){}
  const program=gl.createProgram();
  function compile(type,code){
    const shader=gl.createShader(type);
    gl.shaderSource(shader,code);
    gl.compileShader(shader);
    if(!gl.getShaderParameter(shader,gl.COMPILE_STATUS))throw new Error(gl.getShaderInfoLog(shader));
    gl.attachShader(program,shader);gl.deleteShader(shader);
  }
  compile(gl.VERTEX_SHADER,`#version 300 es
  layout(location=0) in float indexBody;
  layout(location=1) in vec3 position;
  layout(location=2) in vec3 norm;
  layout(location=3) in vec3 colour;
  uniform mat4 projection,view,base,body[32];
  uniform uint warned;
  uniform int inset;
  uniform mat4 preview;
  out vec3 rgb;
  out vec2 uv;
  flat out int label;
  void main(){
    vec4 p=vec4(position,1.);
    label=0;
    uv=vec2(0.);
    rgb=colour;
    if(indexBody>=0.){
      int link=int(indexBody)-44;
      mat4 t=body[link];
      p=t*p;
      vec3 n=normalize(mat3(t)*norm);
      float sun=max(0.,dot(n,normalize(vec3(-0.4,-0.5,1.))));
      float fill=max(0.,dot(n,normalize(vec3(0.3,1.,0.2))));
      bool limited=(warned & (1u<<uint(link)))!=0u;
      vec3 paint=limited?vec3(1.,.43,.035):colour;
      rgb=paint*(.56+.48*sun+.17*fill)+vec3(.08)*pow(sun,18.);
    }else if(indexBody < -3.5){label=3;}
    else if(indexBody < -2.5){label=2;uv=norm.xy;}
    else if(indexBody < -1.5){label=1;uv=norm.xy;}
    if(inset>0){
      if(inset==1 && indexBody<0.){gl_Position=vec4(2.,2.,2.,1.);return;}
      p=preview*p;
    }
    // Keep the shrunk views and their panel aligned above the work surface.
    if(inset>0 || (label==1 && indexBody > -1.9))p.xyz+=vec3(.10,0.,-.435);
    gl_Position=projection*view*base*p;
    gl_PointSize=clamp(9./max(.32,gl_Position.w),3.,16.);
  }`);
  compile(gl.FRAGMENT_SHADER,`#version 300 es
  precision highp float;
  in vec3 rgb;
  in vec2 uv;
  flat in int label;
  uniform sampler2D hud,cameras;
  out vec4 fragment;
  void main(){
    if(label==1){
      vec4 v=texture(hud,uv);
      if(v.a<.1)discard;
      fragment=v;
    }else if(label==2)fragment=texture(cameras,uv);
    else{
      if(label==3 && distance(gl_PointCoord,vec2(.5))>.5)discard;
      fragment=vec4(rgb,1.);
    }
  }`);
  gl.linkProgram(program);
  if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw new Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  const loc=name=>gl.getUniformLocation(program,name);
  const proj=loc("projection"),view=loc("view"),base=loc("base"),body=loc("body[0]");
  function geometry(){
    const vao=gl.createVertexArray(),buf=gl.createBuffer();
    gl.bindVertexArray(vao);gl.bindBuffer(gl.ARRAY_BUFFER,buf);
    [0,1,4,7].forEach((offset,i)=>{
      gl.enableVertexAttribArray(i);
      gl.vertexAttribPointer(i,i===0?1:3,gl.FLOAT,false,40,offset*4);
    });
    return {count:0,load(data,usage=gl.STATIC_DRAW){
      gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.bufferData(gl.ARRAY_BUFFER,data,usage);
      this.count=data.length/10;
    },draw(mode=gl.TRIANGLES,first=0,n=this.count-first){
      if(n<=0)return;
      gl.bindVertexArray(vao);gl.drawArrays(mode,first,n);
    },remove(){gl.deleteBuffer(buf);gl.deleteVertexArray(vao)}};
  }
  const inset=loc("inset"),preview=loc("preview"),leftView=miniPose(true),rightView=miniPose(false);
  const arms=geometry(),stage=geometry(),tips=geometry(),mini=geometry(),guides=geometry();
  const [mesh,reduced,init]=await Promise.all([
    fetch("/arms.bin?v=4").then(r=>{if(!r.ok)throw new Error("模型下载失败");return r.arrayBuffer()}),
    fetch("/mini.bin?v=3").then(r=>{if(!r.ok)throw new Error("缩略模型下载失败");return r.arrayBuffer()}),
    fetch("/pose").then(r=>r.json())
  ]);
  if(!mesh.byteLength||mesh.byteLength%120)throw new Error("模型格式错误");
  arms.load(new Float32Array(mesh));
  mini.load(new Float32Array(reduced));
  const cloud=geometry(),deck=geometry(),banner=geometry();
  const grid=[],header=[],z=.84; // top of the MuJoCo support plane
  const mint=[.10,.93,.82],deep=[.12,.24,.31];
  function tri(arr,p,q,r,col){for(const a of [p,q,r])arr.push(-1,...a,0,0,0,...col)}
  function rect(arr,x,y,w,h,z,col){
    const a=[x,y,z],b=[x+w,y,z],c=[x+w,y+h,z],d=[x,y+h,z];
    tri(arr,a,b,c,col);tri(arr,a,c,d,col);
  }
  if(!ar)rect(grid,.15,-.55,.70,1.1,z-.001,[.085,.14,.19]);
  for(let i=0;i<=22;i++){
    const width=i%2===0?.0018:.00085,col=i%2===0?[.27,.48,.55]:[.19,.33,.39];
    rect(grid,.15,-.55+i*.05,.70,width,z,col);
    if(i<=14)rect(grid,.15+i*.05,-.55,width,1.1,z,col);
  }
  // Center line with forward arrow, and tick marks at 10 cm.
  rect(grid,.22,-.0018,.55,.0036,z+.001,mint);
  tri(grid,[.805,0,z+.001],[.75,.02,z+.001],[.75,-.02,z+.001],mint);
  const a=[1.285,.84,1.844],b=[1.285,-.84,1.844],c=[1.285,-.84,1.424],d=[1.285,.84,1.424];
  for(const [p,u,v] of [[a,0,0],[b,1,0],[c,1,1],[a,0,0],[c,1,1],[d,0,1]])
    header.push(-1.75,...p,u,v,0,1,1,1);
  stage.load(new Float32Array(grid));
  banner.load(new Float32Array(header));
  function ball(arr,p,r,col){
    const [x,y,z]=p;
    const ring=i=>[x+r*Math.cos(i*Math.PI/6),y+r*Math.sin(i*Math.PI/6),z];
    for(let i=0;i<12;i++){
      tri(arr,ring(i),ring(i+1),[x,y,z+r],col);
      tri(arr,ring(i),ring(i+1),[x,y,z-r],col);
    }
  }
  function jawGuide(arr,i,p){
    // The first axis of the TCP transform points along the finger rail.
    // Both strokes move with the measured aperture, not the raw trigger.
    const offset=16*((i?75:59)-44), halfGap=data.gaps[i]*.0005;
    const at=(x,y)=>p.map((v,k)=>v+x*data.bodies[offset+k]+y*data.bodies[offset+4+k]);
    for(const side of [-1,1]){
      const a=side*halfGap,b=side*(halfGap+.005);
      const q=at(a,-.015),r=at(b,-.015),s=at(b,.015),t=at(a,.015);
      tri(arr,q,r,s,mint);tri(arr,q,s,t,mint);
    }
    ball(arr,p,.008,mint);
  }
  const label=document.createElement("canvas");label.width=2048;label.height=512;
  const ctx=label.getContext("2d");
  const tex=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,tex);
  for(const p of [gl.TEXTURE_MAG_FILTER,gl.TEXTURE_MIN_FILTER])gl.texParameteri(gl.TEXTURE_2D,p,gl.LINEAR);
  gl.uniform1i(loc("hud"),0);
  const ui=window.pilotUI;
  gl.uniform1i(loc("cameras"),1);
  const sensors=pilotSensors(gl,ui,cloud);
  let screen=null,layout="",ready=false,previous=null;
  let panelAt=-Infinity,lastTime=-Infinity,data,origin=null,dirty=false;
  function update(packet){
    if(!packet||packet.bodies?.length!==512)return;
    lastTime=performance.now();
    // Keep a verified retreat legible between probes only while neither
    // the body nor the blocking condition nor the hand request has changed.
    const block=packet.diagnostic?.cause;
    if(previous && !packet.guide && block && packet.view!=="cameras" &&
       lastTime-previous.time<110 && previous.block===block && packet.desired &&
       packet.minCamera===previous.epoch && packet.session===previous.uid &&
       String(packet.activeHands)===previous.hands &&
       packet.bodies.every((x,i)=>x===previous.bodies[i]) &&
       packet.gaps.every((x,i)=>x===previous.gaps[i]) &&
       JSON.stringify(packet.desired)===previous.request){
      packet.guide=previous.guide;
    }else previous=packet.guide?.kind==="recover"?
      {time:lastTime,block,epoch:packet.minCamera,uid:packet.session,guide:packet.guide,hands:String(packet.activeHands),
       bodies:packet.bodies,gaps:packet.gaps,request:JSON.stringify(packet.desired)}:null;
    data=packet;dirty=true;
  }
  update(init);
  function sensorReady(){
    const ok=sensors.update(data);
    return ui.view==="model" || (ok && data.view===ui.view && data.session===ui.uid && data.tilt===ui.tilt);
  }
  sensorReady();
  function decorate(live){
    if(performance.now()-panelAt<100)return;
    panelAt=performance.now();
    if(screen)drawCameraPanel(ctx,screen,data,live,ui,ready);
    else drawPilotPanel(ctx,data,live,ui);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D,tex);
    gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,label);
  }
  const warned=loc("warned");
  function renderEye(eye,port){
    gl.viewport(port.x,port.y,port.width,port.height);
    gl.uniformMatrix4fv(proj,false,eye.projectionMatrix);
    gl.uniformMatrix4fv(view,false,eye.transform.inverse.matrix);
    gl.uniform1i(inset,0);
    if(ui.view!=="cameras"){
      arms.draw();
      if(ui.view==="model")stage.draw();
      else if(ready)cloud.draw(gl.POINTS);
      tips.draw();
    }
    if(screen){
      gl.depthMask(false);
      if(ready)deck.draw(gl.TRIANGLES,6);
      deck.draw(gl.TRIANGLES,0,6);
      gl.depthMask(true);
    }else banner.draw();
    if(!screen&&!ui.compact){
      gl.uniform1i(inset,1);gl.uniformMatrix4fv(preview,false,leftView);mini.draw();
      gl.uniform1i(inset,2);gl.uniformMatrix4fv(preview,false,rightView);mini.draw();
    }
    // Draw only the aiming reticle through occluding links. Solid geometry,
    // targets and ground projections retain binocular depth testing.
    gl.uniform1i(inset,0);
    if(ui.view!=="cameras"){
      gl.disable(gl.DEPTH_TEST);guides.draw();gl.enable(gl.DEPTH_TEST);
    }
  }
  function draw(frame,ref){
    const pose=frame.getViewerPose(ref);
    if(!pose||!data)return false;
    if(!origin){
      origin=baseFrame(pose.transform.matrix);
      draw.align=origin.align;
      gl.uniformMatrix4fv(base,false,origin.model);
    }
    const live=performance.now()-lastTime<350;
    const next=ui.menu!=null?"menu":ui.view;
    const ok=sensorReady();
    draw.waitCamera=live&&!ok;
    if(ready!==ok){panelAt=-Infinity;ready=ok;dirty=true}
    if(layout!==next){
      layout=next;panelAt=-Infinity;dirty=true;
      ui.compact=layout==="menu";
      screen=["fusion","cameras"].includes(layout)?pilotScreen(layout):null;
      if(screen)deck.load(screen.vertices);
      label.height=screen?screen.H:512;
    }
    if(dirty){
      gl.uniformMatrix4fv(body,false,new Float32Array(data.bodies));
      let mask=0;
      for(const id of data.diagnostic?.bodies||[]){
        if(Number.isInteger(id)&&id>=44&&id<76)mask|=1<<(id-44);
      }
      gl.uniform1ui(warned,mask>>>0);
      const markers=[],reticles=[];
      if(ui.view==="model"&&data.view==="model")drawPilotTask(markers,data.task,tri,ball);
      for(let i=0;i<2;i++){
        const p=data.actual[i];
        jawGuide(reticles,i,p);
        if(ui.view!=="model")continue;
        ball(markers,[p[0],p[1],z+.003],.013,deep);
        ball(markers,[p[0],p[1],z+.007],.009,mint);
        for(let h=z+.02;h<p[2]-.01;h+=.025)ball(markers,[p[0],p[1],h],.0018,mint);
      }
      if(ready&&ui.view!=="cameras"&&data.view===ui.view)drawPilotGuide(reticles,data,tri,ball);
      tips.load(new Float32Array(markers),gl.DYNAMIC_DRAW);
      guides.load(new Float32Array(reticles),gl.DYNAMIC_DRAW);
      dirty=false;
    }
    decorate(live);
    gl.bindFramebuffer(gl.FRAMEBUFFER,layer.framebuffer);
    gl.enable(gl.DEPTH_TEST);
    if(ar)gl.clearColor(0,0,0,0);else gl.clearColor(.10,.15,.21,1);
    gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    for(const eye of pose.views){
      const port=layer.getViewport(eye);
      if(port)renderEye(eye,port);
    }
    const left=pose.views.find(v=>v.eye==="left")||pose.views[0];
    if(left&&live&&data.session===ui.uid&&data.mirror)mirror(left,renderEye);
    if(left&&live&&ready&&data.session===ui.uid)window.capturePilotEye?.(gl,layer,left,renderEye,data);
    return live&&ready;
  }
  draw.update=update;
  draw.sensorReady=sensorReady;
  draw.recenter=()=>{origin=null;draw.align=null};
  session.addEventListener("end",()=>{
    sensors.close();cloud.remove();banner.remove();deck.remove();
    arms.remove();stage.remove();tips.remove();mini.remove();guides.remove();gl.deleteTexture(tex);gl.deleteProgram(program);
  },{once:true});
  return draw;
};
