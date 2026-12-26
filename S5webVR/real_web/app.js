'use strict';
const $ = id => document.getElementById(id);
let status = null, cameraOk = false, cameraImage = new Image();
let imageLoadedAt = -Infinity, cameraRequest = false;
let recordingRows = [], selectedRecording = '', replayFrames=[], playing=false, playStart=0, playOrigin=0;
const message = s => { $('message').textContent = s; };
const controlLabels={
  waiting_feedback:'等待两臂实测反馈',
  waiting_camera:'等待现场画面',
  input_unavailable:'输入暂停，恢复后双松',
  waiting_release:'请同时松开两侧握把',
  journal_fault:'记录写入异常，已撤销跟随许可',
};
const controlText = s => (s?.feedback?.fresh && controlLabels[s.feedback.data?.control]) || s?.input?.reason || '服务离线';
const api = async (path, options={}) => {
  const response = await fetch(path, {...options, cache:'no-store', signal:AbortSignal.timeout(1000)});
  if (!response.ok) throw Error('HTTP ' + response.status);
  return response;
};
async function poll() {
  try {
    status = await (await api('/api/status')).json();
    const f=status.feedback, c=status.camera;
    const armsReady=f.fresh && f.data?.arms?.left?.valid && f.data?.arms?.right?.valid;
    $('feedback').textContent=armsReady ? JSON.stringify(f.data,null,2) : '双臂反馈未就绪或已超时';
    $('inputState').textContent=controlText(status);
    const r=status.recording; $('recordState').textContent=r?(r.error||r.dropped?'记录异常：丢失 '+r.dropped+' 条，写入失败 '+r.failed+' 次 '+(r.error||''):'记录中（相机采样帧）'):'';
    $('cameraState').textContent=c.fresh ? '实时相机 · 延迟 '+Math.round(c.age_s*1000)+' ms' : '相机未就绪或画面过期：'+(c.error||'无新帧');
    cameraOk=c.fresh;
    if(c.fresh && !cameraRequest){
      cameraRequest=true;
      try {
        const response=await api('/camera.jpg');
        const url=URL.createObjectURL(await response.blob());
        const image=new Image();
        image.src=url;
        try {
          await image.decode();
          imageLoadedAt=performance.now();
          const previous=cameraImage.src;
          cameraImage=image;
          $('camera').src=url;
          if(previous)URL.revokeObjectURL(previous);
        } catch (error) {
          URL.revokeObjectURL(url);
          throw error;
        }
      } finally {
        cameraRequest=false;
      }
    } else if(!c.fresh) {
      $('camera').removeAttribute('src');
    }
  } catch (_) {
    status=null;
    cameraOk=false;
    $('camera').removeAttribute('src');
    $('feedback').textContent='服务连接中断';
  }
}
setInterval(poll,200); poll();
async function listings(){
  try { const values=await (await api('/api/recordings')).json();
    const old=$('recordings').value;
    $('recordings').replaceChildren(...values.reverse().map(v=>{const o=document.createElement('option');o.value=o.textContent=v;return o}));
    if(values.includes(old)) $('recordings').value=old;
  }catch(_){}
}
listings();
$('load').onclick=async()=>{
  const name=$('recordings').value; if(!name)return;
  try {const text=await (await api('/replay/'+encodeURIComponent(name)+'/events.jsonl')).text();
    recordingRows=text.split('\n').filter(Boolean).map(x=>JSON.parse(x)).sort((a,b)=>a.monotonic-b.monotonic);selectedRecording=name;playing=false;$('play').textContent='播放';
    let last=null;replayFrames=recordingRows.map(row=>{if(row.kind==='camera'&&row.data?.file)last=row.data.file;return last});
    $('seek').max=Math.max(0,recordingRows.length-1);$('seek').value=0;showReplay();
  }catch(e){$('replayInfo').textContent='记录读取失败：'+e.message}
};
function showReplay(){
  const i=Number($('seek').value),row=recordingRows[i];if(!row)return;
  $('replayInfo').textContent=`${i+1} / ${recordingRows.length}　${new Date(row.wall_time*1000).toLocaleString()}　${row.kind}`;
  $('event').textContent=JSON.stringify(row,null,2);
  const frame=replayFrames[i];
  const src=frame?'/replay/'+encodeURIComponent(selectedRecording)+'/'+encodeURIComponent(frame):'';
  if($('replayFrame').getAttribute('src')!==src) $('replayFrame').setAttribute('src',src);
}
$('seek').oninput=()=>{playing=false;$('play').textContent='播放';showReplay()};
$('play').onclick=()=>{
 if(!recordingRows.length)return;playing=!playing;$('play').textContent=playing?'暂停':'播放';
 if(playing){let i=Number($('seek').value);if(i>=recordingRows.length-1)i=0;playStart=performance.now();playOrigin=recordingRows[i].monotonic;$('seek').value=i;requestAnimationFrame(replayTick)}
};
function replayTick(t){
 if(!playing)return;const target=playOrigin+(t-playStart)/1000;let i=Number($('seek').value);
 while(i+1<recordingRows.length&&recordingRows[i+1].monotonic<=target)i++;
 $('seek').value=i;showReplay();if(i>=recordingRows.length-1){playing=false;$('play').textContent='播放'}else requestAnimationFrame(replayTick);
}
let live=null, starting=false;
$('vr').onclick=()=>start('immersive-vr'); $('ar').onclick=()=>start('immersive-ar');
async function start(type){
 if(live||starting)return;
 if(!navigator.xr){message('当前浏览器不支持 WebXR；请在 Quest 浏览器通过 USB localhost 打开。');return}
 let session;
 starting=true;
 try{
  session=await navigator.xr.requestSession(type);live=session;
  const canvas=document.createElement('canvas'),gl=canvas.getContext('webgl',{xrCompatible:true,alpha:true});
  if(!gl)throw Error('WebGL 不可用');
  await gl.makeXRCompatible();
  session.updateRenderState({baseLayer:new XRWebGLLayer(session,gl)});
  const ref=await session.requestReferenceSpace('local');
  const vertex=gl.createShader(gl.VERTEX_SHADER);gl.shaderSource(vertex,'attribute vec2 p; varying vec2 uv; void main(){uv=(p+1.0)*0.5;gl_Position=vec4(p,0.0,1.0);}');gl.compileShader(vertex);
  const fragment=gl.createShader(gl.FRAGMENT_SHADER);gl.shaderSource(fragment,'precision mediump float; varying vec2 uv; uniform sampler2D tex; void main(){gl_FragColor=texture2D(tex,vec2(uv.x,1.0-uv.y));}');gl.compileShader(fragment);
  const program=gl.createProgram();gl.attachShader(program,vertex);gl.attachShader(program,fragment);gl.linkProgram(program);gl.useProgram(program);
  if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error('WebXR 画面初始化失败');
  const buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([-1,-1,1,-1,-1,1,1,1]),gl.STATIC_DRAW);
  const position=gl.getAttribLocation(program,'p');gl.enableVertexAttribArray(position);gl.vertexAttribPointer(position,2,gl.FLOAT,false,0,0);
  const texture=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,texture);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE);
  const hud=document.createElement('canvas');hud.width=1200;hud.height=700;const ctx=hud.getContext('2d');
  const uid=Date.now()*1000+Math.floor(Math.random()*1000);
  let seq=0,pending=false,lastSend=-Infinity,interrupted=true;
  const clutch=[0,0],held=[false,false];
  const send=async payload=>{
    const sent=++seq;
    try {
      const response=await fetch('/api/input',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({id:uid,seq:sent,clutch,...payload}),signal:AbortSignal.timeout(160)});
      if(response.status===409){
        const state=await response.json();
        if(state.input?.session!==uid && sent===seq)seq=0;
        interrupted=true;
        message('等待前一会话结束，请双松');
      } else if(!response.ok) {
        throw Error('HTTP '+response.status);
      }
    } catch (_) {
      interrupted=true;
      message('输入连接中断：请双松重新接管');
    }
  };
  function disarm(){
    interrupted=true;
    send({focused:false});
  }
  ref.addEventListener('reset',disarm);
  session.addEventListener('end',()=>{live=null;send({focused:false});message('已退出头显');listings()},{once:true});
  session.addEventListener('visibilitychange',()=>{if(session.visibilityState!=='visible')disarm()});
  function draw(_time,frame){
    if(live!==session)return;
    const viewer=frame.getViewerPose(ref),hands={};
    for(const source of session.inputSources){
      if(!['left','right'].includes(source.handedness)||!source.gripSpace||!source.gamepad||source.gamepad.buttons.length<2||source.hand)continue;
      const pose=frame.getPose(source.gripSpace,ref);if(!pose||pose.emulatedPosition)continue;
      const p=pose.transform.position,q=pose.transform.orientation,b=source.gamepad.buttons;
      const values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w];
      const grip=b[1].value, trigger=b[0].value;
      if(!values.every(Number.isFinite)||![grip,trigger].every(v=>Number.isFinite(v)&&v>=0&&v<=1))continue;
      hands[source.handedness]={pose:values,grip,trigger};
    }
    const now=performance.now();
    const pictureReady=cameraOk&&now-imageLoadedAt<600;
    const focused=!!viewer&&session.visibilityState==='visible'&&pictureReady&&!!hands.left&&!!hands.right;
    if(!focused&&!interrupted)disarm();
    if(focused){
      for(const [i,side] of ['left','right'].entries()){
        const grip=hands[side].grip;
        if(held[i]&&grip<.4){
          clutch[i]++;
          held[i]=false;
        }else if(grip>.6){
          held[i]=true;
        }
      }
    }
    if(!pending&&now-lastSend>=33){
      const payload={focused:focused&&!interrupted,...hands};
      interrupted=!focused;
      lastSend=now;
      pending=true;
      send(payload).finally(()=>{pending=false});
    }
    ctx.fillStyle='#101922';ctx.fillRect(0,0,1200,700);
    if(pictureReady&&cameraImage.complete&&cameraImage.naturalWidth){ctx.drawImage(cameraImage,0,0,960,540)}
    else {ctx.fillStyle='#ffd77b';ctx.font='30px sans-serif';ctx.fillText('相机未就绪或画面过期',100,250)}
    ctx.fillStyle='#e7f3f3';ctx.font='27px sans-serif';ctx.fillText('真实相机　|　'+controlText(status),20,580);
    const arms=status?.feedback?.fresh?status.feedback.data?.arms:null;
    for(const [i,side] of ['left','right'].entries()){
      const arm=arms?.[side],label=i===0?'左臂':'右臂';
      const text=arm?.valid?`${label} ${arm.status} · TCP ${arm.position_mm.map(x=>x.toFixed(1)).join(' / ')} mm`:`${label} 反馈未就绪或超时`;
      ctx.fillText(text,20,620+i*32);
    }
    gl.bindTexture(gl.TEXTURE_2D,texture);gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,hud);
    gl.bindFramebuffer(gl.FRAMEBUFFER,session.renderState.baseLayer.framebuffer);
    if(viewer)for(const view of viewer.views){const v=session.renderState.baseLayer.getViewport(view);gl.viewport(v.x,v.y,v.width,v.height);gl.drawArrays(gl.TRIANGLE_STRIP,0,4)}
    session.requestAnimationFrame(draw);
  }
  session.requestAnimationFrame(draw);message('头显已连接');
 }catch(e){live=null;if(session)session.end().catch(()=>{});message('无法启动头显：'+e.message)}
 finally { starting=false; }
}
