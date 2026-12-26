"use strict";
// Best-effort, low-rate virtual left-eye preview. Never queues frames.
window.startPilotMirror=function(session, gl, layer, uid){
  const size=320, canvas=document.createElement('canvas');
  canvas.width=canvas.height=size;
  const ctx=canvas.getContext('2d'), pixels=new Uint8Array(size*size*4);
  const framebuffer=gl.createFramebuffer(), color=gl.createRenderbuffer(), depth=gl.createRenderbuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER,framebuffer);
  gl.bindRenderbuffer(gl.RENDERBUFFER,color);
  gl.renderbufferStorage(gl.RENDERBUFFER,gl.RGBA8,size,size);
  gl.framebufferRenderbuffer(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.RENDERBUFFER,color);
  gl.bindRenderbuffer(gl.RENDERBUFFER,depth);
  gl.renderbufferStorage(gl.RENDERBUFFER,gl.DEPTH_COMPONENT16,size,size);
  gl.framebufferRenderbuffer(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.RENDERBUFFER,depth);
  const ok=gl.checkFramebufferStatus(gl.FRAMEBUFFER)===gl.FRAMEBUFFER_COMPLETE;
  gl.bindFramebuffer(gl.FRAMEBUFFER,layer.framebuffer);
  let last=0,busy=false,closed=false;
  session.addEventListener('end',()=>{
    closed=true;gl.deleteRenderbuffer(color);gl.deleteRenderbuffer(depth);gl.deleteFramebuffer(framebuffer);
  },{once:true});
  return function(eye,renderEye){
    const now=performance.now();
    if(!ok||closed||busy||!eye||now-last<500)return;
    last=now;busy=true;
    try{
      gl.bindFramebuffer(gl.FRAMEBUFFER,framebuffer);
      gl.clearColor(.075,.12,.18,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
      renderEye(eye,{x:0,y:0,width:size,height:size});
      gl.readPixels(0,0,size,size,gl.RGBA,gl.UNSIGNED_BYTE,pixels);
      const img=ctx.createImageData(size,size);
      for(let y=0;y<size;y++)img.data.set(pixels.subarray(y*size*4,(y+1)*size*4),(size-y-1)*size*4);
      ctx.putImageData(img,0,0);
      canvas.toBlob(blob=>{
        if(!blob||closed){busy=false;return}
        fetch('/mirror',{method:'POST',body:blob,headers:{'X-Session':String(uid),'Content-Type':'image/jpeg'},
          signal:AbortSignal.timeout(1200)}).catch(()=>{}).finally(()=>{busy=false});
      },'image/jpeg',.65);
    }catch(_){busy=false}
    finally{gl.bindFramebuffer(gl.FRAMEBUFFER,layer.framebuffer)}
  };
};
