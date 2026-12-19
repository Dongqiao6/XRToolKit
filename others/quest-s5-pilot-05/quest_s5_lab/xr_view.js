// One panel, fixed in the room for AR. No viewer poses leave the browser.
window.startView = async function (session, canvas, passthrough=false) {
  const gl = canvas.getContext("webgl", {
    xrCompatible: true, alpha: passthrough, depth: false, antialias: false
  });
  if (!gl) throw new Error("无法创建 WebGL 画面");
  if (gl.makeXRCompatible) await gl.makeXRCompatible();
  const layer = new XRWebGLLayer(session, gl, {
    alpha: passthrough, depth: false, stencil: false, antialias: false
  });
  session.updateRenderState({baseLayer: layer});

  const program = gl.createProgram();
  function shader(type, code) {
    const s = gl.createShader(type);
    gl.shaderSource(s, code);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
      throw new Error(gl.getShaderInfoLog(s) || "着色器编译失败");
    }
    gl.attachShader(program, s);
    gl.deleteShader(s);
  }
  shader(gl.VERTEX_SHADER, `
    attribute vec2 corner;
    uniform mat4 projection, eye, head;
    varying vec2 uv;
    void main() {
      uv = vec2(0.5) + corner * vec2(0.5, -0.5);
      gl_Position = projection * eye * head * vec4(corner * vec2(1.1, 0.684), -1.6, 1.0);
    }`);
  shader(gl.FRAGMENT_SHADER, `
    precision mediump float;
    uniform sampler2D image;
    varying vec2 uv;
    void main() { gl_FragColor = texture2D(image, uv); }`);
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
    throw new Error(gl.getProgramInfoLog(program) || "显示程序载入失败");
  }
  gl.useProgram(program);
  const projection = gl.getUniformLocation(program, "projection");
  const eye = gl.getUniformLocation(program, "eye");
  const head = gl.getUniformLocation(program, "head");
  let place = null;
  function panel(pose) {
    const m = pose.transform.matrix;
    if (!passthrough) return m;
    if (!place) {
      const yaw = Math.atan2(m[8],m[10]);
      const c = Math.cos(yaw), s = Math.sin(yaw);
      // Panel is 2 m forward at the initial eye height. Head motion can
      // reveal the real room beside or below it without moving the panel.
      place = new Float32Array([c,0,-s,0, 0,1,0,0, s,0,c,0,
                                m[12]-.4*s,m[13],m[14]-.4*c,1]);
    }
    return place;
  }
  const corner = gl.getAttribLocation(program, "corner");
  const vertices = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, vertices);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1,-1, 1,-1, -1,1, 1,1]), gl.STATIC_DRAW);
  gl.enableVertexAttribArray(corner);
  gl.vertexAttribPointer(corner, 2, gl.FLOAT, false, 0, 0);
  gl.uniform1i(gl.getUniformLocation(program, "image"), 0);
  function texture() {
    const tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, tex);
    for (const key of [gl.TEXTURE_WRAP_S, gl.TEXTURE_WRAP_T]) {
      gl.texParameteri(gl.TEXTURE_2D, key, gl.CLAMP_TO_EDGE);
    }
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    return tex;
  }
  const video = texture(), waiting = texture();
  const message = document.createElement("canvas");
  message.width = 1100;
  message.height = 684;
  const ctx = message.getContext("2d");
  ctx.fillStyle = "#182632";
  ctx.fillRect(0, 0, 1100, 684);
  ctx.textAlign = "center";
  ctx.fillStyle = "#62e3d0";
  ctx.font = "bold 44px sans-serif";
  ctx.fillText("等待电脑仿真画面", 550, 320);
  ctx.fillStyle = "#d7e1ea";
  ctx.font = "28px sans-serif";
  ctx.fillText("请松开两个 Grip，检查 USB 连接", 550, 390);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, message);

  let ended = false, timer, request, received = -Infinity;
  const annotated = document.createElement("canvas");
  annotated.width=1100;
  annotated.height=684;
  const status=annotated.getContext("2d");
  async function poll() {
    if (ended) return;
    const start = performance.now();
    request = new AbortController();
    const timeout = setTimeout(() => request.abort(), 1200);
    let frame, delay = 33;
    try {
      const response = await fetch("/frame.jpg", {cache: "no-store", signal: request.signal});
      if (!response.ok) throw new Error("JPEG unavailable");
      frame = await createImageBitmap(await response.blob());
      if (ended || request.signal.aborted) return;
      gl.bindTexture(gl.TEXTURE_2D, video);
      if (window.handHint && window.handHint.includes("—")) {
        status.drawImage(frame,0,0);
        status.fillStyle="#101822";
        status.fillRect(795,400,260,130);
        status.fillStyle="#ffcc85";
        status.font="bold 26px sans-serif";
        status.fillText(window.handHint,810,448);
        status.font="18px sans-serif";
        status.fillText("拿起两只手柄，轻按食指扳机",804,493);
        gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,annotated);
      } else {
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, frame);
      }
      received = performance.now();
    } catch (_) {
      // A missed fetch leaves the previous good texture intact.
      delay = 125;
    } finally {
      clearTimeout(timeout);
      if (frame) frame.close();
      if (!ended) timer = setTimeout(poll, Math.max(0, start + delay - performance.now()));
    }
  }
  session.addEventListener("end", () => {
    ended = true;
    clearTimeout(timer);
    if (request) request.abort();
    gl.deleteTexture(video);
    gl.deleteTexture(waiting);
    gl.deleteBuffer(vertices);
    gl.deleteProgram(program);
  }, {once: true});
  poll();

  return function draw(frame, refSpace) {
    if (ended) return false;
    if (gl.isContextLost()) throw new Error("显示上下文丢失，请重新进入");
    const pose = frame.getViewerPose(refSpace);
    if (!pose) return false;
    const fresh = performance.now() - received < 800;
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    if (passthrough) gl.clearColor(0, 0, 0, 0);
    else gl.clearColor(0.035, 0.065, 0.09, 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.bindTexture(gl.TEXTURE_2D, fresh ? video : waiting);
    gl.uniformMatrix4fv(head, false, panel(pose));
    for (const view of pose.views) {
      const v = layer.getViewport(view);
      if (!v) continue;
      gl.viewport(v.x, v.y, v.width, v.height);
      gl.uniformMatrix4fv(projection, false, view.projectionMatrix);
      gl.uniformMatrix4fv(eye, false, view.transform.inverse.matrix);
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    }
    return fresh;
  };
};
