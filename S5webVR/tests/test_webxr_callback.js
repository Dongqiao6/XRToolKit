'use strict';

// Exercise the app with the WebXR two-argument animation callback and a
// release/repress inside one HTTP send interval. No Quest or robot is needed.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

async function run() {
  let clock = 200;
  let nextFrame, grip = 0;
  const posted = [], elements = new Map(), events = {};
  const canvas2d = {fillRect(){}, drawImage(){}, fillText(){}};
  const gl = new Proxy({}, {get: (_, name) => name === 'getProgramParameter' ? () => true : () => null});
  const ref = {addEventListener(type, handler){events[type] = handler}};
  const session = {
    visibilityState: 'visible',
    renderState: {},
    inputSources: ['left', 'right'].map(handedness => ({
      handedness,
      gripSpace: {},
      gamepad: {get buttons(){return [{value: 0}, {value: grip}]}},
    })),
    updateRenderState(state){this.renderState = state},
    requestReferenceSpace(){return ref},
    addEventListener(type, handler){events[type] = handler},
    requestAnimationFrame(callback){nextFrame = callback},
  };
  const context = vm.createContext({
    performance: {now: () => clock},
    setInterval(){},
    AbortSignal,
    Image: class {
      get complete(){return true}
      get naturalWidth(){return 640}
      async decode(){}
    },
    URL: {createObjectURL(){return 'blob:frame'}, revokeObjectURL(){}},
    navigator: {xr: {async requestSession(){return session}}},
    XRWebGLLayer: class {getViewport(){return {x: 0, y: 0, width: 640, height: 480}}},
    document: {
      getElementById(id){
        if(!elements.has(id))elements.set(id, {removeAttribute(){}, replaceChildren(){}});
        return elements.get(id);
      },
      createElement(){return {getContext(name){return name === '2d' ? canvas2d : gl}}},
    },
    async fetch(url, options){
      if(url === '/api/input')posted.push(JSON.parse(options.body));
      return {
        ok: true,
        async blob(){return {}},
        async json(){
          if(url === '/api/status')return {input: {}, feedback: {}, camera: {fresh: true, age_s: 0}};
          return [];
        },
      };
    },
  });
  const settle = () => new Promise(resolve => setImmediate(resolve));
  vm.runInContext(fs.readFileSync(path.join(__dirname, '../real_web/app.js'), 'utf8'), context);
  await settle();
  await vm.runInContext("start('immersive-vr')", context);
  const frame = {
    getViewerPose(){return {views: [{}]}},
    getPose(){return {transform: {position: {x: 0, y: 0, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}}},
  };
  async function draw(time, value){
    clock = time;
    grip = value;
    assert.equal(typeof nextFrame, 'function');
    const callback = nextFrame;
    nextFrame = null;
    callback(time, frame);
    await settle();
  }
  await draw(200, 0);
  await draw(235, 0);
  await draw(270, .9);
  await draw(282, 0);
  await draw(290, .9);
  await draw(305, .9);
  assert.deepEqual(posted.at(-1).clutch, [1, 1]);
  assert.equal(posted.at(-1).left.grip, .9);
  assert.equal(posted.at(-1).focused, true);
  events.reset();
  assert.equal(posted.at(-1).focused, false);
}

run().catch(error => {console.error(error); process.exitCode = 1});
