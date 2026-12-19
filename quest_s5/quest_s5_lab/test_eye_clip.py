"""Synthetic frames, no headset, hardware, user recordings or network services."""
from io import BytesIO
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from PIL import Image

from .eye_clip import EyeClip, SIDE, IDLE_TIMEOUT, MAX_FRAME


def jpeg(color):
    data = BytesIO()
    Image.new("RGB", (SIDE, SIDE), color).save(data, "JPEG")
    return data.getvalue()


class ClipTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.clip = EyeClip(folder.name)
        self.addCleanup(self.clip.finish)
        self.a = jpeg((40,75,108))
        self.b = jpeg((175,91,75))

    def test_first_frame_delay_and_retry(self):
        c = self.clip
        self.assertEqual(c.frame(1, 0, self.a), "recording")
        with patch("time.monotonic", return_value=c.last+3.01):
            c.finish(timeout=3.)
        self.assertEqual(c.stage, "recording")
        for stamp in (0, 1, 0, 160, 160):
            self.assertEqual(c.frame(1, stamp, self.b), "recording")
        c.finish(2)
        self.assertEqual(c.summary(2)["received_frames"], 0)
        self.assertEqual(c.stage, "recording")
        c.finish(1)
        self.assertEqual(c.stage, "partial")
        self.assertEqual(c.summary(1)["received_frames"], 2)

    def test_one_frame_never_announced_as_a_clip(self):
        c = self.clip
        self.assertEqual(c.frame(12, 0, self.a), "recording")
        with patch("time.monotonic", return_value=c.last+IDLE_TIMEOUT+.1):
            c.finish(timeout=IDLE_TIMEOUT)
        self.assertEqual(c.count, 1)
        self.assertEqual(c.summary(12)["span_ms"], 0)
        self.assertEqual(c.stage, "partial")
        self.assertEqual(c.reason, "single_frame")

    def test_gap_cannot_be_padded_into_a_success(self):
        c = self.clip
        c.frame(9, 0, self.a)
        c.frame(9, 19998, self.b)
        c.finish(9)
        self.assertEqual(c.count, 2)
        self.assertEqual(c.stage, "partial")
        self.assertEqual(c.reason, "large_gap")

    def test_invalid_packet_does_not_end_the_movie(self):
        c = self.clip
        c.frame(4, 0, self.a)
        for bad_t,data in ((-1,self.a), (20000,self.a), (20,b"?"), (25,b"x"*(MAX_FRAME+1))):
            with self.assertRaises((ValueError,OSError)):
                c.frame(4, bad_t, data)
        self.assertEqual(c.frame(4, 160, self.b), "recording")
        c.finish(4,client_stats='{"max_gpu_ms":202,"private":"url","failed":-45}')
        self.assertEqual(c.summary()["diagnostics"], {"max_gpu_ms":202})

    def test_full_movie_and_actual_file_verification(self):
        c = self.clip
        for i in range(80):
            c.frame(7, 250*i, self.a if i%2 else self.b)
        c.finish(7)
        self.assertEqual(c.stage, "saved")
        self.assertEqual(c.summary(7)["span_ms"], 19750)
        self.assertEqual(c.summary(7)["received_frames"], 80)
        self.assertEqual(c.count, 238)
        self.assertTrue(c.path.is_file())
        self.assertGreater(c.path.stat().st_size, 1000)
        c.frame(8, 0, self.b)
        with patch.object(c,"_verify",return_value=False):
            c.finish(8)
        self.assertEqual(c.stage,"error")
        self.assertEqual(c.reason,"decode")

    @unittest.skipUnless(shutil.which("node"),"Node.js is optional")
    def test_xr_gpu_worker_watchdogs_and_failed_post(self):
        # XR time advances while ordinary DOM idle callbacks never run.
        source = Path(__file__).with_name("xr_capture.js").read_text(encoding="utf8")
        probe = """
const assert=require("node:assert/strict");
let now=1, sends=0, stats, restored, renderCount=0;
global.performance={now:()=>now};
global.Worker=class{postMessage(){} terminate(){}};
global.document={
  getElementById:()=>null,
  createElement:()=>({
    getContext:()=>({
      putImageData(){},createImageData:n=>({data:new Uint8Array(n*n*4)}),
      canvas:{toDataURL(){return "data:image/jpeg;base64,YWJj"}}
    })
  })
};
const noop=()=>{};
const g=new Proxy({
  FRAMEBUFFER_COMPLETE:1,TIMEOUT_EXPIRED:2,
  createBuffer:()=>({}),createFramebuffer:()=>({}),createRenderbuffer:()=>({}),
  bindFramebuffer:(k,v)=>{restored=v}, checkFramebufferStatus:()=>1,
  clientWaitSync:()=>2,fenceSync:()=>({}),
  activeTexture(){throw Error("texture unit changed")},bindTexture(){throw Error("texture changed")}
},{get:(obj,name)=>obj[name]??noop});
global.fetch=async(path,options)=>{
  if(path==="/eye"){
    if(++sends===1)throw Error("retry");
    return {ok:true,status:200,text:async()=>"recording"};
  }
  stats=JSON.parse(options.headers["X-Eye-Stats"]);
  return {ok:true,json:async()=>({stage:"saved",received_frames:1,span_ms:0})};
};
(async()=>{
 const ui={};
 const end=window.startPilotClip(67,ui);
 const layer={framebuffer:123,getViewport:()=>({width:800,height:600})};
 const draw=eye=>window.capturePilotEye(g,layer,{eye},()=>{renderCount++},{session:67,gripped:true});
 draw("right");
 assert.equal(renderCount,0);
 for(const t of [1,2,205,705,910,1115]){
   now=t;draw("left");await new Promise(resolve=>setImmediate(resolve));
   assert.equal(restored,123);
 }
 await end();
 assert.ok(sends>=3);
 assert.equal(stats.gpu_fallback,1);
 assert.equal(stats.jpeg_fallback,1);
 assert.equal(stats.retries,1);
 assert.ok(ui.video.includes("不完整"));
 assert.equal(window.capturePilotEye,null);
})().catch(e=>{console.error(e);process.exitCode=1});
"""
        subprocess.run([shutil.which("node"),"-"],input=("global.window={};\n"+source+"\n"+probe).encode(),
                       check=True,timeout=15)


if __name__=="__main__":
    unittest.main()
