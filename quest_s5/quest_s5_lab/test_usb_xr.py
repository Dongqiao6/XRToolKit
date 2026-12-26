"""Synthetic loopback tests. Does not open any USB devices."""
import json
import threading
import time
import unittest
import urllib.request
from urllib.error import HTTPError
from .connect_usb import headsets
from .usb_xr import Handler, Monitor, Session, ThreadingHTTPServer
from .pilot import sample, np


class UsbPilot(unittest.TestCase):
    def test_monitor_mirror_accepts_only_current_session(self):
        m = Monitor()
        m.receive(dict(id=9, seq=1))
        with ThreadingHTTPServer(('127.0.0.1', 0), Handler) as server:
            server.monitor = m
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            url = f'http://127.0.0.1:{server.server_port}'
            try:
                with urllib.request.urlopen(url + '/monitor') as response:
                    self.assertIn(b'mirror', response.read())
                data = b'\xff\xd8\xff\xd9'
                def upload(uid):
                    return urllib.request.Request(url + '/mirror', data,
                        headers={'Origin': url, 'Content-Type': 'image/jpeg', 'X-Session': str(uid)})
                with self.assertRaises(HTTPError):
                    urllib.request.urlopen(upload(8))
                with urllib.request.urlopen(upload(9)) as response:
                    self.assertEqual(response.status, 200)
                with urllib.request.urlopen(url + '/mirror.jpg') as response:
                    self.assertEqual(response.read(), data)
            finally:
                server.shutdown()
                worker.join(2)

    def test_pick_headset(self):
        rows = ["abc unauthorized", "deviceX device model:Android", "usb001 device model:Quest_3"]
        self.assertEqual(headsets("\n".join(rows[:2])), [])
        self.assertEqual(headsets("\n".join(rows)), ["usb001"])

    def test_both_hands_session(self):
        m, session = Monitor(), Session()
        with ThreadingHTTPServer(("127.0.0.1",0),Handler) as s:
            s.monitor=m
            worker=threading.Thread(target=s.serve_forever,daemon=True)
            worker.start()
            url=f"http://127.0.0.1:{s.server_port}"
            def post(raw, origin=url):
                req=urllib.request.Request(url+"/input",json.dumps(raw).encode(),
                    headers={"Origin":origin,"Content-Type":"application/json"})
                with urllib.request.urlopen(req,timeout=2) as f:
                    self.assertEqual(f.read(),b"ok")
                session.update(m,time.monotonic())
            try:
                for path in ("/","/xr_view.js","/xr_arms.js","/xr_input.js","/xr_panel.js",
                             "/xr_vision.js","/xr_capture.js","/xr_mirror.js","/status"):
                    with urllib.request.urlopen(url+path,timeout=2) as f:
                        self.assertTrue(f.read())
                with urllib.request.urlopen(url+"/sensors",timeout=2) as f:
                    self.assertEqual(f.status,204)
                with self.assertRaises(HTTPError):
                    post(sample(),"https://example.com")
                post(sample(grip=False))
                post(sample())
                p0=session.tr.sim.p.copy()
                post(sample(-.198,.198))
                self.assertEqual(session.moves,[1,1])
                self.assertTrue(session.engaged)
                self.assertGreater(np.linalg.norm(session.tr.sim.p-p0),.002)
                session.publish(m)
                frame=json.loads(m.pose)
                matrices=np.asarray(frame["bodies"]).reshape(32,4,4).transpose(0,2,1)
                np.testing.assert_allclose(matrices[[59-44,75-44],:3,3],
                                           session.tr.sim.p, atol=1e-6)
                np.testing.assert_allclose(matrices[[59-44,75-44],:3,:3],
                                           session.tr.sim.r, atol=1e-6)
                self.assertTrue(frame["gripped"])
                self.assertEqual(m.done, m.packet)
                post(sample(grip=False))
                self.assertEqual(session.releases,1)
                post(sample())
                session.update(m,time.monotonic()+.4)
                self.assertFalse(session.engaged)
                p=session.tr.sim.p.copy()
                post(sample(-.12,.12))
                self.assertIsNone(session.tr.goal)
                np.testing.assert_allclose(p,session.tr.sim.p)
                self.assertFalse(session.rec.file)
            finally:
                s.shutdown()
                worker.join(2)
