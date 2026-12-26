"""Run browser sequence -> MuJoCo -> capture -> replay without touching a device."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from .pilot import MODES, Replay, sample
from .report import generate
from .usb_xr import Monitor, Session


class WebPilot(unittest.TestCase):
    def test_real_mode_requires_backend_and_camera_and_does_not_run_simulation(self):
        class FakeRobot:
            def __init__(self):
                self.calls = []
            def update(self, raw, now, enabled):
                self.calls.append(enabled)
            def status(self, now):
                return {'ready': True}
        class FakeCameras:
            def ready(self):
                return True
            def submit(self, seq, tilt):
                pass
        self.m.real_sensors = FakeCameras()
        self.m.real_available = True
        self.s.robot = FakeRobot()
        out = self.send(sample(grip=False), real=True, view='cameras', waitCamera=True)
        self.assertTrue(out['real'])
        self.assertFalse(self.s.robot.calls[-1])
        self.assertIsNone(self.s.tr.goal)
        self.send(sample(grip=False), real=True, view='cameras')
        self.send(sample(), real=True, view='cameras')
        self.assertTrue(self.s.robot.calls[-1])
        self.assertIsNone(self.s.tr.goal)
        self.s.robot.status = lambda now: {'ready': False}
        self.send(sample(), real=True, view='cameras')
        self.assertFalse(self.s.robot.calls[-1])

    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder=Path(tmp.name)
        self.m,self.s=Monitor(),Session(self.folder)
        self.addCleanup(self.s.stop)
        self.t=100.

    def send(self,raw,**extra):
        packet=dict(id=7,seq=self.m.seq+1,mode="carry",record=True,spatial=True,**raw)
        packet.update(extra)
        self.assertTrue(self.m.receive(packet))
        self.t+=1/60
        self.m.last=(self.t,*self.m.last[1:])
        self.s.update(self.m,self.t)
        self.s.publish(self.m)
        return json.loads(self.m.pose)

    def test_local_recap_replay_and_stale_packets(self):
        self.send({})
        self.send(sample(grip=False))
        self.assertFalse(list(self.folder.iterdir()))
        self.assertTrue(self.send(sample())["record"])
        for i in range(44):
            raw=sample()
            for h in raw.values():
                h["pose"][1]-=.04*min(i/14.,1.)
                h["trigger"]=float(i>=16)
            raw["right"]["first"]=i==38
            out=self.send(raw)
        self.assertEqual(out["gaps"],[26.,26.])
        self.assertTrue(out["task"]["held"])
        self.assertEqual(out["marks"],1)
        self.assertFalse(self.m.receive(dict(id=7,seq=self.m.seq)))
        # A real dropout, then no more data for a second.
        self.s.update(self.m,self.t+.3)
        self.assertFalse(self.s.engaged)
        self.t+=1
        self.send(sample(grip=False))
        out=self.send({},exit=True)
        self.assertFalse(out["record"])
        self.assertGreaterEqual(out["blocks"],1)
        rec=self.s.rec
        data=json.loads(rec.report_path.read_text(encoding="utf8"))
        self.assertEqual(data["end_reason"],"stopped")
        self.assertTrue(any(e["kind"]=="stream" for e in data["events"]))
        self.assertEqual(data["task_changes"][0]["stage"],"held")
        lines,path,html=generate(rec.report_path)
        self.assertEqual(path,rec.path)
        self.assertTrue(html.is_file())
        self.assertIn("受阻",lines[2])
        replay=Replay(path,self.s.tr.sim.s.hash)
        replay.t=replay.marks[0]
        replay.show(self.s.tr)
        self.assertTrue(self.s.tr.task["held"])
        self.assertEqual(self.s.tr.sim.gaps.tolist(),[26.,26.])
        self.assertFalse(self.m.receive(dict(id=7,seq=self.m.seq+1)))
        self.send(sample(grip=False),id=8,seq=1,record=False)
        self.assertFalse(self.m.receive(dict(id=7,exit=True)))
        self.assertEqual(self.m.client,8)

    def test_view_switch_preserves_task_and_distinguishes_camera_wait(self):
        self.send(sample(grip=False),view="fusion")
        start=self.send(sample(),view="fusion",feed=110)
        reset=self.s.tr.reset_id
        self.assertIsNone(start["task"])
        self.assertIsNotNone(start["desired"])
        self.assertTrue(start["gripped"])
        # Change view with both controllers still tracked. No blind motion
        # during the camera startup and no artificial tracking-loss event.
        switched=self.send(sample(-.1,.12),view="cameras",waitCamera=True)
        self.assertEqual(switched["actual"],start["actual"])
        self.assertFalse(switched["gripped"])
        self.assertTrue(all(c["tracked"] for c in switched["control"]))
        self.assertIsNone(switched["task"])
        self.assertIsNone(switched["desired"])
        self.assertIsNone(switched["guide"])
        self.assertEqual(switched["minCamera"],switched["packet"])
        self.assertFalse(self.send(sample(),view="cameras")["gripped"])
        self.send(sample(grip=False),view="cameras")
        self.assertTrue(self.send(sample(),view="cameras",feed=88)["gripped"])
        model=self.send(sample(grip=False),view="model")
        self.assertIn("handles",model["task"])
        self.assertEqual(self.s.tr.reset_id,reset)
        self.assertEqual(model["actual"],start["actual"])
        original=self.send(sample(grip=False),view="fusion",tilt=18)
        self.assertEqual(original["tilt"],18)
        self.assertGreater(original["minCamera"],switched["minCamera"])
        self.assertIsNone(original["task"])
        self.send({},exit=True)
        report=json.loads(self.s.rec.report_path.read_text(encoding="utf8"))
        self.assertEqual([v["view"] for v in report["views"]],["fusion","cameras","model","fusion"])
        self.assertFalse(any(e["kind"]=="tracking" for e in report["events"]))

    def test_task_menu_disarmed_and_no_record(self):
        self.send(sample(grip=False),mode="free",record=False,seq=1)
        for mode in [*list(MODES)[1:],"free"]:
            raw=sample(grip=False)
            raw["left"]["second"]=True
            out=self.send(raw,record=False,choose=mode)
            self.assertEqual(out["mode"],MODES[mode])
            self.send(sample(grip=False),record=False)
        out=self.send(sample(),record=False,choose="carry")
        self.assertEqual(out["mode"],MODES["free"])
        self.assertFalse(list(self.folder.iterdir()))
