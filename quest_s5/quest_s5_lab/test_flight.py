"""Synthetic event capture regressions. All traces stay in temporary directories."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import flight
from .pilot import Replay, Trial, sample


class EventCapture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tr = Trial()

    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.log = flight.EventLog(self.folder)
        self.addCleanup(self.log.stop)
        tr = self.tr
        tr.case, tr.mode = "left", "free"
        tr.reset()
        tr.task, tr.flags = {}, []
        tr.advance(sample(), 0.)

    def frame(self, t, raw=None, allow=True, mark=False):
        self.log.update(self.tr, sample() if raw is None else raw, 100.+t, allow, mark)

    def finish(self):
        self.log.stop()
        report = json.loads(self.log.report_path.read_bytes())
        self.assertEqual(self.log.path.stat().st_size, report["jsonl_bytes"])
        self.assertEqual(self.log.blocks, report["blocks"])
        rows = Replay(self.log.path,self.tr.sim.s.hash)
        self.assertEqual(len(rows.rows), report["frames_written"])
        self.assertEqual(len(rows.ts), len(set(rows.ts)))
        return report, rows

    def test_no_write_before_engagement_or_when_disabled(self):
        self.frame(0, allow=False)
        self.tr.goal = None
        self.frame(1, {}, mark=True)
        self.frame(2, sample(grip=False))
        self.assertEqual(list(self.folder.iterdir()), [])
        self.assertFalse(self.log.active)
        self.tr.advance(sample(),3.)
        self.frame(3)
        self.assertTrue(self.log.active)
        self.frame(4,allow=False)
        self.assertFalse(self.log.active)
        report, replay = self.finish()
        self.assertEqual(report["end_reason"], "disabled")
        self.assertEqual(report["first_grip_s"],1.)
        self.assertEqual(len(replay.rows),2)
        self.assertNotIn("viewer",replay.rows[0])
        self.assertEqual(report["settings"]["model_xml_sha256"],self.tr.sim.s.hash)

    def test_sparse_windows_and_real_clipping(self):
        tr = self.tr
        tr.mode = "solo"
        for i in range(1801):
            t = i/100.
            raw = sample(-.12,.12) if 7 <= t < 7.5 else sample()
            if i in (0,700,750):
                tr.advance(raw,t)
            self.frame(t,raw,mark=i in (800,1500))
        report, replay = self.finish()
        self.assertEqual(len(report["clips_s"]),3)
        self.assertEqual(replay.marks,[8.,15.])
        self.assertEqual(len(replay.clips),3)
        replay.next_clip()
        self.assertEqual(replay.t,report["clips_s"][1][0])
        self.assertTrue(0 <= report["clips_s"][1][0]-5 < .1)
        self.assertAlmostEqual(report["clips_s"][1][1],10.,delta=.06)
        self.assertLess(len(replay.rows),240)
        self.assertEqual(report["blocks"],1)
        self.assertEqual(report["events"][0]["frames"],50)
        self.assertAlmostEqual(report["events"][0]["duration_s"],.5)
        self.assertGreater(report["events"][0]["peak_error"][0],10)
        self.assertIn("受限",self.log.summary)
        for row in replay.rows:
            replay.t = row["t"]
            replay.show(tr)

    def test_interruption_and_trigger_marks(self):
        tr = self.tr
        self.frame(0)
        tr.advance({},1.)
        self.frame(.1,{})
        self.frame(.2,{})
        tr.status = "输入中断 · 已停住"
        self.frame(.3,{})
        self.frame(5.,{})
        tr.advance(sample(grip=False),6.)
        self.frame(6.,sample(grip=False))
        report, replay = self.finish()
        self.assertEqual([e["kind"] for e in report["events"]],["tracking","stream"])
        self.assertEqual(report["blocks"],2)
        self.assertIsNone(replay.rows[1]["hands"]["left"]["pose"])
        self.assertIsNone(report["events"][0]["peak_error"])
        self.assertEqual(report["events"][1]["duration_s"],.5)

    def test_view_timing_excludes_stale_feed_on_switch(self):
        tr = self.tr
        for i,(view,tilt,age,guide) in enumerate([
                ("fusion",53,980,None), ("fusion",53,117,"follow"),
                ("fusion",53,88,"recover"), ("cameras",53,801,None),
                ("cameras",53,65,None), ("cameras",18,773,None),
                ("cameras",18,0,None), ("model",18,712,"follow")]):
            tr.view, tr.view_tilt, tr.feed_age = view, tilt, age
            tr.guide = {"kind":guide, "target":[1,2,3]} if guide else None
            self.frame(i*.1)
        report, replay = self.finish()
        periods = report["views"]
        self.assertEqual([e["t"] for e in periods], [0.,.3,.5,.7])
        self.assertEqual([e["camera_age_peak_ms"] for e in periods], [117,65,0,None])
        self.assertEqual([e["guide_follow"] for e in periods], [1,0,0,1])
        self.assertEqual([e["guide_recover"] for e in periods], [1,0,0,0])
        self.assertNotIn("target",json.dumps(periods))
        self.assertEqual([r["feed_age_ms"] for r in replay.rows],
                         [None,117,88,None,65,None,0,None])
        self.assertFalse(report["events"])

    def test_stage_edges_and_step_limits(self):
        tr = self.tr
        tr.mode = "carry"
        tr.goal[0][0,0] += .0001  # A nonzero residual alone is not a block.
        for i in range(1201):
            tr.flags = ["跟随限步"] if 100 <= i < 700 else []
            tr.task = dict(held=i>=700, done=i>=900, progress=i)
            self.frame(i/100.)
        report, replay = self.finish()
        self.assertEqual(report["blocks"],0)
        self.assertEqual([e["stage"] for e in report["task_changes"]],["held","done"])
        self.assertEqual(report["step_limit_by_mode"]["carry"]["count"],1)
        self.assertEqual(report["step_limit_by_mode"]["carry"]["duration_s"],6.)
        self.assertEqual(len(report["clips_s"]),2)
        self.assertLess(len(replay.rows),210)

    def test_multiple_causes_and_sharing(self):
        tr = self.tr
        for i in range(50):
            tr.status = "双臂分担" if i<10 else "左臂自身间隙不足"
            tr.flags = ["夹爪行程受限"] if 15<=i<35 else []
            self.frame(i/90.)
        report, replay = self.finish()
        self.assertEqual(report["blocks"],2)
        self.assertEqual(len(report["events"]),3)
        self.assertFalse(report["events"][0]["blocked"])
        self.assertEqual(report["events"][1]["frames"],40)
        self.assertEqual(report["events"][2]["frames"],20)
        self.assertTrue(any(len(r.get("event_ids",[]))==2 for r in replay.rows))

    def test_budget_does_not_spawn_more_files(self):
        with patch.object(flight,"MAX_SECONDS",.5):
            self.frame(0.)
            self.frame(.1)
            self.frame(.5)
            self.frame(3.)
            self.assertFalse(self.log.active)
            self.assertEqual(len(list(self.folder.glob("*.jsonl"))),1)
            report, _ = self.finish()
            self.assertEqual(report["end_reason"],"time_limit")
        self.tr.advance(sample(),.6)
        with patch.object(flight,"MAX_BYTES",3500):
            for i in range(20):
                self.frame(i/10.)
            self.assertFalse(self.log.active)
            report, _ = self.finish()
            self.assertLessEqual(report["jsonl_bytes"],3500)
            self.assertEqual(report["end_reason"],"size_limit")


if __name__ == "__main__":
    unittest.main()
