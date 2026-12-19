"""Offline recap tests use only fabricated summaries in temporary folders."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import report


def sample():
    return dict(format="s5-events-1", elapsed_s=9.75, trace="trial.jsonl",
                end_reason="stopped", by_mode={"free": {}, "targets": {}},
                step_limit_by_mode={"free":{"count":2,"duration_s":.38}},
                manual_marks_s=[4.5], task_changes=[dict(t=9., mode="targets",stage="done")],
                events=[
                    dict(mode="free", blocked=False, start_s=.5, reason="双臂分担", duration_s=3),
                    dict(mode="targets", blocked=True, start_s=5, reason="左臂自身间隙不足", duration_s=.8),
                    dict(mode="free", blocked=True, start_s=2, reason="接近奇异", duration_s=.2),
                    dict(mode="free", blocked=True, start_s=3, reason="接近奇异", duration_s=.4),
                ])


class Report(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.path = self.folder/"trial.summary.json"
        self.trace = self.folder/"trial.jsonl"
        self.trace.write_text("not accessed raw poses",encoding="utf8")
        self.data = sample()
        self.logs = patch.object(report,"LOGS",self.folder)
        self.logs.start()
        self.addCleanup(self.logs.stop)

    def write(self):
        self.path.write_text(json.dumps(self.data),encoding="utf8")

    def test_latest_summary_and_jsonl_entry(self):
        self.data["by_mode"]["free"]["peak_error"]=[42.3,17.0,0.,0.]
        self.data["step_limit_by_mode"]["free"]["first_sustained_s"]=3.55
        self.write()
        old = self.folder/"zzz.summary.json"
        old.write_text("invalid",encoding="utf8")
        os.utime(old,(1000000,1000000))
        lines, trace, html = report.generate()
        self.assertEqual(trace,self.trace)
        self.assertEqual(html,self.folder/"trial.html")
        self.assertIn("2.00 秒",lines[1])
        self.assertIn("0.20 秒",lines[1])
        self.assertIn("受阻 3 段",lines[2])
        self.assertIn("接近奇异 2 段共 0.60 秒",lines[2])
        self.assertLess(lines[2].index("左臂"),lines[2].index("接近"))
        self.assertIn("0.38 秒",lines[3])
        self.assertIn("4.50 秒",lines[4])
        self.assertIn("双点对准完成",lines[5])
        self.assertEqual(report.generate(self.trace)[0],lines)
        self.assertNotIn("not accessed",html.read_text(encoding="utf8"))
        self.assertIn("42.3 mm",html.read_text(encoding="utf8"))
        self.assertIn("3.55 秒",html.read_text(encoding="utf8"))
        self.assertNotIn("视图时段",html.read_text(encoding="utf8"))

    def test_selected_view_periods_and_angle_at_first_block(self):
        self.data["views"] = [
            dict(t=.7, view="fusion", tilt=53, guide_recover=3,
                 guide_follow=1, camera_age_peak_ms=182),
            dict(t=2., view="cameras", tilt=18, camera_age_peak_ms=86),
            dict(t=6., view="model", tilt=53, camera_age_peak_ms=999)]
        self.write()
        lines,_,html = report.generate()
        self.assertIn("三路相机视图，自由跟手",lines[1])
        self.assertIn("0.70–2.00 秒 融合（53° 假设）",lines[6])
        self.assertIn("2.00–6.00 秒 三路相机（18° 模型原设）",lines[6])
        self.assertTrue(lines[6].endswith("6.00–9.75 秒 完整仿真"))
        text = html.read_text(encoding="utf8")
        for label in ("182 ms","86 ms","跟随、退让","53° 假设","18° 模型原设"):
            self.assertIn(label,text)
        self.assertNotIn("999 ms",text)

    def test_view_settings_never_inferred_from_status_or_raw_file(self):
        self.data.update(views=[dict(t=3,view="cameras",status="private status"),
                                dict(t=4,view="<script>",tilt=53)])
        self.write()
        self.trace.unlink()
        lines,_,html = report.generate()
        self.assertNotIn("视图",lines[1])
        self.assertIn("三路相机（未记录）",lines[6])
        self.assertIn("未识别视图",lines[6])
        text = html.read_text(encoding="utf8")
        self.assertNotIn("private status",text)
        self.assertNotIn("<script>",text)

    def test_escape_and_keep_paths_local(self):
        self.data["trace"] = "D:\\Archive\\PrivateName\\trial.jsonl"
        self.data["settings"] = dict(pose="private sample source")
        self.data["events"][1]["reason"] = "<script>alert(1)"
        self.write()
        _, trace, html = report.generate(self.path)
        self.assertEqual(trace,self.trace)
        text = html.read_text(encoding="utf8")
        self.assertIn("&lt;script&gt;",text)
        for private in ("<script>",str(self.folder),"PrivateName","private sample source","http://","https://"):
            self.assertNotIn(private,text)

    def test_no_blocks_incomplete_and_open_failure(self):
        self.data.update(events=[],end_reason="active",manual_marks_s=[],task_changes=[])
        self.write()
        self.trace.unlink()
        out, err = StringIO(), StringIO()
        with redirect_stdout(out), redirect_stderr(err), patch.object(
                report.webbrowser,"open", side_effect=OSError("unavailable")) as opener:
            report.main(["--open"])
        opener.assert_called_once()
        self.assertIn("快照",out.getvalue())
        self.assertIn("没有记录到受阻",out.getvalue())
        self.assertIn("未找到回放文件",out.getvalue())
        self.assertIn("未能自动打开",err.getvalue())
        self.assertTrue((self.folder/"trial.html").is_file())

    def test_no_recording_or_malformed(self):
        with self.assertRaisesRegex(ValueError,"没有事件摘要"):
            report.generate()
        self.data["format"]="unknown"
        self.write()
        with self.assertRaises(ValueError):
            report.generate(self.path)
        self.assertFalse((self.folder/"trial.html").exists())


if __name__=="__main__":
    unittest.main()
