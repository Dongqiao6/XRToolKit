"""Synthetic checks for the human pilot, with no SDK and no robot access."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from . import pilot
from .pilot import Recording, Replay, Trial, sample, keyboard, main, pg


class Pilot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.trial = Trial()

    def setUp(self):
        self.trial.case = "left"
        self.trial.mode = "free"
        self.trial.reset()

    def test_stale_releases_both(self):
        tr = self.trial
        tr.advance(sample(), 0, 10)
        old = tr.sim.q.copy()
        tr.advance(sample(-.1, .1), .3, 10)
        self.assertIsNone(tr.goal)
        self.assertIn("时戳", tr.status)
        tr.advance(sample(-.1, .1), .31, 11)
        self.assertIsNone(tr.goal)
        tr.advance(sample(grip=False), .32, 12)
        tr.advance(sample(-.1, .1), .33, 13)
        np.testing.assert_allclose(old, tr.sim.q)
        tr.advance(sample(-.09, .09), .34, 14, focused=False)
        self.assertIsNone(tr.goal)
        np.testing.assert_allclose(old, tr.sim.q)

    def test_end_to_end_and_mark(self):
        tr = self.trial
        tr.mode = "share"
        with TemporaryDirectory() as folder:
            rec = Recording(Path(folder))
            rec.start(0., "keyboard", tr.sim.s.hash)
            try:
                for i in range(101):
                    raw = sample(-.2+i*.001, .2-i*.001)
                    tr.advance(raw, i*.04)
                    rec.append(tr, i*.04, raw, "keyboard", mark=i==80)
            finally:
                rec.stop()
            self.assertEqual(rec.marks, 1)
            self.assertAlmostEqual(np.linalg.norm(tr.sim.p[0]-tr.sim.p[1]), .3, places=6)
            replay = Replay(rec.path, tr.sim.s.hash)
            self.assertEqual(replay.marks, [3.2])
            replay.seek_mark()
            self.assertAlmostEqual(replay.t, 1.2)
            for row in replay.rows:
                replay.t = row["t"]
                replay.show(tr)
                np.testing.assert_allclose(tr.sim.p, row["actual_m"], atol=1e-7)
            with self.assertRaises(ValueError):
                Replay(rec.path, "incorrect model")

    def test_invalid_hand_can_be_reviewed(self):
        tr = self.trial
        raw = sample()
        raw["left"]["pose"][0] = float("nan")
        tr.advance(raw, 0)
        record = tr.row(0, raw, "quest")
        json.dumps(record, allow_nan=False)
        self.assertIsNone(record["target_m"])
        self.assertIsNone(record["hands"]["left"]["pose"])

    def test_keyboard_uses_independent_hands(self):
        keys = [False]*256
        keys[ord("d")] = keys[ord("j")] = True
        raw = keyboard(sample(), keys, .02, False)
        self.assertGreater(raw["left"]["pose"][0], -.2)
        self.assertLess(raw["right"]["pose"][0], .2)
        keys[pg.K_SPACE] = True
        self.assertFalse(keyboard(raw, keys, .02, False)["right"]["grip"])

    def test_simulated_desktop_loop_and_replay(self):
        event = pg.event.Event
        with TemporaryDirectory() as folder, patch.dict(os.environ, SDL_VIDEODRIVER="dummy"):
            rec = Recording(Path(folder))
            keys = [pg.K_r, pg.K_2, pg.K_TAB, pg.K_m, pg.K_3, pg.K_c, pg.K_r, pg.K_ESCAPE]
            frames = [[event(pg.KEYDOWN, key=k)] for k in keys]
            with patch("sys.argv", ["pilot"]), patch.object(pg.event, "get", side_effect=frames), \
                    patch.object(pilot, "Recording", return_value=rec):
                main()
            self.assertEqual(rec.marks, 1)
            with patch("sys.argv", ["pilot","--replay",str(rec.path)]), \
                    patch.object(pg.event, "get", side_effect=[[], [event(pg.QUIT)]]):
                main()


if __name__ == "__main__":
    unittest.main()
