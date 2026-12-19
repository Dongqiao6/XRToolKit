"""Controller samples through the WebXR session, without headsets or motors."""
import json
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from .guidance import Guidance
from .pilot import SIDES, sample
from .usb_xr import Monitor, Session


class IndependentClutch(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.session = Session(tmp.name)
        self.addCleanup(self.session.stop)
        self.m = Monitor()
        self.tr = self.session.tr
        self.sim = self.tr.sim
        self.now = 100.
        self.uid = 0

    def send(self, raw, **extra):
        seq = self.m.seq+1 if self.m.client==self.uid else 1
        data = dict(id=self.uid, seq=seq, view="model", **raw, **extra)
        self.assertTrue(self.m.receive(data))
        self.now += 1/60
        self.m.last = (self.now,*self.m.last[1:])
        self.session.update(self.m,self.now)
        self.session.publish(self.m)
        return json.loads(self.m.pose)

    def start(self, mode="free", independent=True):
        self.uid += 1
        return self.send(sample(grip=False),mode=mode,independent=independent)

    def test_retains_pair_default_and_shared_modes(self):
        left = sample()
        left["right"]["grip"] = 0.
        for mode, opt in [("free",False),("share",True),("carry",True)]:
            with self.subTest(mode=mode):
                self.assertFalse(self.start(mode,opt)["independent"])
                self.assertFalse(self.send(left,independent=True)["gripped"])
                self.assertEqual(self.send(sample())["activeHands"],[True,True])
                q = self.sim.q.copy()
                self.assertEqual(self.send(left)["activeHands"],[False,False])
                np.testing.assert_array_equal(self.sim.q,q)
        # Menu changes preserve the session preference. New sessions do not.
        self.assertTrue(self.send(sample(grip=False),choose="free")["independent"])
        self.assertTrue(self.send(left)["gripped"])
        self.uid += 1
        self.assertFalse(self.send(sample(grip=False))["independent"])

    def test_idle_jitter_trigger_and_rotation_have_zero_effect(self):
        for mode in ("free","gauge","turn","targets","solo"):
            for held in (0,1):
                with self.subTest(mode=mode,held=held):
                    self.assertTrue(self.start(mode)["independent"])
                    raw = sample()
                    hand,other = raw[SIDES[held]],raw[SIDES[1-held]]
                    hand["grip"] = 0.
                    self.send(raw)
                    s = slice(6*held,6*held+6)
                    q,p,r = self.sim.q.copy(), self.sim.p.copy(), self.sim.r.copy()
                    for i in range(1,7):
                        hand["pose"][0] += (-1)**i*.024
                        hand["pose"][3:] = Rotation.from_euler("z",.3*i).as_quat().tolist()
                        hand["trigger"] = float(i%2)
                        other["pose"][0] += .001
                        other["pose"][3:] = Rotation.from_euler("z",.01*i).as_quat().tolist()
                        other["trigger"] = .7
                        out = self.send(raw)
                        self.assertEqual(out["activeHands"],[held!=0,held!=1])
                        np.testing.assert_array_equal(self.sim.q[s],q[s])
                        np.testing.assert_array_equal(self.sim.p[held],p[held])
                        np.testing.assert_array_equal(self.sim.r[held],r[held])
                        self.assertEqual(self.sim.gaps[held],80.)
                        self.assertEqual(out["desired"]["gaps"][held],80.)
                    self.assertGreater(np.linalg.norm(self.sim.q-q),.001)
                    self.assertLess(self.sim.gaps[1-held],80.)

    def test_release_drops_unfinished_motion_and_rejoins_only_one_side(self):
        self.start()
        raw = sample()
        self.send(raw)
        raw["left"].update(trigger=1.)
        raw["left"]["pose"][0] += .08
        self.assertIn("跟随限步",self.send(raw)["flags"])
        q,gap = self.sim.q.copy(),self.sim.gaps[0]
        self.assertLess(gap,80.)
        raw["left"].update(grip=0.,trigger=0.)
        for i in range(1,5):
            raw["right"]["pose"][0] += .002
            raw["left"]["pose"][0] -= .05
            self.send(raw)
        np.testing.assert_array_equal(q[:6],self.sim.q[:6])
        before = self.sim.p.copy()
        raw["left"]["grip"] = 1.
        raw["right"]["pose"][0] += .002
        self.send(raw)
        np.testing.assert_array_equal(q[:6],self.sim.q[:6])
        self.assertEqual(gap,self.sim.gaps[0])
        self.assertAlmostEqual(self.sim.p[1,1],before[1,1]-.002,places=6)
        raw["left"]["pose"][0] += .001
        self.send(raw)
        self.assertAlmostEqual(self.sim.p[0,1],before[0,1]-.001,places=6)

    def test_lost_idle_hand_camera_wait_and_timeout_require_both_released(self):
        self.start()
        raw = sample()
        raw["left"]["grip"] = 0.
        for event in ("missing","wait","timeout"):
            with self.subTest(event=event):
                self.assertTrue(self.send(raw)["gripped"])
                q = self.sim.q.copy()
                if event=="missing":
                    self.send({"right":raw["right"]})
                elif event=="wait":
                    self.send(raw,waitCamera=True)
                else:
                    self.now += .4
                    self.session.update(self.m,self.now)
                raw["right"]["pose"][0] += .04
                self.assertEqual(self.send(raw)["activeHands"],[False,False])
                self.assertFalse(self.send(sample())["gripped"])
                self.send(sample(grip=False))
                np.testing.assert_array_equal(self.sim.q,q)
        self.send(raw)
        self.assertEqual(self.send({},exit=True)["activeHands"],[False,False])

    def test_short_release_in_transit_and_event_record(self):
        self.start()
        self.send(sample(),record=True)
        p = self.sim.p.copy()
        raw = sample(-.12,.198)
        raw["left"].update(regrip=True,trigger=.8)
        out = self.send(raw,record=True)
        self.assertEqual(out["activeHands"],[True,True])
        self.assertEqual(self.sim.gaps[0],80.)
        np.testing.assert_array_equal(self.sim.p[0],p[0])
        self.assertAlmostEqual(self.sim.p[1,1],p[1,1]+.002,places=6)
        raw["left"]["grip"] = 0.
        for _ in range(5):
            self.send(raw,record=True)
        self.send({},exit=True)
        rec = self.session.rec
        row = json.loads(rec.path.read_text(encoding="utf8").splitlines()[-1])
        self.assertTrue(row["independent"])
        self.assertEqual(row["active_hands"],[False,True])
        self.assertTrue(json.loads(rec.report_path.read_bytes())["settings"]["independent_requested"])
        self.start(independent=False)
        self.send(sample())
        p = self.sim.p.copy()
        raw["left"]["grip"] = 1.
        self.send(raw)
        np.testing.assert_array_equal(self.sim.p,p)

    def test_preview_and_guard_keep_idle_side_parked(self):
        self.start()
        raw = sample()
        raw["right"]["grip"] = 0.
        self.send(raw)
        p,q = self.sim.p.copy(),self.sim.q.copy()
        raw["left"]["pose"][0] += .4
        self.send(raw)
        guide = Guidance()
        preview = guide.sample(self.tr,self.now)
        self.assertEqual(preview["mask"],[True,False])
        for _ in range(90):
            self.send(raw)
            if self.tr.diagnostic:
                break
        self.assertTrue(self.tr.diagnostic)
        self.assertFalse(self.sim._check(self.sim.q))
        np.testing.assert_array_equal(self.sim.q[6:],q[6:])
        np.testing.assert_array_equal(self.sim.p[1],p[1])
        recovery = guide.sample(self.tr,self.now)
        if recovery:
            self.assertFalse(recovery["mask"][1])
