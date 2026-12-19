"""Small synthetic checks for the read-only overlay, without an XR device."""
import json
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .guidance import Guidance, HORIZON
from .pair import FRAMES
from .pilot import Trial
from .teach_model import STEP_M


class PreviewChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tr = Trial()
        cls.guide = Guidance()

    def setUp(self):
        self.tr.mode, self.tr.case = "free", "center"
        self.tr.reset()

    def preview(self):
        tr, sim = self.tr, self.tr.sim
        arrays = (sim.q, sim.p, sim.r, sim.gaps, sim.s.d.qpos, sim.s.d.xpos, *tr.goal)
        before = [a.copy() for a in arrays]
        status = tr.diagnostic.copy()
        result = self.guide.sample(tr, float(tr.reset_id))
        for old, current in zip(before, (sim.q, sim.p, sim.r, sim.gaps,
                                         sim.s.d.qpos, sim.s.d.xpos, *tr.goal)):
            np.testing.assert_array_equal(current, old)
        self.assertEqual(status, tr.diagnostic)
        json.dumps(result, allow_nan=False)
        return result

    def test_follow_and_discard_stale_preview(self):
        tr = self.tr
        self.assertIsNone(self.guide.sample(tr, tr.reset_id))
        tr.goal = tr.sim.p+[[.05,0,0],[0,0,0]], tr.sim.r
        result = self.preview()
        self.assertEqual(result["kind"], "follow")
        self.assertEqual(result["mask"], [True,False])
        self.assertEqual(result["steps"], HORIZON)
        links = np.array(result["links"])
        self.assertEqual(links.shape, (2,8,3))
        np.testing.assert_array_equal(links[:,-1], result["feasible"])
        np.testing.assert_allclose(links[:,-1]-tr.sim.p, [[HORIZON*STEP_M,0,0],[0,0,0]], atol=1e-6)
        self.assertIs(self.guide.sample(tr, tr.reset_id+.01), result)
        tr.sim.step(*tr.goal, "free")
        self.assertIsNone(self.guide.sample(tr, tr.reset_id+.02))
        self.assertIsNotNone(self.guide.sample(tr, tr.reset_id+.12))
        tr.goal = None
        self.assertIsNone(self.guide.sample(tr, tr.reset_id+.13))

    def test_no_guess_for_unknown_blocker_or_jaw_stop(self):
        tr = self.tr
        tr.goal = tr.sim.p+[.04,0,0], tr.sim.r
        tr.diagnostic = {"cause":"未知受限"}
        self.assertIsNone(self.preview())
        tr.diagnostic = {}
        tr.flags = ["夹爪行程受限"]
        self.assertIsNone(self.guide.sample(tr, tr.reset_id+.2))

    def verify_recovery(self, mask):
        tr, sim = self.tr, self.tr.sim
        for _ in range(60):
            sim.step(*tr.goal, "free")
            if sim.diagnostic:
                break
        tr.diagnostic = dict(sim.diagnostic)
        self.assertIn("间隙", tr.diagnostic["cause"])
        result = self.preview()
        self.assertEqual(result["kind"], "recover")
        self.assertEqual(result["mask"], mask)
        # Independently check every step against the original limiting pair.
        m, d = sim.s.m, sim.s.d
        a, b = [np.flatnonzero((m.geom_bodyid == body) & (m.geom_group == 3))
                for body in tr.diagnostic["bodies"]]
        def distance():
            return min(mj.mj_geomDistance(m, d, i, j, .1, None) for i in a for j in b)
        old = distance()
        for _ in range(result["steps"]):
            sim.step(result["feasible"], result["feasibleR"], "free")
            self.assertFalse(sim.diagnostic)
            new = distance()
            self.assertGreater(new, old)
            old = new
        np.testing.assert_allclose(sim.p, result["feasible"], atol=1e-6)

    def test_two_arms_need_separation(self):
        self.tr.goal = self.tr.sim.p+[[.10,-.25,0],[.10,.25,0]], FRAMES
        self.verify_recovery([True,True])

    def test_wrist_rotation_can_block_without_a_translation_to_reverse(self):
        sim = self.tr.sim
        r = sim.r.copy()
        r[0] = Rotation.from_euler("x", 1.).as_matrix() @ r[0]
        self.tr.goal = sim.p.copy(), r
        self.verify_recovery([True,False])

    def test_axis_clipping_only_suggests_recovery_near_the_stop(self):
        tr = self.tr
        tr.mode, tr.case = "solo", "left"
        tr.reset()
        tr.goal = tr.sim.p+[[0,-.1,0],[0,.1,0]], FRAMES
        for step in range(24):
            tr.sim.step(*tr.goal, tr.mode)
            tr.diagnostic = dict(tr.sim.diagnostic)
            if step == 0:
                self.assertTrue(tr.diagnostic)
                self.assertIsNone(self.preview())
        result = self.guide.sample(tr, tr.reset_id+.2)
        self.assertEqual(result["mask"], [True,False])
        self.assertGreater(result["feasible"][0][1], tr.sim.p[0,1])

    def test_common_load_and_contact_loss(self):
        tr = self.tr
        tr.mode = "carry"
        tr.reset()
        box, sim = tr.box, tr.sim
        handles = np.array(box.state()["handles"])
        for _ in range(10):
            box.advance(sim, (handles, FRAMES), sim.gaps)
        sim.set_gaps([26.,26.])
        box.advance(sim, (handles, FRAMES), sim.gaps)
        self.assertTrue(box.held)
        tr.goal = handles+[0,.23,0], FRAMES
        for _ in range(50):
            box.advance(sim, tr.goal, sim.gaps)
            if box.phase == "blocked":
                break
        self.assertEqual(box.phase, "blocked")
        tr.diagnostic, tr.task = dict(sim.diagnostic), box.state()
        before = box.world.d.qpos.copy()
        result = self.preview()
        self.assertEqual(result["kind"], "recover")
        self.assertEqual(result["mask"], [True,True])
        motion = result["feasible"]-sim.p
        np.testing.assert_allclose(motion[0], motion[1], atol=1e-6)
        self.assertLess(motion[0,1], 0)
        sim.set_gaps([60.,60.])
        self.assertIsNone(self.guide.sample(tr, tr.reset_id+.2))
        self.assertEqual(box.state(), tr.task)
        np.testing.assert_array_equal(before, box.world.d.qpos)


if __name__ == "__main__":
    unittest.main()
