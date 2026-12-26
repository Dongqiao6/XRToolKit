"""Run with python -B -m unittest quest_s5_lab.test_teach_model."""
import json
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from .pair import FRAMES
from .teach_model import JAW_DEADZONE, JAW_RATE, JAW_STEP, JOINT_STEP, STEP_M, Sim


class InteractiveSimulation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = Sim()

    def setUp(self):
        self.sim.reset()

    def move(self, target, mode, r=FRAMES, n=32):
        sim = self.sim
        for _ in range(n):
            old_q, old_p = sim.q.copy(), sim.p.copy()
            status = sim.step(target, r, mode)
            self.assertTrue(status)
            self.assertLessEqual(np.max(abs(sim.q-old_q)), JOINT_STEP+1e-8)
            self.assertLessEqual(np.max(np.linalg.norm(sim.p-old_p, axis=1)), STEP_M+1e-7)
        np.testing.assert_array_equal(sim.s.d.qpos[sim.s.iq], sim.q)
        np.testing.assert_allclose(sim.s.d.xpos[[sim.s.left, sim.s.right]], sim.p)
        self.assertIsNone(sim.s.collision())
        return status

    def test_original_cases_and_return(self):
        sim = self.sim
        for case, solo_gap, share_midpoint_shift in [
                ("left", .335, .035), ("right", .336, -.036), ("center", .300, 0.)]:
            for mode in ("solo", "share"):
                with self.subTest(case=case, mode=mode):
                    sim.reset(case)
                    start = sim.p.copy()
                    goal = start.copy()
                    goal[:, 1] += [-.1, .1]
                    self.move(goal, mode)
                    self.assertAlmostEqual(sim.p[0, 1]-sim.p[1, 1],
                                           .3 if mode == "share" else solo_gap)
                    if mode == "share":
                        self.assertAlmostEqual((sim.p-start)[:, 1].mean(), share_midpoint_shift)
                    self.move(start, mode)
                    np.testing.assert_allclose(sim.p, start, atol=1e-7)

    def test_asymmetric_input_and_midpoint_limit(self):
        sim = self.sim
        goal = sim.p.copy()
        goal[:, 1] = [.1, -.24]
        self.move(goal, "share")
        np.testing.assert_allclose(sim.p[:, 1], [.135, -.205], atol=1e-7)
        goal[:, 1] = [.08, -.19]
        self.move(goal, "share")
        np.testing.assert_allclose(sim.p[:, 1], [.135, -.145], atol=1e-7)
        self.assertAlmostEqual((sim.p-goal)[:, 1].mean(), .05)
        previous = sim.q.copy()
        goal[:, 1] += .6
        self.move(goal, "share", n=1)
        np.testing.assert_array_equal(sim.q, previous)

    def test_independent_poses_and_mode_change(self):
        sim = self.sim
        target = sim.p+[[.034, 0, .035], [0, 0, -.04]]
        r = Rotation.from_euler("xyz", [[2, -7, 2], [-2, 4, -3]], degrees=True).as_matrix() @ sim.r
        self.move(target, "free", r=r, n=20)
        np.testing.assert_allclose(sim.p, target, atol=1e-7)
        np.testing.assert_allclose(sim.r, r, atol=1e-7)
        previous = sim.q.copy()
        self.assertIn("复位", self.move(target, "solo", n=1))
        np.testing.assert_array_equal(sim.q, previous)

    def test_one_arm_reaches_limit_while_partner_follows(self):
        sim = self.sim
        sim.reset("left")
        goal = sim.p.copy()
        goal[:, 1] += [-.1, .1]
        self.assertIn("左臂", self.move(goal, "free"))
        self.assertEqual(sim.diagnostic["bodies"],[sim.s.m.body(f"left_Link_0{i}").id for i in (3,5)])
        self.assertLess(sim.diagnostic["gap_mm"],10)
        self.assertIn("退回",sim.diagnostic["hint"])
        self.assertGreater(sim.p[0, 1], goal[0, 1]+.02)
        np.testing.assert_allclose(sim.p[1], goal[1], atol=1e-7)
        self.move(sim.p+[[0, .01, 0], [0, 0, 0]], "free", n=3)
        self.assertGreater(sim.p[0, 1], .14)
        self.assertEqual(sim.diagnostic,{})

    def test_inter_arm_diagnostic_matches_rejected_pair_and_accepted_state(self):
        sim = self.sim
        for z, part in [(1.04,"4轴"), (1.14,"夹指")]:
            sim.reset()
            for _ in range(55):
                status = sim.step([[.56,0.,z]]*2,FRAMES,"free")
                if sim.diagnostic:
                    break
            self.assertIn(f"左{part}与右{part}",status)
            self.assertEqual(status,sim.diagnostic["cause"])
            self.assertIn("分开",sim.diagnostic["hint"])
            self.assertLess(sim.diagnostic["gap_mm"],10.)
            self.assertEqual([sim.s.m.body(i).name.split("_")[0] for i in sim.diagnostic["bodies"]],
                             ["left","right"])
            json.dumps(sim.diagnostic,allow_nan=False)
            np.testing.assert_allclose(sim.s.d.xpos[[sim.s.left,sim.s.right]],sim.p,atol=1e-8)
            self.assertIsNone(sim.s.collision(sim.finger_pairs))
            sim.jaws([0.,0.],1/60,False)
            self.assertEqual(sim.diagnostic,{})

    def test_wrist_and_joint_diagnostics(self):
        sim = self.sim
        q=sim.q.copy()
        q[10]=0.
        self.assertIn("右臂腕部受限",sim._check(q))
        self.assertEqual(sim.diagnostic["bodies"],[sim.s.m.body("right_Link_05").id])
        q[1]=sim.s.hi[1]+.01
        self.assertIn("左臂2轴关节限位",sim._check(q))
        self.assertEqual(sim.diagnostic["bodies"],[sim.s.m.body("left_Link_02").id])
        self.assertFalse(sim._check(sim.q))
        self.assertEqual(sim.diagnostic,{})

    def test_proportional_trigger_independence_and_limits(self):
        sim = self.sim
        for closed,half in ((0.,40.),(26.,53.)):
            sim.reset()
            for triggers,expected in [
                    ([0.,.5],[80.,half]),([.5,1.],[half,closed]),
                    ([1.-JAW_DEADZONE,JAW_DEADZONE],[closed,80.]),
                    ([.5,.5],[half,half])]:
                for _ in range(32):
                    old=sim.gaps.copy()
                    self.assertTrue(sim.jaws(triggers,1/60,True,closed))
                    self.assertLessEqual(np.max(abs(sim.gaps-old)),JAW_RATE/60+1e-8)
                np.testing.assert_allclose(sim.gaps,expected)
            old=sim.gaps.copy()
            sim.jaws([1.,0.],1.,True,closed)
            np.testing.assert_allclose(sim.gaps-old,[-JAW_STEP,JAW_STEP])

    def test_grip_release_and_reengagement_with_box(self):
        sim = self.sim
        for _ in range(32):
            sim.jaws([1.,1.],1/60,True,closed=26.)
        for active,trigger in [(False,1.),(False,0.),(False,1.),(True,1.),(True,1.)]:
            self.assertTrue(sim.jaws([trigger,trigger],1/60,active,closed=26.))
            np.testing.assert_allclose(sim.gaps,[26.,26.])
            np.testing.assert_allclose(sim.wanted,[26.,26.])
        self.assertFalse(sim.jaws([np.nan,0.],1/60,True,closed=26.))
        np.testing.assert_allclose(sim.gaps,[26.,26.])
        self.assertIn("输入无效",sim.diagnostic["cause"])
        self.assertTrue(sim.jaws([0.,0.],1/60,True,closed=26.))
        self.assertTrue(np.all(sim.gaps>26.))
        self.assertFalse(sim.diagnostic)

    def test_invalid_commands_cannot_move(self):
        sim = self.sim
        previous = sim.q.copy()
        for p, r in ((sim.p*float("nan"), sim.r), (sim.p, -sim.r), (sim.p[0], sim.r)):
            self.assertIn("保持", sim.step(p, r, "free"))
            np.testing.assert_array_equal(sim.q, previous)


if __name__ == "__main__":
    unittest.main()
