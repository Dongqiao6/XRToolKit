"""Two-hand carry regressions with the current S5 geometry and jaw states."""
import json
import unittest

import numpy as np

from .box_task import BoxTask, FRAMES
from .teach_model import Sim


class CarryExercise(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = Sim()

    def setUp(self):
        self.sim.reset()
        self.task = BoxTask()
        self.start = np.array(self.task.state()["handles"])

    def sample(self, p):
        goal = None if p is None else (p, FRAMES)
        self.task.advance(self.sim, goal, self.sim.gaps)
        return self.task.phase

    def move(self, p, count):
        for _ in range(count):
            self.sample(p)
            if self.task.held:
                np.testing.assert_allclose(self.sim.p[0]-self.sim.p[1], [0.,.5,0.], atol=1e-6)
                np.testing.assert_allclose(self.sim.r, FRAMES, atol=1e-6)

    def grab(self):
        self.move(self.start, 10)
        self.assertEqual(self.task.phase, "ready")
        self.sim.set_gaps([26.,26.])
        self.assertEqual(self.sample(self.start), "lift")
        self.assertTrue(self.task.held)

    def test_contact_lift_carry_release(self):
        self.move(self.start, 10)
        def squeeze(p, target):
            for i in range(180):
                force = float(target==26.)
                self.assertTrue(self.sim.jaws([force,force],1/60,True,closed=26.))
                self.sample(p)
                if np.allclose(self.sim.gaps, target):
                    return
            self.fail("Jaw did not finish its travel")
        squeeze(self.start,26.)
        self.assertTrue(self.task.held)
        self.assertTrue(self.task.world.contact.all())
        self.assertTrue(self.task.world.supported)
        self.move(self.start+[0,0,.06], 15)
        self.assertEqual(self.task.phase, "transfer")
        self.assertFalse(self.task.world.supported)
        self.move(self.start+[.16,0,.06], 35)
        self.assertEqual(self.task.phase, "lower")
        self.move(self.start+[.16,0,0], 15)
        self.assertEqual(self.task.phase, "place")
        squeeze(self.start+[.16,0,0],80.)
        result = self.task.state()
        json.dumps(result,allow_nan=False)
        np.testing.assert_allclose(result["center"], result["goal"], atol=.0001)
        self.assertTrue(result["done"])
        self.assertTrue(result["supported"])
        self.assertFalse(any(result["contacts"]))
        self.assertGreaterEqual(result["settled_s"],.2)
        self.assertFalse(result["held"])
        before = self.sim.p.copy()
        self.move(before+[[0,0,.03],[0,0,.02]],8)
        np.testing.assert_allclose(self.sim.p-before,[[0,0,.03],[0,0,.02]],atol=1e-6)
        np.testing.assert_array_equal(self.task.center,result["center"])
        self.assertTrue(self.task.done)

    def test_differential_ignored_and_regrip_no_jump(self):
        self.grab()
        self.move(self.start+[[.04,.03,.06], [-.04,-.03,.06]], 15)
        np.testing.assert_allclose(self.task.command,self.sim.p,atol=1e-6)
        np.testing.assert_allclose(self.task.center, [.46,0,.96], atol=.0001)
        q = self.sim.q.copy()
        state = self.task.world.d.qpos.copy()
        self.assertEqual(self.sample(None), "paused")
        np.testing.assert_array_equal(state,self.task.world.d.qpos)
        self.assertTrue(self.task.held)
        np.testing.assert_array_equal(self.sim.q,q)
        far = self.start+[.3,.2,-.2]
        self.sample(far)
        np.testing.assert_allclose(self.sim.q,q,atol=1e-8)
        self.move(far+[.03,0,0],8)
        np.testing.assert_allclose(self.task.center,[.49,0,.96],atol=.0001)

    def test_one_arm_blocked_both_restored(self):
        self.grab()
        for _ in range(50):
            q, xyz, box = self.sim.q.copy(), self.sim.p.copy(), self.task.center.copy()
            if self.sample(self.start+[0,.23,0]) == "blocked":
                self.assertIn("间隙",self.task.hint)
                np.testing.assert_array_equal(self.sim.q,q)
                np.testing.assert_allclose(self.sim.p,xyz,atol=1e-8)
                # The arms stop instantly. The physical load can still settle.
                np.testing.assert_allclose(self.task.center,box,atol=.001)
                np.testing.assert_allclose(self.sim.s.d.xpos[[self.sim.s.left,self.sim.s.right]],
                                           xyz,atol=1e-8)
                break
        else:
            self.fail("Expected self-clearance limit in this branch")
        self.assertNotEqual(self.sample(self.start), "blocked")

    def test_early_closing_and_accidental_opening(self):
        self.sim.set_gaps([26.,26.])
        self.assertEqual(self.sample(self.sim.p), "missed")
        self.move(self.start,10)
        self.assertFalse(self.task.held)
        self.sim.set_gaps([80.,80.])
        self.grab()
        self.move(self.start+[0,0,.06],15)
        self.sim.set_gaps([50.,50.])
        self.assertEqual(self.sample(self.sim.p), "settling")
        self.assertLess(self.task.world.velocity[2],0.)
        self.assertGreater(self.task.center[2],.94)
        self.move(self.sim.p,12)
        self.assertEqual(self.task.phase, "dropped")
        self.assertTrue(self.task.world.supported)
        self.assertFalse(self.task.done)
        self.assertFalse(self.task.held)
        # A drop no longer forces reset. A second pickup can start on the spot.
        self.sim.set_gaps([80.,80.])
        self.move(self.start,60)
        self.grab()
        self.task.reset()
        self.assertEqual(self.task.phase,"align")
        np.testing.assert_allclose(self.task.state()["handles"],self.start)

    def test_no_slide_to_success(self):
        self.grab()
        self.move(self.start+[.16,0,0],35)
        self.sim.set_gaps([60.,60.])
        self.move(self.sim.p,24)
        self.assertFalse(self.task.done)
        self.assertFalse(self.task.lifted)

    def test_partial_trigger_and_one_sided_contact_never_count_as_held(self):
        self.move(self.start,10)
        self.sim.set_gaps([45.,45.])
        self.move(self.start,3)
        self.assertFalse(self.task.held)
        self.assertFalse(self.task.world.contact.any())
        self.sim.set_gaps([26.,45.])
        self.move(self.start,3)
        self.assertEqual(self.task.state()["contacts"],[True,True,False,False])
        self.assertFalse(self.task.held)

    def test_unprescribed_diagonal_transfer_and_settling(self):
        self.grab()
        # Only 2 cm high, no separate lift or straight 16 cm translation.
        self.move(self.start+[.16,.012,.02],36)
        self.assertTrue(self.task.lifted)
        self.assertFalse(self.task.done)
        self.move(self.start+[.16,.012,0],6)
        self.sim.set_gaps([80.,80.])
        self.move(self.sim.p,4)
        self.assertTrue(self.task.world.supported)
        self.assertFalse(self.task.done)
        self.move(self.sim.p,10)
        self.assertTrue(self.task.done)

    def test_drop_over_goal_does_not_count_as_a_stable_placement(self):
        self.grab()
        self.move(self.start+[0,0,.07],17)
        self.move(self.start+[.16,0,.07],35)
        self.sim.set_gaps([80.,80.])
        self.move(self.sim.p,35)
        self.assertFalse(self.task.done)
        self.assertFalse(self.task.lifted)
        np.testing.assert_allclose(self.task.center,self.task.state()["goal"],atol=.001)


if __name__ == "__main__":
    unittest.main()
