"""End-to-end, headless Trial.advance tests with synthetic 60 Hz Quest inputs."""
import unittest

import numpy as np

from .pilot import Trial, sample


class PilotTasks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tr = Trial()

    def setUp(self):
        self.tr.mode = "free"
        self.tr.reset()
        self.tick = 0

    def feed(self, raw):
        self.tr.advance(raw, self.tick/60)
        self.tick += 1

    def hands(self, shifts=(0.,0.,0.), triggers=(0.,0.), grip=True):
        """Send physical displacements in base axes via both raw controllers."""
        raw = sample(grip=grip)
        for key, delta, trigger in zip(("left","right"), np.broadcast_to(shifts,(2,3)), triggers):
            x, y, z = delta
            raw[key]["pose"][0] -= y
            raw[key]["pose"][1] += z
            raw[key]["pose"][2] -= x
            raw[key]["trigger"] = trigger
        self.feed(raw)

    def test_carry_entire_sequence(self):
        tr = self.tr
        tr.mode = "carry"
        tr.reset()
        previous = (0.,0.)
        # Vertical and forward offsets from the initial pose, metres.
        for dz, dx, pulse, frames, phase in (
                (0.,    0.,  False,  5,"align"),
                (-.04,  0.,  False, 15,"ready"),
                (-.04,  0.,  True,  90,"lift"),
                (.02,   0.,  True , 30,"transfer"),
                (.02,  .16,  True,  70,"lower"),
                (-.04, .16,  True , 30,"place"),
                (-.04, .16,  False, 90,"done")):
            for i,(z,x) in enumerate(np.linspace(previous,(dz,dx),frames)):
                press = float(pulse)
                self.hands((x,0.,z), (press,press))
            previous = dz,dx
            self.assertEqual(tr.task["phase"],phase)
            if phase in ("lift","transfer","lower","place"):
                self.assertTrue(tr.task["held"])
                np.testing.assert_allclose(tr.sim.gaps,26.)
                np.testing.assert_allclose(tr.sim.p, tr.task["handles"], atol=.002)
        self.assertEqual(self.tick,330)
        self.assertTrue(tr.task["done"])
        self.assertFalse(tr.task["held"])
        np.testing.assert_allclose(tr.task["center"], tr.task["goal"], atol=.003)
        np.testing.assert_allclose(tr.sim.gaps,80.)

    def test_independent_analog_jaws(self):
        self.hands()
        for trigger, expected in [((1.,0.), [0.,80.]), ((.5,1.), [40.,0.]),
                                  ((0.,.5), [80.,40.]), ((0.,0.), [80.,80.])]:
            for _ in range(32):
                self.hands(triggers=trigger)
            np.testing.assert_allclose(self.tr.sim.gaps,expected)

    def test_loss_stops_both_and_cancels_jaw_motion(self):
        tr = self.tr
        self.hands()
        self.hands((.01,0.,0.), (1.,1.))
        self.assertTrue(np.all((tr.sim.gaps>0.) & (tr.sim.gaps<80.)))
        q, gaps = tr.sim.q.copy(), tr.sim.gaps.copy()
        raw = sample()
        raw["left"] = {}
        self.feed(raw)
        self.assertIsNone(tr.goal)
        np.testing.assert_array_equal(tr.sim.wanted,gaps)
        self.hands((.1,0.,0.), (1.,1.))
        self.assertIsNone(tr.goal)
        self.hands(grip=False)
        self.hands((.1,0.,0.), (1.,1.))
        self.assertIsNotNone(tr.goal)
        np.testing.assert_allclose(tr.sim.q,q,atol=1e-8)
        np.testing.assert_array_equal(tr.sim.gaps,gaps)

    def test_finger_clearance_exception_never_accepts_overlap(self):
        sim = self.tr.sim
        self.hands()
        for _ in range(32):
            self.hands(triggers=(1.,1.))
        np.testing.assert_allclose(sim.gaps,0.)
        self.assertFalse(sim._check(sim.q))
        # Inject 0.1 mm of penetration only into the diagnostic model.
        # Public set_gaps rejects negative openings, as expected.
        with self.assertRaises(ValueError):
            sim.set_gaps([-.1,0.])
        try:
            for finger in sim.fingers[0]:
                finger[0] = -.00005
            self.assertIn("左臂",sim._check(sim.q))
            self.assertTrue(any(c.dist < -1e-5 and frozenset((c.geom1,c.geom2)) in sim.finger_pairs
                                for c in sim.s.d.contact))
        finally:
            sim.set_gaps([0.,0.])
            self.assertFalse(sim._check(sim.q))

    def test_carry_tracking_loss_preserves_grip_and_updates_hint(self):
        tr = self.tr
        tr.mode = "carry"
        tr.reset()
        for z in np.linspace(0.,-.04,15):
            self.hands((0.,0.,z))
        for i in range(23):
            self.hands((0.,0.,-.04),(1.,1.))
        self.assertTrue(tr.task["held"])
        self.hands((0.,0.,-.035),(1.,1.))
        q, center = tr.sim.q.copy(), tr.task["center"]
        raw = sample()
        raw["right"] = {}
        self.feed(raw)
        self.assertEqual(tr.task["phase"], "paused")
        self.assertEqual(tr.task["hint"], tr.box.state()["hint"])
        self.assertTrue(tr.task["held"])
        self.hands(grip=False)
        self.hands((.20,.08,.05),(1.,1.))
        np.testing.assert_allclose(tr.sim.q,q,atol=1e-8)
        np.testing.assert_allclose(tr.sim.gaps,26.)
        np.testing.assert_allclose(tr.task["center"],center,atol=.002)

    def test_dials_only_roll_and_gauges_both_need_trigger_control(self):
        from scipy.spatial.transform import Rotation
        tr = self.tr
        tr.mode="turn"
        tr.reset()
        initial=tr.sim.p.copy()
        self.hands()
        for i in range(70):
            raw=sample()
            for k,sign in (("left",1),("right",-1)):
                raw[k]["pose"][3:]=Rotation.from_euler("z",sign*20*min(i/15,1.),degrees=True).as_quat().tolist()
                raw[k]["pose"][2]+=.15
            self.feed(raw)
        self.assertTrue(tr.task["done"],tr.task)
        np.testing.assert_allclose(initial,tr.sim.p,atol=1e-6)
        tr.mode="gauge"
        tr.reset()
        self.hands()
        offsets=np.asarray(tr.task["points"])-tr.sim.p
        for _ in range(60):
            self.hands(offsets)
        self.assertFalse(tr.task["done"])
        for _ in range(60):
            self.hands(offsets,(.64,.36))
        self.assertTrue(tr.task["done"],tr.task)

    def test_fresh_substeps_remain_bounded(self):
        tr=self.tr
        tr.advance(sample(),0)
        before=tr.sim.p.copy()
        tr.advance(sample(-.1,.1),.045)
        self.assertEqual(tr.substeps,2)
        np.testing.assert_allclose(np.linalg.norm(tr.sim.p-before,axis=1),.01,atol=1e-6)
        tr.advance(sample(grip=False),.05)
        self.assertEqual(tr.substeps,0)
        self.assertEqual(tr.budget,0)

    def test_two_targets_require_continuous_dwell(self):
        tr = self.tr
        tr.mode = "targets"
        tr.reset()
        offsets = np.asarray(tr.task["points"])-tr.sim.p
        for k in range(29):
            self.hands(offsets*(k/28))
        # Both centres should be reachable, not just the nearby edge of
        # an 18 mm acceptance sphere clipped by self-clearance.
        np.testing.assert_allclose(tr.sim.p,tr.task["points"],atol=1e-6)
        self.assertFalse(tr.task["done"])
        self.assertIsNotNone(tr.inside)
        self.hands(grip=False)
        self.assertIsNone(tr.inside)
        for _ in range(26):
            self.hands(offsets)
        self.assertFalse(tr.task["done"])
        for _ in range(6):
            self.hands(offsets)
        self.assertTrue(tr.task["done"])
        self.assertLessEqual(max(tr.task["errors_mm"]),18.)


if __name__ == "__main__":
    unittest.main()
