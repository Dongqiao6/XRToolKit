import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from .gate import ReferenceGate

class GateTests(unittest.TestCase):
    def test_release_reanchor_and_loss(self):
        g = ReferenceGate(max_age=.1, max_linear=.003, max_angular=.02)
        p = np.zeros((2,3)); r = np.tile(np.eye(3),(2,1,1))
        def step(t, hands, grips, tracked=True, stamp=None, rot=r):
            return g.update(t, t if stamp is None else stamp, hands, rot, p, r, grips, tracked)
        self.assertIsNone(step(1, p, [True, False]))
        self.assertIsNone(step(1.01, p, [False, False]))
        out = step(1.02, p, [True, False]); np.testing.assert_allclose(out[0], p)
        hand = p.copy(); hand[0,0] = .1
        rotated = r.copy(); rotated[0] = Rotation.from_euler('z', 1).as_matrix()
        out = step(1.03, hand, [True, False], rot=rotated)
        self.assertAlmostEqual(out[0][0,0], .003)
        self.assertAlmostEqual(Rotation.from_matrix(out[1][0]).magnitude(), .02)
        self.assertIsNone(step(1.04, hand, [True, False], tracked=False))
        self.assertIsNone(step(1.05, hand, [True, False]))
        self.assertIsNone(step(1.06, hand, [False, False]))
        out = step(1.07, hand, [True, False]); np.testing.assert_allclose(out[0], p)
        self.assertIsNone(step(1.08, hand, [True, False], stamp=.5))

    def test_invalid_rotation_suspends(self):
        g = ReferenceGate(); p = np.zeros((2,3)); r = np.tile(np.eye(3),(2,1,1)); r[0] *= 2
        self.assertIsNone(g.update(1, 1, p, r, p, r, [False,False]))
        self.assertTrue(g.wait_release)

if __name__ == '__main__': unittest.main()
