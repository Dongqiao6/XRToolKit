"""Check the low-detail observer stream without opening any graphics window."""
import unittest

import numpy as np

from .mini_mesh import mini_bytes
from .teach_model import Sim


class MiniMesh(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = Sim()
        cls.m, cls.d = cls.sim.s.m, cls.sim.s.d
        cls.v = np.frombuffer(mini_bytes(cls.m, cls.d), "<f4").reshape(-1,10)
        cls.ids = cls.v[:,0].astype(int)

    def world(self):
        xyz = self.v[:,1:4].astype(float)
        live = self.ids >= 0
        ids = self.ids[live]
        rot = self.d.xmat[ids].reshape(-1,3,3)
        xyz[live] = (rot @ xyz[live,:,None])[:,:,0] + self.d.xpos[ids]
        return xyz

    def test_geometry_budget_and_winding(self):
        self.assertEqual(set(self.ids), {-1} | set(range(44,53)) | set(range(55,59)) |
                         set(range(60,69)) | set(range(71,75)))
        self.assertTrue(np.isfinite(self.v).all())
        self.assertTrue(np.all(self.ids==self.v[:,0]))
        self.assertLess(len(self.v)//3, 10000)
        self.assertTrue(np.all(self.ids.reshape(-1,3) == self.ids[::3,None]))
        np.testing.assert_allclose(np.linalg.norm(self.v[:,4:7],axis=1),1.,atol=2e-7)
        a,b,c = self.v[:,1:4].reshape(-1,3,3).transpose(1,0,2)
        self.assertTrue((np.sum(np.cross(b-a,c-a)*self.v[::3,4:7],axis=1)>0).all())
        self.assertTrue(np.all((self.v[:,7:10] >= 0) & (self.v[:,7:10] <= 1)))
        for side in ("left","right"):
            housing = self.m.geom(side+"_Link_01_housing")
            self.assertTrue(np.any(np.all(self.v[:,7:10]==housing.rgba[:3],axis=1)))

    def test_motion_and_bounds(self):
        self.sim.reset("left")
        previous = self.world()
        self.sim.reset("right")
        xyz = self.world()
        fixed = self.ids < 0
        np.testing.assert_array_equal(previous[fixed], xyz[fixed])
        np.testing.assert_allclose(xyz[fixed].min(0), [-.475,-.310,0], atol=1e-5)
        np.testing.assert_allclose(xyz[fixed].max(0), [.475,.310,1.683], atol=.0001)
        for i, side in enumerate(("left","right")):
            for finger in ("left","right"):
                bid = self.m.body(f"{side}_finger_{finger}").id
                jaw = self.ids == bid
                np.testing.assert_allclose((xyz[jaw]-previous[jaw]).mean(0),
                                           [0,.1,0],atol=1e-6)
                distance = np.linalg.norm(xyz[jaw]-self.sim.p[i],axis=1)
                self.assertLess(distance.min(),.05)
                self.assertGreater(distance.min(),.038)
        regenerated = np.frombuffer(mini_bytes(self.m,self.d),"<f4").reshape(-1,10)
        np.testing.assert_allclose(regenerated,self.v,atol=1e-6)


if __name__ == "__main__":
    unittest.main()
