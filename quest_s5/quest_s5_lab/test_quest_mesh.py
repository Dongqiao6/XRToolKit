"""Headless checks of the WebXR vertex stream against live MuJoCo transforms."""
import json
from pathlib import Path
import shutil
import subprocess
import unittest

import mujoco as mj
import numpy as np

import jaka_s5_sim as s5
from .quest_mesh import mesh_bytes


class QuestMesh(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = s5.load_model()
        cls.v = np.frombuffer(mesh_bytes(cls.m), dtype="<f4").reshape(-1,10)

    def test_layout_and_materials(self):
        m, v = self.m, self.v
        self.assertEqual(len(v)%3, 0)
        self.assertTrue(np.isfinite(v).all())
        ids = set(v[:,0].astype(int))
        self.assertEqual(ids, set(range(44,53)) | set(range(55,59)) |
                         set(range(60,69)) | set(range(71,75)))
        self.assertTrue(np.all(v[:,0] == v[:,0].astype(int)))
        np.testing.assert_allclose(np.linalg.norm(v[:,4:7], axis=1), 1., atol=2e-7)
        self.assertTrue(np.all((v[:,7:10] >= 0.) & (v[:,7:10] <= 1.)))
        tri = v.reshape(-1,3,10)
        self.assertTrue(np.all(tri[:,:,0]==tri[:,:1,0]))
        for side in ("left", "right"):
            g = m.geom(f"{side}_Link_01_housing")
            self.assertTrue(np.any(np.all(v[:,7:10] == g.rgba[:3], axis=1)))

    def test_world_coordinates(self):
        m, v = self.m, self.v
        d = mj.MjData(m)
        s5.reset(m, d)
        d.joint("left_joint_3").qpos[0] -= .25
        d.joint("right_joint_5").qpos[0] += .38
        mj.mj_forward(m,d)
        cursor = 0
        for g in range(m.ngeom):
            b = m.geom_bodyid[g]
            if m.geom_group[g] != 2 or not 44 <= b <= 75:
                continue
            kind = m.geom_type[g]
            if kind == mj.mjtGeom.mjGEOM_MESH:
                i = m.geom_dataid[g]
                first = m.mesh_faceadr[i]
                rows = m.mesh_face[first:first+m.mesh_facenum[i]]
                expected = m.mesh_vert[m.mesh_vertadr[i]+rows.ravel()]
                count = len(expected)
            elif kind == mj.mjtGeom.mjGEOM_BOX:
                count = 36
            else:
                radius = m.geom_size[g,0]
                count = 12*(48 if radius >= .02 else (24 if radius >= .005 else 12))
            chunk = v[cursor:cursor+count]
            cursor += count
            self.assertTrue(np.all(chunk[:,0] == b))
            self.assertTrue(np.all(chunk[:,7:10] == m.geom_rgba[g,:3]))
            xyz = chunk[:,1:4] @ d.xmat[b].reshape(3,3).T + d.xpos[b]
            local = (xyz-d.geom_xpos[g]) @ d.geom_xmat[g].reshape(3,3)
            if kind == mj.mjtGeom.mjGEOM_MESH:
                np.testing.assert_allclose(local, expected, atol=1e-7, rtol=0)
            else:
                if kind == mj.mjtGeom.mjGEOM_BOX:
                    self.assertLess(np.max(abs(abs(local)-m.geom_size[g])), 1e-7)
                else:
                    radii = np.linalg.norm(local[:,:2], axis=1)
                    self.assertLess(np.max(np.minimum(radii, abs(radii-radius))), 1e-7)
                    np.testing.assert_allclose(abs(local[:,2]), m.geom_size[g,1], atol=1e-7)
                a,b,c = chunk[:,1:4].reshape(-1,3,3).transpose(1,0,2)
                self.assertTrue((np.sum(np.cross(b-a,c-a)*chunk[::3,4:7],axis=1)>0).all())
        self.assertEqual(cursor, len(v))

    @unittest.skipUnless(shutil.which("node"), "Optional Node check of WebXR coordinate transforms")
    def test_stereo_joint_centres_and_entry_yaw(self):
        """Check full-scale shoulders and project the two TCPs for both eyes."""
        from .teach_model import Sim
        script = """
        global.window={};
        require('./xr_arms.js');
        const poses=[0,1.3,-2.1].map(yaw=>{
          const c=Math.cos(yaw),s=Math.sin(yaw);
          const f=window.baseFrame([c,0,-s,0,0,1,0,0,s,0,c,0,.12,1.48,-.36,1]);
          return [yaw,f.align,Array.from(f.model)];
        });
        console.log(JSON.stringify(poses));
        """
        output=subprocess.check_output([shutil.which("node"),"-e",script],
                                       cwd=Path(__file__).parent,timeout=6)
        entries=json.loads(output)
        sim=Sim()
        pitch=.75
        for case in ("center","left","right"):
            sim.reset(case)
            xyz=sim.s.d.xpos[44:76]
            for yaw,align,model in entries:
                np.testing.assert_allclose(align,[np.sin(-yaw/2),np.cos(-yaw/2)])
                mat=np.array(model).reshape(4,4).T
                local=xyz @ mat[:3,:3].T + mat[:3,3] - [.12,1.48,-.36]
                c,s=np.cos(yaw),np.sin(yaw)
                right,up,back=(local @ [[c,0,s],[0,1,0],[-s,0,c]]).T
                np.testing.assert_allclose(right,-xyz[:,1],atol=1e-6)
                np.testing.assert_allclose(up,xyz[:,2]-1.49,atol=1e-6)
                np.testing.assert_allclose(back,.078-xyz[:,0],atol=1e-6)
                np.testing.assert_allclose(mat[:3,:3].T @ mat[:3,:3], np.eye(3),atol=1e-6)
                for y in (.215, -.215):
                    shoulder=mat @ [-.030,y,1.304,1.]
                    self.assertAlmostEqual(shoulder[1]-1.48,-.186,places=6)
                    self.assertAlmostEqual((shoulder[0]-.12)*s+(shoulder[2]+.36)*c,.108,places=6)
                right,up,back=(v[[15,31]] for v in (right,up,back))
                depth=-np.sin(pitch)*up-np.cos(pitch)*back
                self.assertGreater(min(depth),.028)
                vertical=np.cos(pitch)*up-np.sin(pitch)*back
                self.assertLess(max(abs(1.07*vertical/depth)),1.)
                for side in (-.032,.032):
                    self.assertLess(max(abs((right-side)*1.07*1320/1680/depth)),1.)


if __name__ == "__main__":
    unittest.main()
