"""Local MuJoCo contact fixture for the level two-handle carry exercise.

The payload has three translation DOFs. The teaching arms themselves are
kinematic. Four compliant pad proxies follow the accepted TCP poses. Only
inner-pad-to-handle and box-to-table contacts are modelled. This simplified
exercise does not estimate physical robot forces or handle arbitrary impacts.
"""
import mujoco as mj
import numpy as np


START = np.array([.46, 0., .90])
SIZE = np.array([.16, .52, .12])
OFFSETS = np.array([[0., .25, .10], [0., -.25, .10]])
STEP = .002


def _model():
    # Give the guided pads high effective inertia tangential to the handle
    # and a more compliant normal axis. Gravcomp applies only to the pads.
    pads = []
    for index in range(4):
        mask = 2 if index < 2 else 4
        pads.append(f"""
          <body name="tip{index}" gravcomp="1">
            <joint type="slide" axis="1 0 0" armature="500"/>
            <joint type="slide" axis="0 1 0"/>
            <joint type="slide" axis="0 0 1" armature="500"/>
            <geom name="pad{index}" size=".01 .007 .009" mass="1"
                  contype="{mask}" conaffinity="{mask}"/>
          </body>""")
    # The 28 mm effective handle width includes 1 mm of compliant facing
    # on each side of the 26 mm handle, enough to develop friction under load.
    return mj.MjModel.from_xml_string(f"""
    <mujoco>
      <option timestep="{STEP}" cone="elliptic" impratio="100" gravity="0 0 -9.81"
              iterations="15" tolerance="1e-8"/>
      <default>
        <geom type="box" friction="1.3 0.003 0.0001" solref=".006 1" solimp=".95 .99 .001"/>
      </default>
      <worldbody>
        <geom name="table" size="2 2 .01" pos=".54 0 .83" contype="1" conaffinity="1"
              priority="1" friction=".45 .003 .0001"/>
        <body name="payload" pos=".46 0 .9">
          <joint type="slide" axis="1 0 0"/>
          <joint type="slide" axis="0 1 0"/>
          <joint type="slide" axis="0 0 1"/>
          <geom name="base" size=".08 .26 .06" contype="1" conaffinity="1" mass=".7"/>
          <geom name="left" size=".057 .014 .011" pos="0 .25 .10" mass=".05"
                contype="2" conaffinity="2"/>
          <geom name="right" size=".057 .014 .011" pos="0 -.25 .10" mass=".05"
                contype="4" conaffinity="4"/>
        </body>
        {"".join(pads)}
      </worldbody>
    </mujoco>
    """)


class CarryPhysics:
    def __init__(self):
        self.m = _model()
        self.d = mj.MjData(self.m)
        self.pad_ids = [self.m.geom(f"pad{i}").id for i in range(4)]
        self.table = self.m.geom("table").id
        self.mask = self.m.geom_contype[self.pad_ids].copy()
        self.reset()

    def reset(self):
        mj.mj_resetData(self.m, self.d)
        self.previous = None
        self.elapsed = self.impact_speed = 0.
        self.contact = np.zeros(4, bool)
        self.supported = True
        self._remainder = 0.

    @property
    def center(self):
        return START+self.d.qpos[:3]

    @property
    def velocity(self):
        return self.d.qvel[:3].copy()

    def step(self, tools, gaps, enabled, dt):
        """Drive only pad coordinates. MuJoCo alone integrates the payload.

        The proxy represents each gripper's interior, not its outer casing.
        Disable its collision mask when approaching outside the handle slot,
        so pushing a closed tool through a handle cannot fake a pickup.
        """
        m, d = self.m, self.d
        active = self.mask * np.repeat(enabled, 2)
        m.geom_contype[self.pad_ids] = active
        m.geom_conaffinity[self.pad_ids] = active
        pads = np.repeat(tools, 2, axis=0)
        pads[:,1] += np.repeat(.007+gaps*.0005, 2)*[1,-1,1,-1]
        if self.previous is None:
            self.previous = pads
        budget = np.clip(dt, 0., .060)+self._remainder
        n = max(1, round(budget/STEP))
        self.elapsed = n*STEP
        self._remainder = max(-STEP/2, budget-self.elapsed)
        increment = (pads-self.previous)/n
        vel = (increment/STEP).ravel()
        self.impact_speed = 0.
        for i in range(n):
            d.qpos[3:] = (self.previous+i*increment).ravel()
            d.qvel[3:] = vel
            zspeed = float(d.qvel[2])
            mj.mj_step(m,d)
            if zspeed < -.1 and d.ncon and self.table in d.contact.geom:
                self.impact_speed = max(self.impact_speed, -zspeed)
        self.previous = pads
        d.qpos[3:] = pads.ravel()
        mj.mj_fwdPosition(m, d)
        contacts = d.contact.geom
        self.contact = np.array([g in contacts for g in self.pad_ids])
        self.supported = self.table in contacts
