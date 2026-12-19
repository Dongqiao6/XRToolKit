"""Level-box exercise driven by bilateral finger contacts and table support."""
import numpy as np

from .carry_physics import CarryPhysics, START, SIZE, OFFSETS
from .pair import FRAMES


GOAL = np.array([.62, 0., .90])
CAPTURE_M = .016
PLACE_XY_M = .020
SETTLE_S = .20


class BoxTask:
    """Automatically guide fingers into a nearby slot. The payload is dynamic."""

    def __init__(self):
        self.world = CarryPhysics()
        self.reset()

    def reset(self):
        self.world.reset()
        self.held = self.done = self.lifted = False
        self._anchor = None
        self._seated = np.zeros(2, bool)
        self._settle = 0.
        self._previous_gaps = np.full(2,80.)
        self._drop_hint = 0.
        self.command = None
        self._set("align", "双手下移约 4 cm，对准把手")

    @property
    def center(self):
        return self.world.center

    def _set(self, phase, hint):
        self.phase, self.hint = phase, hint
        return hint

    def state(self):
        return dict(center=self.center.tolist(), size=SIZE.tolist(), goal=GOAL.tolist(),
                    handles=(self.center+OFFSETS).tolist(), held=self.held, done=self.done,
                    phase=self.phase, hint=self.hint, lifted=self.lifted,
                    command_m=None if self.command is None else self.command.tolist(),
                    physics="mujoco_level_payload", contacts=self.world.contact.tolist(),
                    supported=self.world.supported, velocity=self.world.velocity.tolist(),
                    settled_s=round(self._settle,3), impact_m_s=round(self.world.impact_speed,3))

    def _follow(self, sim, p, gaps):
        if not self.held:
            # Start centering only after reaching an open slot. Approaching a
            # handle with a closed hand requires reopening it first.
            handles = self.center+OFFSETS
            aligned = np.linalg.norm(sim.p-handles,axis=1) <= CAPTURE_M
            closing = gaps < self._previous_gaps-1e-5
            self._seated |= aligned & closing & (self._previous_gaps>45.)
            self._seated &= (gaps<79.) & aligned
            self.command = p.copy()
            assist = self._seated & ((gaps<28.) | (np.linalg.norm(p-handles,axis=1)<.04))
            self.command[assist] = handles[assist]
            msg = sim.step(self.command, FRAMES, "free")
            return msg if msg!="双臂跟随" else None
        if self._anchor is None:
            self._anchor = p.mean(0), sim.p.copy()
        hand0, tools0 = self._anchor
        delta = p.mean(0)-hand0
        # Prevent pushing both grippers into the support surface.
        delta[2] = max(delta[2], START[2]+OFFSETS[0,2]-tools0[:,2].mean())
        q0 = sim.q.copy()
        self.command = tools0+delta
        msg = sim.step(self.command, FRAMES, "free")
        moved = sim.p-tools0
        if (msg != "双臂跟随" or np.linalg.norm(moved[0]-moved[1]) > 1e-5
                or np.max(np.abs(sim.r-FRAMES)) > 1e-5):
            # Reject a one-sided advance while the pair holds a common load.
            sim.s.fk(q0)
            sim.s.collision()
            sim._accept(q0)
            return msg if msg!="双臂跟随" else "两臂相对位姿受限"
        return None

    def advance(self, sim, goal, gaps, dt=1/60):
        """A missing goal pauses the entire exercise, including simulated time."""
        self.command = None
        if goal is None:
            if self.done:
                return self.hint
            self._anchor = None
            return self._set("paused", "已暂停，保持夹持" if self.held else "握住双侧 Grip 继续")
        p = np.asarray(goal[0],dtype=float)
        gaps = np.asarray(gaps,dtype=float)
        if (p.shape!=(2,3) or gaps.shape!=(2,) or not np.isfinite(p).all()
                or not np.isfinite(gaps).all() or np.any((gaps<0.) | (gaps>80.001))
                or not np.isfinite(dt)):
            self._anchor = None
            return self._set("paused", "输入无效，已暂停")
        if self.done:
            # The settled payload stays at its scored pose. Both arms can
            # withdraw independently under the usual IK and collision guards.
            self.command = p.copy()
            msg = sim.step(p, FRAMES, "free")
            if msg != "双臂跟随":
                return msg
            return self._set("done","搬运完成 · 可撤回双手，松握后按 B 重试")
        reason = self._follow(sim, p, gaps)
        error = np.linalg.norm(sim.p-(self.center+OFFSETS),axis=1)
        # Let go as soon as the trigger opens beyond the handle, including
        # during a drop. Do not drag the operator's hands down with the box.
        self._seated &= (gaps<=28.) | (gaps<=self._previous_gaps+1e-5)
        self._previous_gaps = gaps.copy()
        # Only the inside faces interact. Actual pinching requires four
        # independent MuJoCo contact pairs, even with the centering assist.
        enabled = self._seated & ((error<.004) | self.held)
        self.world.step(sim.p,gaps,enabled,dt)
        pads = self.world.contact.reshape(2,2)
        pinched = pads.all(axis=1)
        if pinched.all() and not self.held:
            self._anchor = p.mean(0), sim.p.copy()
        # A lateral acceleration can briefly unload the trailing pad.
        # Require contact at both handles throughout, and all four pads
        # at pickup. Releasing either trigger always ends shared control.
        self.held = bool(pinched.all() or
                         (self.held and pads.any(axis=1).all() and np.all(gaps<28.)))
        if not self.held:
            self._anchor = None
        if self.world.impact_speed>.65 and self.lifted:
            self._drop_hint = .8
            self.lifted = False
        clearance = self.center[2]-START[2]
        if self.held and not self.world.supported and clearance>.005:
            self.lifted = True
            self._drop_hint = 0.
        distance = np.linalg.norm((self.center-GOAL)[:2])
        on_target = distance <= PLACE_XY_M
        stable = (self.world.supported and not self.world.contact.any()
                  and np.linalg.norm(self.world.velocity)<.015)
        if self.lifted and on_target and stable:
            self._settle += self.world.elapsed
            if self._settle+1e-8 >= SETTLE_S:
                self.done = True
                return self._set("done","搬运完成 · 箱子已在目标框落稳")
            return self._set("settling","已落在框中，等待箱体静止")
        self._settle = 0.
        if reason:
            return self._set("blocked",reason)
        if self.held:
            if not self.lifted:
                return self._set("lift","已夹持 · 扣住扳机，一起向上抬")
            if not on_target:
                return self._set("transfer",f"保持夹紧，移到目标框上方 · 还差 {distance*100:.1f} cm")
            if not self.world.supported and clearance>.003:
                return self._set("lower",f"位置已对准，下放约 {clearance*100:.1f} cm")
            return self._set("place","已到位，缓松两侧扳机")
        if pinched.any():
            if self.lifted and on_target and self.world.supported:
                return self._set("opening","已到位，松开另一侧扳机")
            side = "右" if pinched[0] else "左"
            return self._set("ready",side+"爪未夹紧 · 对准后扣住两侧扳机")
        if self._drop_hint>0.:
            self._drop_hint -= self.world.elapsed
            return self._set("dropped","落地过快，请重新夹起再放低")
        if stable and not on_target:
            self.lifted = False
        if self.lifted and not self.world.supported:
            return self._set("settling","已松开，等待箱体着地")
        if (gaps<40.).any():
            if (self._seated | (gaps>=40.)).all():
                return self._set("ready","夹爪正在对中，请继续扣紧扳机")
            return self._set("missed","把手未入爪，松开扳机重新对准")
        aligned = np.linalg.norm(sim.p-(self.center+OFFSETS),axis=1)<=CAPTURE_M
        if aligned.all():
            return self._set("ready","已对准 · 缓扣到底并保持扳机")
        side = "双手" if not aligned.any() else ("右手" if aligned[0] else "左手")
        return self._set("align",side+"对准把手，扳机先松开")
