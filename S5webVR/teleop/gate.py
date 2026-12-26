"""Offline reference gate. No SDK access; not a robot safety controller.

All poses are common-frame metres and rotation matrices, left then right.
A fresh measured pose is required on every update. Any loss suspends both
hands; both grips must be released before a new takeover can be anchored.
"""
import numpy as np
from scipy.spatial.transform import Rotation


class ReferenceGate:
    def __init__(self, max_age=0.1, max_linear=0.003, max_angular=0.02):
        if not all(np.isfinite(x) and x > 0 for x in (max_age, max_linear, max_angular)):
            raise ValueError('limits must be finite and positive')
        self.max_age, self.max_linear, self.max_angular = max_age, max_linear, max_angular
        self.suspend()

    def suspend(self):
        self.wait_release = True
        self.anchors = [None, None]
        self.last = None
        self.last_time = None

    @staticmethod
    def _poses(p, r):
        p, r = np.asarray(p, float), np.asarray(r, float)
        if p.shape != (2, 3) or r.shape != (2, 3, 3) or not np.isfinite(p).all() or not np.isfinite(r).all():
            raise ValueError('invalid poses')
        if any(not np.allclose(x.T @ x, np.eye(3), atol=1e-5) or abs(np.linalg.det(x)-1) > 1e-5 for x in r):
            raise ValueError('invalid rotation')
        return p, r

    def update(self, now, feedback_time, hand_p, hand_r, measured_p, measured_r, grips, tracked=True):
        try:
            hp, hr = self._poses(hand_p, hand_r)
            mp, mr = self._poses(measured_p, measured_r)
            if len(grips) != 2 or any(type(g) not in (bool, np.bool_) for g in grips):
                raise ValueError('invalid grips')
            if (not tracked or not np.isfinite(now) or not np.isfinite(feedback_time)
                or now < feedback_time or now-feedback_time > self.max_age
                or (self.last_time is not None and (now <= self.last_time or now-self.last_time > self.max_age))):
                raise ValueError('stale input or feedback')
        except (ValueError, TypeError):
            self.suspend()
            return None
        self.last_time = now
        if self.wait_release:
            if not any(grips):
                self.wait_release = False
            self.last = (mp.copy(), mr.copy())
            return None
        out_p, out_r = mp.copy(), mr.copy()
        previous_p, previous_r = self.last if self.last is not None else (mp, mr)
        for i, grip in enumerate(grips):
            if not grip:
                self.anchors[i] = None
                continue
            if self.anchors[i] is None:
                self.anchors[i] = (hp[i].copy(), hr[i].copy(), mp[i].copy(), mr[i].copy())
                continue
            ph, rh, pt, rt = self.anchors[i]
            desired_p = pt + hp[i] - ph
            desired_r = hr[i] @ rh.T @ rt
            delta = desired_p - previous_p[i]
            length = np.linalg.norm(delta)
            out_p[i] = previous_p[i] + delta * min(1., self.max_linear / max(length, 1e-15))
            rot = Rotation.from_matrix(desired_r @ previous_r[i].T).as_rotvec()
            angle = np.linalg.norm(rot)
            out_r[i] = Rotation.from_rotvec(rot * min(1., self.max_angular / max(angle, 1e-15))).as_matrix() @ previous_r[i]
        self.last = (out_p.copy(), out_r.copy())
        return out_p, out_r
