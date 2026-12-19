"""Fail-closed clutch gate for WebXR input destined for hardware."""
from XRToolKit.VR_safe.src.vr_safe_teleop.vr_safe_teleop.xrt_adapter import raw_pose_is_valid


class RobotGate:
    def __init__(self, timeout=0.25):
        self.timeout = timeout
        self.last = None
        self.wait_release = True
        self.triggers = [0.0, 0.0]

    def accept(self, hands, now, enabled):
        sides = ('left', 'right')
        valid = enabled and all(raw_pose_is_valid(hands.get(s, {}).get('pose', ())) for s in sides)
        if self.last is not None and (now < self.last or now - self.last >= self.timeout):
            self.wait_release = True
        self.last = now if valid else None
        if not valid:
            self.wait_release = True
            return {s: {'grip': 0.0, 'trigger': self.triggers[i]} for i, s in enumerate(sides)}
        if any(hands[s].get('regrip') is True for s in sides):
            self.wait_release = True
        if all(hands[s].get('grip', 0.0) < 0.4 for s in sides):
            self.wait_release = False
        result = {}
        for i, side in enumerate(sides):
            hand = hands[side].copy()
            if self.wait_release or hand.get('regrip') is True or hand.get('grip', 0.0) < 0.4:
                hand['grip'] = 0.0
                hand['trigger'] = self.triggers[i]
            else:
                self.triggers[i] = hand.get('trigger', 0.0)
            result[side] = hand
        return result
