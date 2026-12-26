"""Pure validation, freshness and coordinate mapping for the WebXR bridge."""
from dataclasses import dataclass
import math

SIDES = ('left', 'right')
INPUT_TOPIC = '/s5webvr/input'
INPUT_FRAME = 'robot_base'
MAX_INT32 = (1 << 31) - 1
INPUT_MAX_AGE = .20
FEEDBACK_MAX_AGE = .25
DUPLICATE = object()


def number(value):
    return type(value) in (int, float) and -math.inf < value < math.inf


def transform_pose(pose):
    if not isinstance(pose, (list, tuple)) or len(pose) != 7 or not all(map(number, pose)):
        raise ValueError('invalid pose')
    x, y, z, qx, qy, qz, qw = pose
    if any(abs(v) > 20 for v in pose):
        raise ValueError('invalid pose bounds')
    norm = math.hypot(qx, qy, qz, qw)
    if not .9 <= norm <= 1.1 or math.hypot(x, y, z) > 20.:
        raise ValueError('invalid pose bounds')
    # XR right/up/back -> -Y/+Z/-X. For a proper basis rotation the vector
    # part of a quaternion transforms like a direction; its scalar is invariant.
    return [-float(z), -float(x), float(y), -qz/norm, -qx/norm, qy/norm, qw/norm]


@dataclass(frozen=True)
class PairedInput:
    session: int
    seq: int
    received_ns: int
    poses: tuple
    grips: tuple
    allow: bool
    epoch: int
    clutches: tuple

    @property
    def axes(self):
        return [*self.poses[0], *self.poses[1], *self.grips]


class BridgeGate:
    """Require both physical grips released after a loss of control permission."""

    def __init__(self, max_age=INPUT_MAX_AGE):
        self.max_age = max_age
        self.session = None
        self.seq = 0
        self.wait_release = True
        self.last_receive = None
        self.web_epoch = None
        self.epoch = 1
        self.clutches = (1, 1)

    def suspend(self):
        if not self.wait_release:
            self.epoch += 1
        self.wait_release = True

    def update(self, snapshot, now, dependencies_fresh):
        try:
            if not isinstance(snapshot, dict):
                raise ValueError('required stream unavailable')
            ns = snapshot['received_monotonic_ns']
            if type(ns) is not int or not 0 < ns or not 0 <= now-ns/1e9 <= self.max_age:
                raise ValueError('stale input')
            session, seq, web_epoch = (snapshot[k] for k in ('session', 'seq', 'loss_epoch'))
            if any(type(v) is not int or v <= 0 for v in (session, seq, web_epoch)):
                raise ValueError('invalid session, sequence or epoch')
            if session != self.session:
                self.suspend()
                self.session, self.seq, self.last_receive, self.web_epoch = session, 0, None, None
            if seq < self.seq:
                raise ValueError('reordered input')
            if web_epoch != self.web_epoch:
                self.suspend()
                self.web_epoch = web_epoch
            if not dependencies_fresh or snapshot.get('armed') is not True:
                self.suspend()
                self.seq, self.last_receive = seq, ns
                return None
            if seq == self.seq:
                # Do not refresh the lease or requalify a used release sample
                # after a dependency recovered.
                return None if self.wait_release else DUPLICATE
            if self.last_receive is not None and not 0 < (ns-self.last_receive)/1e9 <= self.max_age:
                self.suspend()
            self.seq, self.last_receive = seq, ns
            hands = snapshot['hands']
            poses = tuple(transform_pose(hands[side]['pose']) for side in SIDES)
            grips = tuple(hands[side]['grip'] for side in SIDES)
            if not all(number(value) and 0 <= value <= 1 for value in grips):
                raise ValueError('invalid grips')
            clutches = tuple(snapshot['clutch_epochs'])
            if len(clutches) != 2 or any(type(v) is not int or not 0 < v <= MAX_INT32 for v in clutches):
                raise ValueError('invalid clutch epochs')
            self.clutches = clutches
            if self.wait_release and (grips[0] < .4 and grips[1] < .4):
                self.wait_release = False
            return PairedInput(session, seq, ns, poses,
                               (0., 0.) if self.wait_release else tuple(map(float, grips)),
                               not self.wait_release, self.epoch, clutches)
        except (ValueError, TypeError, KeyError, IndexError):
            self.suspend()
            return None


class ArmFeedback:
    """A duplicate ROS message does not extend the measured-frame lease."""

    def __init__(self):
        self.frame_ns = 0
        self.data = None
        self.valid = False
        self.loss_epoch = 0

    def age(self, now):
        return (now-self.frame_ns)/1e9 if self.frame_ns else None

    def fresh(self, now):
        age = self.age(now)
        return self.valid and age is not None and 0 <= age <= FEEDBACK_MAX_AGE

    def accept(self, data, now):
        valid = isinstance(data, dict) and data.get('valid') is True
        if valid:
            for name, size in [('position_mm', 3), ('rpy_rad', 3), ('joint_rad', 6), ('wrench', 6)]:
                values = data.get(name)
                if not isinstance(values, list) or len(values) != size or not all(map(number, values)):
                    valid = False
                    break
        stamp = data.get('frame_monotonic_ns') if valid else None
        if self.valid and not self.fresh(now):
            self.valid = False
            self.loss_epoch += 1
        if type(stamp) is int and stamp > self.frame_ns and 0 <= (now-stamp)/1e9 <= FEEDBACK_MAX_AGE:
            self.frame_ns, self.data, self.valid = stamp, data, True
        elif stamp is None or stamp != self.frame_ns:
            if self.valid:
                self.loss_epoch += 1
            self.valid = False
            self.data = data if isinstance(data, dict) else None
