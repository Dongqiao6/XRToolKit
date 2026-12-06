"""Nonblocking task and pause interlock. All positions are TCP mm or radians."""

import math
from dataclasses import dataclass
from enum import Enum

Vec3 = tuple[float, float, float]
ZERO = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Arm:
    tcp_seq: int
    tcp_at: float
    xyz: Vec3
    rpy: Vec3
    linear_mm_s: float
    angular_rad_s: float
    status_at: float
    healthy: bool
    force_seq: int
    force_at: float
    force: Vec3


@dataclass(frozen=True)
class Base:
    seq: int
    at: float
    vx: float
    vy: float
    wz: float
    healthy: bool


@dataclass(frozen=True)
class Hand:
    at: float
    xyz: Vec3


@dataclass(frozen=True)
class Operator:
    joy_at: float
    source_at: float
    source_ok: bool
    grip_left: bool
    grip_right: bool
    base_vx: float
    base_wz: float
    left: Hand | None
    right: Hand | None


@dataclass(frozen=True)
class Vision:
    epoch: str
    seq: int
    at: float
    state: str
    reason: str = ""


@dataclass(frozen=True)
class View:
    epoch: str
    seq: int
    at: float


@dataclass(frozen=True)
class Feedback:
    left: Arm | None = None
    right: Arm | None = None
    base: Base | None = None
    operator: Operator | None = None
    vision: Vision | None = None
    view: View | None = None
    interlock: str = ""


@dataclass(frozen=True)
class Output:
    left: Vec3
    right: Vec3
    base_vx: float
    base_wz: float
    session: int
    arm_active: bool


class Stage(str, Enum):
    READY = "READY"
    DRIVE_TO_PICK = "DRIVE_TO_PICK"
    PICK_ALIGN = "PICK_ALIGN"
    CLAMP = "CLAMP"
    LIFT = "LIFT"
    DRIVE_TO_PLACE = "DRIVE_TO_PLACE"
    PLACE_ALIGN = "PLACE_ALIGN"
    SUPPORTED = "SUPPORTED"
    RELEASE = "RELEASE"
    RELEASE_SETTLE = "RELEASE_SETTLE"
    DONE = "DONE"


DRIVING = {Stage.DRIVE_TO_PICK, Stage.DRIVE_TO_PLACE}
ALIGNING = {Stage.PICK_ALIGN, Stage.PLACE_ALIGN}
AUTOMATIC = {Stage.CLAMP, Stage.LIFT, Stage.RELEASE, Stage.RELEASE_SETTLE}


@dataclass(frozen=True)
class Settings:
    commissioned: bool = False
    tcp_age_s: float = 0.20
    status_age_s: float = 1.4
    force_age_s: float = 0.18
    base_age_s: float = 0.35
    joy_age_s: float = 0.25
    tracking_age_s: float = 0.25
    visual_age_s: float = 0.35
    stop_window_s: float = 0.35
    stop_timeout_s: float = 2.0
    clear_window_s: float = 0.65
    arm_stop_mm_s: float = 1.0
    arm_stop_rad_s: float = 0.025
    base_stop_m_s: float = 0.012
    base_stop_rad_s: float = 0.025
    arm_speed_mm_s: float = 5.0
    arm_gain: float = 1.2
    arm_deadband_mm: float = 3.0
    hand_move_limit_mm: float = 50.0
    base_speed_m_s: float = 0.04
    base_turn_rad_s: float = 0.12
    base_accel_m_s2: float = 0.07
    base_turn_accel_rad_s2: float = 0.30
    neutral_axis: float = 0.12
    tare_s: float = 0.7
    tare_range_n: float = 1.0
    force_signs: tuple[int, int] = (1, -1)
    force_frame: str = "tool"
    min_gap_mm: float = 180.0
    max_gap_mm: float = 340.0
    clamp_travel_mm: float = 32.0
    contact_n: float = 1.5
    target_n: float = 12.0
    slip_n: float = 8.0
    max_n: float = 20.0
    max_force_delta_n: float = 30.0
    max_imbalance_n: float = 6.0
    max_carry_gap_drift_mm: float = 3.0
    clamp_speed_mm_s: float = 0.8
    clamp_timeout_s: float = 25.0
    stable_n_s: float = 0.5
    lift_mm: float = 12.0
    lift_speed_mm_s: float = 2.0
    lift_timeout_s: float = 14.0
    lift_sync_mm: float = 2.0
    release_speed_mm_s: float = 1.0
    release_timeout_s: float = 12.0
    release_gap_mm: float = 8.0
    release_n: float = 0.7
    workspace_left: tuple[Vec3, Vec3] = ((0, -1000, -1000), (1000, 1000, 1000))
    workspace_right: tuple[Vec3, Vec3] = ((0, -1000, -1000), (1000, 1000, 1000))
    place_z_mm: tuple[float, float] = (-1000.0, 1000.0)

    def __post_init__(self):
        if type(self.commissioned) is not bool:
            raise ValueError("commissioned must be a boolean")
        for key, default in type(self).__dataclass_fields__.items():
            if type(default.default) is float:
                value = getattr(self, key)
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError(f"{key} must be positive and finite")
        if tuple(self.force_signs) not in ((1, -1), (-1, 1)):
            raise ValueError("force_signs must be the measured opposing signs")
        if self.force_frame not in ("tool", "base"):
            raise ValueError("force_frame must be tool or base")
        if not 0 < self.release_n < self.contact_n < self.slip_n < self.target_n < self.max_n:
            raise ValueError("force thresholds out of order")
        if self.stop_timeout_s <= self.stop_window_s or self.neutral_axis >= 0.5:
            raise ValueError("invalid stop timing or neutral deadband")
        if self.min_gap_mm >= self.max_gap_mm or self.lift_sync_mm >= self.lift_mm:
            raise ValueError("invalid gap or lift geometry")
        for bounds in (self.workspace_left, self.workspace_right, self.place_z_mm):
            if len(bounds) != 2:
                raise ValueError("bounds require lower and upper endpoints")
            lower, upper = bounds
            if not isinstance(lower, (tuple, list)):
                lower, upper = (lower,), (upper,)
                expected_size = 1
            else:
                expected_size = 3
            if (not finite(lower, expected_size) or not finite(upper, expected_size)
                    or any(a >= b for a, b in zip(lower, upper))):
                raise ValueError("bounds require finite ordered coordinates")


def finite(values, count):
    return len(values) == count and all(math.isfinite(value) for value in values)


def fresh(at, now, limit):
    return 0 <= now - at <= limit


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def scale(vector, factor):
    return tuple(value * factor for value in vector)


def clip(value, limit):
    return max(-limit, min(limit, value))


def rotated(vector, rpy):
    roll, pitch, yaw = rpy
    x, y, z = vector
    y, z = math.cos(roll) * y - math.sin(roll) * z, math.sin(roll) * y + math.cos(roll) * z
    x, z = math.cos(pitch) * x + math.sin(pitch) * z, -math.sin(pitch) * x + math.cos(pitch) * z
    return (math.cos(yaw) * x - math.sin(yaw) * y, math.sin(yaw) * x + math.cos(yaw) * y, z)


class Window:
    """Dwell across at least three distinct samples from every participating source."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.key = None
        self.first = self.last = 0.0
        self.count = 0

    def observe(self, ok, key, at):
        if not ok:
            self.reset()
            return
        if self.key is not None and (at <= self.last or any(a <= b for a, b in zip(key, self.key))):
            return
        if self.key is None:
            self.first = at
        self.key = key
        self.last = at
        self.count += 1

    def ready(self, seconds, samples=3):
        return self.count >= samples and self.last - self.first >= seconds


class Controller:
    def __init__(self, settings: Settings, session_seed: int):
        self.s = settings
        self.session = session_seed
        self.stage = Stage.READY
        self.started = False
        self.arm_active = False
        self.paused_at = None
        self.pause_reason = ""
        self.blocker = ""
        self.notice = ""
        self.recovery_required = False
        self.output_ready_at = 0.0
        self.entered_at = 0.0
        self.contact_possible = False
        self.clamped_gap = None
        self.tare = None
        self.tare_samples = None
        self.phase_gap = None
        self.lift_start = None
        self.arm_reference = None
        self.drive_grip = False
        self.drive_command = (0.0, 0.0)
        self.drive_at = 0.0
        self.neutral_seen = False
        self.vision_epochs = None
        self.clear = Window()
        self.stopped = Window()
        self.force_window = Window()

    def force_data(self, feedback):
        left, right = feedback.left, feedback.right
        if left is None or right is None:
            return None, None, None, None
        axis = sub(right.xyz, left.xyz)
        gap = math.hypot(*axis)
        if self.tare is None or gap <= 1e-6:
            return gap, None, None, None
        axis = scale(axis, 1.0 / gap)
        deltas = [sub(arm.force, zero) for arm, zero in zip((left, right), self.tare)]
        if self.s.force_frame == "tool":
            deltas = [rotated(delta, arm.rpy) for delta, arm in zip(deltas, (left, right))]
        normals = tuple(sign * sum(x*y for x, y in zip(axis, delta))
                        for sign, delta in zip(self.s.force_signs, deltas))
        return gap, axis, normals, max(math.hypot(*delta) for delta in deltas)

    def safety_problem(self, f, now):
        s = self.s
        if not s.commissioned:
            return "NOT_COMMISSIONED"
        if f.interlock:
            return f.interlock
        if f.vision is None or f.vision.state != "CLEAR":
            return f"INTRUSION: {f.vision.reason}" if f.vision and f.vision.state == "OCCUPIED" else (
                f"VISION_UNKNOWN: {f.vision.reason}" if f.vision else "VISION_MISSING")
        if not fresh(f.vision.at, now, s.visual_age_s) or f.vision.seq <= 0:
            return "VISION_STALE"
        if f.view is None or f.view.seq <= 0 or not fresh(f.view.at, now, s.visual_age_s):
            return "VIEW_MISSING_OR_STALE"
        for name, arm in (("LEFT", f.left), ("RIGHT", f.right)):
            if arm is None or not arm.healthy or not fresh(arm.status_at, now, s.status_age_s):
                return f"{name}_ARM_UNHEALTHY"
            if not fresh(arm.tcp_at, now, s.tcp_age_s) or not finite(arm.xyz + arm.rpy, 6):
                return f"{name}_TCP_STALE_OR_INVALID"
            if not fresh(arm.force_at, now, s.force_age_s) or not finite(arm.force, 3):
                return f"{name}_FORCE_STALE_OR_INVALID"
        if f.base is None or not f.base.healthy or not fresh(f.base.at, now, s.base_age_s):
            return "BASE_UNHEALTHY"
        op = f.operator
        if (op is None or not op.source_ok or not fresh(op.source_at, now, s.tracking_age_s)
                or not fresh(op.joy_at, now, s.joy_age_s)
                or not finite((op.base_vx, op.base_wz), 2)):
            return "OPERATOR_INPUT_STALE"
        active_arm_input = self.stage in ALIGNING and op.grip_right
        if active_arm_input and (op.right is None or not fresh(op.right.at, now, s.tracking_age_s)
                                 or not finite(op.right.xyz, 3)):
            return "RIGHT_TRACKING_LOST"
        if not all(limit[0] <= value <= limit[1] for arm, bounds in
                   ((f.left, s.workspace_left), (f.right, s.workspace_right))
                   for value, limit in zip(arm.xyz, zip(*bounds))):
            return "TCP_OUTSIDE_COMMISSIONED_WORKSPACE"
        return ""

    def payload_problem(self, gap, normals, force_delta):
        s = self.s
        if gap is None or not s.min_gap_mm <= gap <= s.max_gap_mm:
            return "GAP_OUTSIDE_LIMIT"
        if normals is None:
            return "FORCE_BASELINE_MISSING" if self.contact_possible else ""
        if max(normals) >= s.max_n or force_delta >= s.max_force_delta_n:
            return "FORCE_LIMIT"
        if self.stage in {Stage.LIFT, Stage.DRIVE_TO_PLACE, Stage.PLACE_ALIGN, Stage.SUPPORTED}:
            if min(normals) < s.slip_n or abs(normals[0] - normals[1]) > s.max_imbalance_n:
                return "LOAD_HOLD_UNCONFIRMED"
            if abs(gap - self.clamped_gap) > s.max_carry_gap_drift_mm:
                return "CARRY_GAP_DRIFT"
        return ""

    def stop_observation(self, f, now):
        s = self.s
        arms = (f.left, f.right)
        start = self.paused_at if self.paused_at is not None else self.entered_at
        valid = all(arm is not None and arm.tcp_at > start and fresh(arm.tcp_at, now, s.tcp_age_s)
                    and 0 <= arm.linear_mm_s <= s.arm_stop_mm_s
                    and 0 <= arm.angular_rad_s <= s.arm_stop_rad_s for arm in arms)
        base = f.base
        valid = (valid and base is not None and base.at > start and fresh(base.at, now, s.base_age_s)
                 and math.hypot(base.vx, base.vy) <= s.base_stop_m_s
                 and abs(base.wz) <= s.base_stop_rad_s)
        if valid:
            self.stopped.observe(True, (f.left.tcp_seq, f.right.tcp_seq, base.seq),
                                 min(f.left.tcp_at, f.right.tcp_at, base.at))
        else:
            self.stopped.reset()

    def neutral(self, op):
        return (op is not None and not op.grip_left and not op.grip_right
                and max(abs(op.base_vx), abs(op.base_wz)) <= self.s.neutral_axis)

    def pause(self, now, reason):
        if self.paused_at is not None:
            return
        self.paused_at = now
        self.pause_reason = reason
        self.recovery_required = self.started and self.stage in AUTOMATIC
        self.tare_samples = None
        self.reset_intent(now)
        self.stopped.reset()
        self.clear.reset()

    def reset_intent(self, now):
        self.arm_reference = None
        self.drive_grip = False
        self.neutral_seen = False
        self.session += 1
        # Send repeated zero frames before the first eligible motion in a new session.
        self.output_ready_at = now + 0.16

    def set_stage(self, stage, now):
        self.stage = stage
        self.entered_at = now
        self.stopped.reset()
        self.force_window.reset()
        self.reset_intent(now)

    def zeros(self):
        self.drive_command = (0.0, 0.0)
        return Output(ZERO, ZERO, 0.0, 0.0, self.session, self.arm_active)

    def update_clear(self, f, now):
        if self.blocker:
            self.clear.reset()
            return
        epochs = (f.vision.epoch, f.view.epoch)
        if self.vision_epochs is not None and self.vision_epochs != epochs:
            if self.started and self.stage != Stage.DONE:
                self.pause(now, "VISUAL_SOURCE_RESTARTED")
            self.clear.reset()
        self.vision_epochs = epochs
        self.clear.observe(True, (f.vision.seq, f.view.seq), min(f.vision.at, f.view.at))

    def tick(self, f: Feedback, now: float, actions=()):
        gap, axis, normals, force_delta = self.force_data(f)
        self.blocker = self.safety_problem(f, now)
        self.stop_observation(f, now)
        if "pause" in actions:
            self.pause(now, "OPERATOR_PAUSE")
            return self.zeros()
        if self.started and self.stage != Stage.DONE and not self.blocker:
            self.blocker = self.payload_problem(gap, normals, force_delta)
        if self.started and self.stage != Stage.DONE and self.blocker:
            self.pause(now, self.blocker)
        self.update_clear(f, now)
        if self.paused_at is not None:
            if "reset" in actions:
                self.handle_reset(f, now)
            return self.zeros()
        if self.blocker or self.stage == Stage.DONE:
            return self.zeros()
        stop_ok = self.stopped.ready(self.s.stop_window_s)
        neutral = self.neutral(f.operator)
        if actions:
            # One action per tick. Motion starts on a later, newly checked tick.
            self.handle_action(actions[0], f, now, stop_ok, neutral, gap)
            return self.zeros()
        if self.tare_samples is not None:
            self.tare_step(f, stop_ok, neutral)
            return self.zeros()
        if not self.started or now < self.output_ready_at:
            return self.zeros()
        if self.stage in AUTOMATIC:
            return self.automatic(f, now, gap, axis, normals)
        return self.manual(f, now, neutral)

    def handle_reset(self, f, now):
        if self.recovery_required:
            self.notice = "RECOVERY_REQUIRED_AFTER_INTERRUPTED_MANIPULATION"
        elif self.blocker or not self.clear.ready(self.s.clear_window_s):
            self.notice = "RESET_REQUIRES_FRESH_CLEAR_FEEDBACK"
        elif not self.stopped.ready(self.s.stop_window_s) or not self.neutral(f.operator):
            self.notice = "RESET_REQUIRES_MEASURED_STOP_AND_RELEASED_GRIPS"
        else:
            self.paused_at = None
            self.pause_reason = ""
            self.notice = "RESET_OK_NEW_INPUT_REQUIRED"
            self.reset_intent(now)

    def handle_action(self, action, f, now, stop_ok, neutral, gap):
        if not (stop_ok and neutral and self.clear.ready(self.s.clear_window_s)):
            self.notice = "ACTION_REQUIRES_CLEAR_ZONE_STOP_AND_NEUTRAL_INPUT"
            return
        self.notice = ""
        if action == "start" and self.stage == Stage.READY and not self.started:
            self.started = True
            self.set_stage(Stage.DRIVE_TO_PICK, now)
        elif action == "arrive" and self.stage in DRIVING:
            self.arm_active = True
            self.set_stage(Stage.PICK_ALIGN if self.stage == Stage.DRIVE_TO_PICK else Stage.PLACE_ALIGN, now)
        elif action == "tare" and self.stage == Stage.PICK_ALIGN:
            self.tare = None
            self.tare_samples = []
        elif action == "grasp" and self.stage == Stage.PICK_ALIGN and self.tare is not None:
            self.phase_gap = gap
            self.contact_possible = True
            self.set_stage(Stage.CLAMP, now)
        elif action == "support" and self.stage == Stage.PLACE_ALIGN and self.at_place_height(f):
            self.support_xyz = (f.left.xyz, f.right.xyz)
            self.set_stage(Stage.SUPPORTED, now)
        elif action == "release" and self.stage == Stage.SUPPORTED and self.support_unchanged(f):
            self.phase_gap = gap
            self.set_stage(Stage.RELEASE, now)
        else:
            self.notice = f"ACTION_NOT_AVAILABLE: {action}"

    def at_place_height(self, feedback):
        return all(self.s.place_z_mm[0] <= arm.xyz[2] <= self.s.place_z_mm[1]
                   for arm in (feedback.left, feedback.right))

    def support_unchanged(self, f):
        return self.at_place_height(f) and all(
            math.hypot(*sub(arm.xyz, ref)) <= 1.0
            for arm, ref in zip((f.left, f.right), self.support_xyz))

    def tare_step(self, f, stop_ok, neutral):
        if not stop_ok or not neutral:
            self.tare_samples = None
            self.notice = "TARE_ABORTED_WHILE_MOVING"
            return
        key = (f.left.force_seq, f.right.force_seq)
        at = min(f.left.force_at, f.right.force_at)
        if self.tare_samples and any(a <= b for a, b in zip(key, self.tare_samples[-1][0])):
            return
        self.tare_samples.append((key, at, f.left.force, f.right.force))
        if len(self.tare_samples) < 5 or at - self.tare_samples[0][1] < self.s.tare_s:
            return
        channels = [list(zip(*(row[side] for row in self.tare_samples))) for side in (2, 3)]
        if any(max(values) - min(values) > self.s.tare_range_n for arm in channels for values in arm):
            self.notice = "TARE_REJECTED_UNSTABLE_FORCE"
        else:
            self.tare = tuple(tuple(sum(values) / len(values) for values in arm) for arm in channels)
            self.notice = "TARE_OK"
        self.tare_samples = None

    def velocity(self, f, now, left=ZERO, right=ZERO, base_vx=0.0, base_wz=0.0):
        for arm, values, bounds in ((f.left, left, self.s.workspace_left),
                                    (f.right, right, self.s.workspace_right)):
            predicted = tuple(p + 0.20*v for p, v in zip(arm.xyz, values))
            if any(not lo <= p <= hi for p, lo, hi in zip(predicted, *bounds)):
                self.pause(now, "TCP_WORKSPACE_LIMIT")
                return self.zeros()
        return Output(left, right, base_vx, base_wz, self.session, self.arm_active)

    def manual(self, f, now, neutral):
        op = f.operator
        if neutral:
            self.neutral_seen = True
        if op.grip_left and op.grip_right:
            self.pause(now, "OPERATOR_MODE_CONFLICT")
            return self.zeros()
        if self.stage == Stage.SUPPORTED and not self.support_unchanged(f):
            self.set_stage(Stage.PLACE_ALIGN, now)
            self.notice = "SUPPORT_CONFIRMATION_INVALIDATED"
        if self.stage in DRIVING:
            dt = min(0.05, max(0.0, now - self.drive_at))
            self.drive_at = now
            if not op.grip_left:
                self.drive_grip = False
                return self.zeros()
            if not self.drive_grip and self.neutral_seen:
                self.drive_grip = max(abs(op.base_vx), abs(op.base_wz)) <= self.s.neutral_axis
                self.neutral_seen = False
            if self.drive_grip and not op.grip_right:
                vx = self.drive_axis(op.base_vx) * self.s.base_speed_m_s
                wz = self.drive_axis(op.base_wz) * self.s.base_turn_rad_s
                old_vx, old_wz = self.drive_command
                vx = old_vx + clip(vx - old_vx, dt * self.s.base_accel_m_s2)
                wz = old_wz + clip(wz - old_wz, dt * self.s.base_turn_accel_rad_s2)
                self.drive_command = (vx, wz)
                return self.velocity(f, now, base_vx=vx, base_wz=wz)
        if self.stage in ALIGNING:
            if not op.grip_right:
                self.arm_reference = None
                return self.zeros()
            current = tuple((a + b) / 2 for a, b in zip(f.left.xyz, f.right.xyz))
            if self.arm_reference is None and self.neutral_seen and self.stopped.ready(self.s.stop_window_s):
                self.arm_reference = (op.right.xyz, current)
                self.neutral_seen = False
            if self.arm_reference is not None:
                ref_hand, ref_tcp = self.arm_reference
                delta = scale(sub(op.right.xyz, ref_hand), 1000)
                if math.hypot(*delta) <= self.s.arm_deadband_mm:
                    delta = ZERO
                if math.hypot(*delta) > self.s.hand_move_limit_mm:
                    self.arm_reference = None
                    return self.zeros()
                error = tuple(x + y - z for x, y, z in zip(ref_tcp, delta, current))
                error = ZERO if math.hypot(*error) < 1.0 else error
                command = scale(error, min(self.s.arm_gain, self.s.arm_speed_mm_s / max(1e-6, math.hypot(*error))))
                return self.velocity(f, now, command, command)
        return self.zeros()

    def drive_axis(self, value):
        dead = self.s.neutral_axis
        return math.copysign(max(0.0, min(abs(value), 1.0) - dead) / (1.0 - dead), value)

    def automatic(self, f, now, gap, axis, normals):
        s = self.s
        elapsed = now - self.entered_at
        force_key = (f.left.force_seq, f.right.force_seq)
        force_at = min(f.left.force_at, f.right.force_at)
        if self.stage == Stage.CLAMP:
            if elapsed > s.clamp_timeout_s or gap <= max(s.min_gap_mm, self.phase_gap - s.clamp_travel_mm):
                self.pause(now, "CLAMP_TIMEOUT_OR_TRAVEL_LIMIT")
            elif min(normals) < -s.contact_n:
                self.pause(now, "FORCE_DIRECTION_MISMATCH")
            else:
                threshold = s.target_n - min(0.4, (s.target_n - s.slip_n) / 2)
                ready = min(normals) >= threshold and abs(normals[0] - normals[1]) <= s.max_imbalance_n
                self.force_window.observe(ready, force_key, force_at)
                if self.force_window.ready(s.stable_n_s):
                    self.clamped_gap = gap
                    self.lift_start = (f.left.xyz[2], f.right.xyz[2])
                    self.set_stage(Stage.LIFT, now)
                else:
                    speeds = [min(s.clamp_speed_mm_s, (s.target_n - n) * 0.5) if n < threshold
                              else 0.0 for n in normals]
                    left, right = scale(axis, speeds[0]), scale(axis, -speeds[1])
                    return self.velocity(f, now, left, right)
        elif self.stage == Stage.LIFT:
            dl = f.left.xyz[2] - self.lift_start[0]
            dr = f.right.xyz[2] - self.lift_start[1]
            if elapsed > s.lift_timeout_s or abs(dl - dr) > s.lift_sync_mm:
                self.pause(now, "LIFT_TIMEOUT_OR_ASYMMETRY")
            elif min(dl, dr) >= s.lift_mm - 0.5:
                self.force_window.observe(self.stopped.ready(s.stop_window_s), force_key, force_at)
                if self.force_window.ready(s.stable_n_s):
                    self.set_stage(Stage.DRIVE_TO_PLACE, now)
            else:
                up = (0.0, 0.0, min(s.lift_speed_mm_s, max(0.5, s.lift_mm - min(dl, dr))))
                return self.velocity(f, now, up, up)
        elif self.stage == Stage.RELEASE:
            if elapsed > s.release_timeout_s or not self.at_place_height(f):
                self.pause(now, "RELEASE_UNVERIFIED")
            elif gap >= self.phase_gap + s.release_gap_mm:
                if max(abs(value) for value in normals) <= s.release_n:
                    self.set_stage(Stage.RELEASE_SETTLE, now)
                else:
                    self.pause(now, "RELEASE_GAP_REACHED_WITH_LOAD")
            else:
                return self.velocity(f, now, scale(axis, -s.release_speed_mm_s), scale(axis, s.release_speed_mm_s))
        elif self.stage == Stage.RELEASE_SETTLE:
            unloaded = gap >= self.phase_gap + s.release_gap_mm and max(abs(value) for value in normals) <= s.release_n
            self.force_window.observe(unloaded and self.stopped.ready(s.stop_window_s), force_key, force_at)
            if self.force_window.ready(s.stable_n_s):
                self.contact_possible = False
                self.set_stage(Stage.DONE, now)
            elif elapsed > s.stop_timeout_s:
                self.pause(now, "RELEASE_SETTLE_UNVERIFIED")
        return self.zeros()

    def status(self, f, now):
        gap, _, normals, force_delta = self.force_data(f)
        stop = "NOT_REQUESTED"
        if self.paused_at is not None:
            if self.stopped.ready(self.s.stop_window_s):
                stop = "STOP_VERIFIED"
            elif now - self.paused_at >= self.s.stop_timeout_s:
                stop = "STOP_UNVERIFIED"
            else:
                stop = "STOPPING"
        load = "EMPTY" if self.started else "LOAD_NOT_CONFIRMED"
        if self.contact_possible:
            fresh_force = all(arm is not None and arm.healthy
                              and fresh(arm.status_at, now, self.s.status_age_s)
                              and fresh(arm.tcp_at, now, self.s.tcp_age_s)
                              and fresh(arm.force_at, now, self.s.force_age_s)
                              for arm in (f.left, f.right))
            held = (fresh_force and self.clamped_gap is not None and normals is not None
                    and min(normals) >= self.s.slip_n and max(normals) < self.s.max_n
                    and force_delta < self.s.max_force_delta_n
                    and abs(normals[0] - normals[1]) <= self.s.max_imbalance_n
                    and abs(gap - self.clamped_gap) <= self.s.max_carry_gap_drift_mm)
            load = "GRIP_FEEDBACK_IN_RANGE" if held else "LOAD_HOLD_UNVERIFIED"
        rounded_gap = round(gap, 2) if gap is not None and math.isfinite(gap) else None
        return {"stage": self.stage.value, "pause": stop, "load": load, "reason": self.pause_reason,
                "blocker": self.blocker, "notice": self.notice, "session": self.session,
                "recovery_required": self.recovery_required, "tare_ok": self.tare is not None,
                "gap_mm": rounded_gap, "normal_n": normals if normals and finite(normals, 2) else None}
