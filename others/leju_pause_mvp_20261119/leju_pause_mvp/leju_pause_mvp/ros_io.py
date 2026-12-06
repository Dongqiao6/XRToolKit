"""ROS 2 boundary for the guarded dual-arm and chassis interfaces."""
from __future__ import annotations

import json
import math
import time
from collections import deque

from .core import Arm, Base, Feedback, Hand, Operator, View, Vision

SIDES = ("left", "right")
ZERO = (0.0, 0.0, 0.0)
MISSING_TIME = -1e9  # finite sentinel so unhealthy feedback remains JSON-loggable
LEGACY_TOPICS = ("/rc_ctrl/left_target", "/rc_ctrl/right_target", "/rc_ctrl/button")


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _triple(value):
    if isinstance(value, (list, tuple)) and len(value) == 3 and all(map(_number, value)):
        return tuple(float(item) for item in value)
    return None


def _payload(message):
    try:
        value = json.loads(message.data)
    except (ValueError, TypeError, AttributeError):
        return {}
    return value if isinstance(value, dict) else {}


def _header_ns(message):
    stamp = message.header.stamp
    if stamp.sec <= 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return 0
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _json_time_ns(payload):
    stamp = payload.get("ts")
    if _number(stamp) and 0 < stamp < 10_000_000_000:
        return round(stamp * 1_000_000_000)
    return 0


def _local_capture(capture_ns, wall_ns, now, max_clock_lead_s=0.05):
    """Convert a bounded UNIX source clock to the local monotonic clock."""
    if type(capture_ns) is not int or capture_ns <= 0:
        return None
    age = (wall_ns - capture_ns) * 1e-9
    if age < -max_clock_lead_s or age > 5.0:
        return None
    return now - max(0.0, age)


def _rotation(rpy):
    r, p, y = rpy
    cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
    sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _tcp_speeds(old_xyz, old_rpy, xyz, rpy, dt):
    """Use relative rotations so a wrapped RPY angle cannot report a false jump."""
    if not 0.005 <= dt <= 0.3:
        return math.inf, math.inf
    old_rot, rot = _rotation(old_rpy), _rotation(rpy)
    trace = sum(a * b for old_row, row in zip(old_rot, rot) for a, b in zip(old_row, row))
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
    return math.dist(old_xyz, xyz) / dt, angle / dt


def _endpoint_name(info):
    return f"{info.node_namespace.rstrip('/')}/{info.node_name}"


def _ok_status(data, side):
    return (
        data.get("arm") == side and data.get("logged_in") is True
        and data.get("powered_on") == 1 and data.get("enabled") == 1
        and data.get("status_ret") == 0 and data.get("servo") is True
        and data.get("estop") is False and data.get("errcode") == 0
        and data.get("mode") == "ENABLED" and data.get("tcp_valid") is True
        and all(data.get(key) is False for key in (
            "mode_fault", "force_trip", "velocity_fault_latched", "velocity_dry_run",
            "mvp_rearm_required",
        ))
    )


class RosIO:
    """Read actual telemetry and issue bounded commands from one ROS executor."""

    def __init__(self, node, config, *, observe=False):
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from leju_interfaces.msg import ForceState, ServoVelocity
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Joy
        from sr_amr_interfaces.msg import SystemState
        from std_msgs.msg import String

        settings = config.get("io", {})
        self.node = node
        self.observe = observe
        self._twist, self._velocity, self._string = TwistStamped, ServoVelocity, String
        self.arm_nodes = settings.get("arm_nodes", {s: f"/rc_ctrl_{s}" for s in SIDES})
        self.base_node = settings.get("base_node", "/sr_amr_control/sr_amr_control")
        base_namespace = settings.get("base_namespace", "/sr_amr_control").rstrip("/")
        self.base_cmd = f"{base_namespace}/leju_mvp_cmd_vel"
        self.base_legacy_cmd = f"{base_namespace}/remote_control_cmd_vel"
        self.base_state = f"{base_namespace}/system_state"
        self.base_guard = f"{base_namespace}/leju_mvp_guard_status"
        self.arm_cmd = {s: f"{self.arm_nodes[s]}/servo_velocity" for s in SIDES}
        self.tcp_topics = {s: f"{self.arm_nodes[s]}/tcp_state" for s in SIDES}
        self.arm_status_topics = {s: f"{self.arm_nodes[s]}/status_json" for s in SIDES}
        self.force_topic = settings.get("force_topic", "/leju/force_state")
        self.quest_node = settings.get("quest_node", "/xrt_teleop_bridge")
        self.quest_pose = settings.get("quest_pose_topics", {s: f"/xrt/{s}_target" for s in SIDES})
        self._quest_pose_frame = settings.get("quest_pose_frame", "world")
        self.joy_topic = settings.get("quest_joy_topic", "/xrt/button")
        self.source_topic = settings.get("quest_health_topic", "/rc_ctrl/source_health")
        self.vision_topic = settings.get("vision_topic", "/leju_mvp/vision")
        self.viewer_topic = settings.get("viewer_topic", "/leju_mvp/viewer")
        self._required_force = settings.get("force_sensor_contract", {})
        policy = config.get("control", config.get("settings", {}))
        bounds = [settings.get(k, d) for k, d in (
            ("max_arm_mm_s", 20.0), ("max_base_m_s", 0.10), ("max_base_yaw_rad_s", 0.25)
        )]
        if any(not _number(value) or not 0 < value <= limit for value, limit in zip(bounds, (20, 0.10, 0.25))):
            raise ValueError("io speed bounds exceed the MVP output limits")
        motion_bounds = (
            max(policy.get(key, 0.0) for key in ("arm_speed_mm_s", "clamp_speed_mm_s", "lift_speed_mm_s", "release_speed_mm_s")),
            policy.get("base_speed_m_s", 0.0), policy.get("base_turn_rad_s", 0.0),
        )
        if any(speed > limit for speed, limit in zip(motion_bounds, bounds)):
            raise ValueError("task speed limit exceeds its configured I/O output ceiling")
        self._arm_limit, self._base_limit, self._yaw_limit = bounds
        self._clock_lead = settings.get("max_clock_lead_s", 0.05)
        if not _number(self._clock_lead) or not 0 <= self._clock_lead <= 0.1:
            raise ValueError("io max_clock_lead_s must be within 0..0.1 s")
        self._own_name = node.get_fully_qualified_name()
        self._stamps = {}
        self._tcp = {}
        self._status = {}
        self._arm_rearm = {}
        self._arm_rearm_handled = {}
        self._force = {}
        self._hands = {}
        self._joy = None
        self._buttons = (False, False)
        self._source = None
        self._source_stamp = 0
        self._base = None
        self._base_guard = None
        self._signal = {"vision": None, "view": None}
        self._signal_key = {}
        self._retired_epochs = {"vision": set(), "view": set()}
        self._actions = deque(maxlen=16)
        self._action_key = None
        self._pause_action = False
        self._last_graph = -math.inf
        self._graph_result = "waiting for ROS graph"
        self._graph_identity = None
        self._output_inhibit = "waiting for guarded controller feedback"
        self._command_fault = ""
        self._arm_token = None
        self._core_session = None
        self._base_session = None
        self._tx_seq = 0
        self._prime_until = math.inf
        self._base_prime_until = math.inf
        self._last_feedback_at = -math.inf
        self._arm_last_active = -math.inf
        self._x_pressed = False

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        force_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
        for side in SIDES:
            node.create_subscription(String, self.tcp_topics[side], lambda m, s=side: self._on_tcp(s, m), sensor_qos)
            node.create_subscription(String, self.arm_status_topics[side], lambda m, s=side: self._on_arm_status(s, m), sensor_qos)
            node.create_subscription(PoseStamped, self.quest_pose[side], lambda m, s=side: self._on_pose(s, m), sensor_qos)
        node.create_subscription(ForceState, self.force_topic, self._on_force, force_qos)
        node.create_subscription(Joy, self.joy_topic, self._on_joy, sensor_qos)
        node.create_subscription(String, self.source_topic, self._on_quest_source, sensor_qos)
        node.create_subscription(SystemState, self.base_state, self._on_base, sensor_qos)
        node.create_subscription(String, self.base_guard, self._on_base_guard, sensor_qos)
        node.create_subscription(String, self.vision_topic, lambda m: self._on_signal("vision", m), sensor_qos)
        node.create_subscription(String, self.viewer_topic, lambda m: self._on_signal("view", m), sensor_qos)
        node.create_subscription(String, settings.get("action_topic", "/leju_mvp/action"), self._on_action, 10)
        self._arm_publishers = {}
        self._base_publisher = None
        if not self.observe:
            self._arm_publishers = {s: node.create_publisher(ServoVelocity, self.arm_cmd[s], 1) for s in SIDES}
            self._base_publisher = node.create_publisher(TwistStamped, self.base_cmd, 1)
        self._status_publisher = node.create_publisher(String, settings.get("status_topic", "/leju_mvp/status"), 1)

    def _capture(self, stamp, now=None):
        now = time.monotonic() if now is None else now
        return _local_capture(stamp, time.time_ns(), now, self._clock_lead)

    def _advance(self, name, stamp):
        if stamp <= self._stamps.get(name, 0):
            return False
        self._stamps[name] = stamp
        return True

    def _on_tcp(self, side, message):
        data = _payload(message)
        stamp = _json_time_ns(data)
        at = self._capture(stamp)
        xyz, rpy = _triple(data.get("tcp_mm")), _triple(data.get("tcp_rpy"))
        if at is None or data.get("tcp_valid") is not True or xyz is None or rpy is None:
            self._tcp.pop(side, None)
        elif self._advance(("tcp", side), stamp):
            previous = self._tcp.get(side)
            speeds = _tcp_speeds(previous[2], previous[3], xyz, rpy, (stamp - previous[0]) * 1e-9) if previous else (math.inf, math.inf)
            self._tcp[side] = (stamp, at, xyz, rpy, *speeds)

    def _on_arm_status(self, side, message):
        data = _payload(message)
        if data.get("sdk_busy") is True:
            return  # a skipped SDK sample cannot make the previous sample fresh
        stamp = _json_time_ns(data)
        at = self._capture(stamp)
        if at is None:
            self._status.pop(side, None)
        elif self._advance(("status", side), stamp):
            self._status[side] = (at, _ok_status(data, side), data.get("mvp_guarded") is True)
            if data.get("mvp_rearm_required") is True:
                driver_session = data.get("velocity_session")
                if type(driver_session) is not int or driver_session <= 0:
                    driver_session = None
                previous = self._arm_rearm.get(side)
                if previous is None or previous[0] != driver_session:
                    self._arm_rearm[side] = (driver_session, stamp)
            elif data.get("mvp_rearm_required") is False:
                self._arm_rearm.pop(side, None)

    def _on_force(self, message):
        side = message.side
        if side not in SIDES:
            return
        stamp = _header_ns(message)
        at = self._capture(stamp)
        raw = _triple(tuple(message.force_n))
        expected = self._required_force.get(side, {})
        contract = (
            message.valid and message.sdk_ret == 0 and message.sensor_status > 0
            and message.error_code == 0 and message.units == "N,N*m"
            and all(getattr(message, key) == expected.get(key, getattr(message, key))
                    for key in ("data_type", "reference_point", "frame"))
        )
        if at is None or raw is None or not contract:
            self._force.pop(side, None)
            return
        if self._advance(("force_ros", side), stamp):
            last_sequence = self._stamps.get(("force_seq", side), 0)
            # A counter reset after a driver restart requires a new task process.
            if message.sequence <= last_sequence:
                self._force.pop(side, None)
                self._command_fault = f"{side} force sequence regressed; restart after safe recovery"
                return
            self._stamps[("force_seq", side)] = message.sequence
            self._force[side] = (message.sequence, at, raw)

    def _on_base(self, message):
        stamp = _header_ns(message)
        at = self._capture(stamp)
        measured = _triple((message.linear_velocity_x, message.linear_velocity_y, message.angular_velocity))
        if at is None or measured is None:
            self._base = None
        elif self._advance("base", stamp):
            healthy = (
                not message.estop_active and not message.executing_movement_task
                and message.remote_control_active and message.remote_control_oba_active
            )
            self._base = Base(stamp, at, *measured, healthy)

    def _on_base_guard(self, message):
        data = _payload(message)
        stamp = data.get("capture_unix_ns")
        at = self._capture(stamp)
        sequence = data.get("sequence")
        if at is None or type(sequence) is not int or sequence <= 0 or data.get("enabled") is not True:
            self._base_guard = None
        elif self._advance("base_guard", stamp):
            if self._advance("base_guard_counter", sequence):
                self._base_guard = (at, data.get("remote_enabled") is True, data.get("command_primed") is True)
            else:
                self._base_guard = None

    def _on_pose(self, side, message):
        stamp = _header_ns(message)
        at = self._capture(stamp)
        p = message.pose.position
        xyz = _triple((p.x, p.y, p.z))
        if at is None or xyz is None or message.header.frame_id != self._quest_pose_frame:
            self._hands.pop(side, None)
        elif self._advance(("pose", side), stamp):
            self._hands[side] = Hand(at, xyz)

    def _on_joy(self, message):
        stamp = _header_ns(message)
        at = self._capture(stamp)
        axes, buttons = message.axes, message.buttons
        if at is None or len(axes) != 8 or not all(_number(v) and -1.0 <= v <= 1.0 for v in axes):
            self._joy = None
            self._buttons = (False, False)
            return
        if not self._advance("joy", stamp):
            return
        self._buttons = tuple(value > (0.4 if held else 0.6) for value, held in zip(axes, self._buttons))
        self._joy = (at, axes[5], axes[4])
        # X is also accepted on a separate path from the deadman and task commands.
        x = bool(buttons[0]) if buttons else False
        if x and not self._x_pressed:
            self._pause_action = True
        self._x_pressed = x

    def _on_quest_source(self, message):
        data = _payload(message)
        stamp, age_ms = data.get("source_stamp_ns"), data.get("source_age_ms")
        at = self._capture(data.get("capture_unix_ns"))
        ready = (
            at is not None and type(stamp) is int and stamp > 0
            and _number(age_ms) and 0 <= age_ms <= 250.0
            and data.get("guarded_joy_stream") is True
            and data.get("source_fresh") is True and data.get("connection_active") is True
            and data.get("tracking_lost") is False
            and all(data.get(f"pose_valid_{side}") is True for side in SIDES)
        )
        if not ready:
            self._source = None
        elif stamp > self._source_stamp:
            self._source_stamp = stamp
            self._source = at

    def _on_signal(self, name, message):
        data = _payload(message)
        epoch, seq = data.get("epoch"), data.get("seq")
        stamp = data.get("capture_unix_ns")
        at = self._capture(stamp)
        state = data.get("state")
        if name == "vision" and state == "UNKNOWN":
            self._signal[name] = Vision(str(epoch or ""), seq if type(seq) is int else 0, at or 0.0,
                                        "UNKNOWN", str(data.get("reason", ""))[:180])
        if type(epoch) is not str or not epoch or len(epoch) > 80 or type(seq) is not int or seq <= 0 or at is None:
            if name != "vision" or state != "UNKNOWN":
                self._signal[name] = None
            return
        if name == "vision" and state not in ("OCCUPIED", "UNKNOWN", "CLEAR"):
            self._signal[name] = None
            return
        last = self._signal_key.get(name)
        if last and epoch == last[0] and (seq <= last[1] or stamp <= last[2]):
            return
        if last and epoch != last[0]:
            if epoch in self._retired_epochs[name]:
                self._signal[name] = None
                return
            self._retired_epochs[name].add(last[0])
        self._signal_key[name] = (epoch, seq, stamp)
        if name == "vision":
            self._signal[name] = Vision(epoch, seq, at, state, str(data.get("reason", ""))[:180])
        else:
            self._signal[name] = View(epoch, seq, at)

    def _on_action(self, message):
        if message.data.strip().lower() == "pause":
            self._pause_action = True
            return
        data = _payload(message)
        action, epoch, seq = data.get("action"), data.get("epoch"), data.get("seq")
        if action not in ("reset", "start", "arrive", "tare", "grasp", "support", "release"):
            return
        now = time.monotonic()
        at = self._capture(data.get("issued_unix_ns"), now)
        view = self._signal["view"]
        if (at is None or now - at > 0.15 or view is None or now - view.at > 0.35
                or type(epoch) is not str or epoch != view.epoch or type(seq) is not int or seq <= 0):
            return
        if self._action_key is not None and epoch == self._action_key[0] and seq <= self._action_key[1]:
            return
        self._action_key = (epoch, seq)
        self._actions.append((action, at))

    def take_actions(self):
        if self._pause_action:
            self._pause_action = False
            self._actions.clear()
            return ["pause"]
        now = time.monotonic()
        actions = [action for action, at in self._actions if 0 <= now - at <= 0.15]
        self._actions.clear()
        return actions

    def _arm(self, side):
        tcp, status, force = self._tcp.get(side), self._status.get(side), self._force.get(side)
        if tcp is None or status is None:
            return None
        force_seq, force_at, raw = force if force is not None else (0, MISSING_TIME, ZERO)
        return Arm(*tcp, status[0], status[1] and status[2], force_seq, force_at, raw)

    def _operator(self):
        if self._joy is None:
            return None
        at, vx, wz = self._joy
        return Operator(at, self._source if self._source is not None else MISSING_TIME, self._source is not None,
                        *self._buttons, vx, wz, self._hands.get("left"), self._hands.get("right"))

    def _check_graph(self, now):
        if now - self._last_graph < 0.2:
            return self._graph_result
        self._last_graph = now
        results = []
        watched = (
            *((topic, (self._own_name,), (self.arm_nodes[side],)) for side, topic in self.arm_cmd.items()),
            (self.base_cmd, (self._own_name,), (self.base_node,)),
            *((self.tcp_topics[s], (self.arm_nodes[s],), None) for s in SIDES),
            *((self.arm_status_topics[s], (self.arm_nodes[s],), None) for s in SIDES),
            (self.force_topic, tuple(self.arm_nodes.values()), None),
            (self.base_state, (self.base_node,), None),
            (self.base_guard, (self.base_node,), None),
            *((topic, (self.quest_node,), None) for topic in (*self.quest_pose.values(), self.joy_topic, self.source_topic)),
            (self.vision_topic, None, None),
            (self.viewer_topic, None, None),
            (self.base_legacy_cmd, (), ()),
            *((topic, (), None) for topic in LEGACY_TOPICS),
        )
        try:
            for topic, expected, subscribers in watched:
                publishers = self.node.get_publishers_info_by_topic(topic)
                names = sorted(_endpoint_name(endpoint) for endpoint in publishers)
                if expected is None:
                    if len(names) != 1:
                        raise ValueError(f"{topic}: need exactly one publisher, saw {names}")
                elif names != sorted(expected):
                    raise ValueError(f"{topic}: unexpected publishers {names}")
                if subscribers is not None:
                    receiving = self.node.get_subscriptions_info_by_topic(topic)
                    if sorted(_endpoint_name(s) for s in receiving) != sorted(subscribers):
                        raise ValueError(f"{topic}: unexpected actuator subscribers")
                    results.append(tuple(sorted((_endpoint_name(p), tuple(p.endpoint_gid)) for p in publishers)))
                    results.append(tuple(sorted((_endpoint_name(p), tuple(p.endpoint_gid)) for p in receiving)))
        except (ValueError, RuntimeError) as exc:
            self._graph_result = str(exc) or "ROS graph unavailable"
        else:
            identity = tuple(results)
            if self._graph_identity is not None and identity != self._graph_identity:
                self._command_fault = "ROS endpoint changed; restart after safe recovery"
            self._graph_identity = identity
            self._graph_result = ""
        return self._graph_result

    def _check_guard(self, now):
        if self.observe:
            return "read-only observation"
        if self._command_fault:
            return self._command_fault
        graph = self._check_graph(now)
        if graph:
            return graph
        for side in SIDES:
            status = self._status.get(side)
            if status is None or now - status[0] > 1.6 or not status[2]:
                return f"{side}: guarded arm driver not confirmed"
        if self._base_guard is None or now - self._base_guard[0] > 0.5:
            return "guarded base driver not confirmed"
        if not all(self._base_guard[1:]):
            return "guarded base not enabled and zero-primed"
        if self._base is None or now - self._base.at > 0.45 or not self._base.healthy:
            return "base remote/OBA/stop state unavailable or not ready"
        return ""

    def feedback(self, now):
        self._output_inhibit = self._check_guard(now)
        self._last_feedback_at = now
        return Feedback(self._arm("left"), self._arm("right"), self._base, self._operator(),
                        self._signal["vision"], self._signal["view"], self._output_inhibit)

    def send(self, output):
        if self.observe:
            return
        now = time.monotonic()
        left, right = _triple(output.left), _triple(output.right)
        vx, wz = output.base_vx, output.base_wz
        if (
            left is None or right is None or not _number(vx) or not _number(wz)
            or max(math.hypot(*left), math.hypot(*right)) > self._arm_limit + 1e-9
            or abs(vx) > self._base_limit + 1e-9 or abs(wz) > self._yaw_limit + 1e-9
        ):
            self._command_fault = "invalid or out-of-bounds motion output; restart after safe recovery"
        elif (left != ZERO or right != ZERO) and (vx != 0.0 or wz != 0.0 or not output.arm_active):
            self._command_fault = "motion outputs violate the arm/base phase separation"
        stale_feedback = not 0 <= now - self._last_feedback_at <= 0.08
        stopped = bool(self._output_inhibit or self._command_fault or stale_feedback)
        if output.session != self._base_session:
            self._base_session = output.session
            self._base_prime_until = now + 0.12
        rearm_pending = bool(self._arm_rearm)
        rearm_event = any(
            event[0] is not None and self._arm_rearm_handled.get(side) != event
            for side, event in self._arm_rearm.items()
        )
        if not stopped and output.arm_active:
            self._arm_last_active = now
            if output.session != self._core_session or rearm_event:
                self._core_session = output.session
                self._arm_token = max(time.time_ns(), (self._arm_token or 0) + 1)
                self._tx_seq = 0
                self._prime_until = now + 0.08
                self._arm_rearm_handled.update(self._arm_rearm)
        if stopped or rearm_pending or now < self._base_prime_until:
            vx = wz = 0.0
        self._send_base(vx, wz)
        if self._arm_token is None or (not output.arm_active and now - self._arm_last_active > 0.25):
            return
        if stopped or rearm_pending or not output.arm_active or now < self._prime_until:
            left = right = ZERO
        self._send_arms(left, right)

    def _send_base(self, vx, wz):
        message = self._twist()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = "base_link"
        message.twist.linear.x, message.twist.angular.z = float(vx), float(wz)
        self._base_publisher.publish(message)

    def _send_arms(self, left, right):
        self._tx_seq += 1
        for side, vector in zip(SIDES, (left, right)):
            message = self._velocity()
            message.header.stamp = self.node.get_clock().now().to_msg()
            message.header.frame_id = "base"
            message.session_id = self._arm_token
            message.seq = self._tx_seq
            message.velocity.linear.x, message.velocity.linear.y, message.velocity.linear.z = (v / 1000.0 for v in vector)
            self._arm_publishers[side].publish(message)

    def emergency_zero(self):
        """Best-effort zero from the same writer before shutting down ROS."""
        if self.observe:
            return
        self._send_base(0.0, 0.0)
        if self._arm_token is not None:
            self._send_arms(ZERO, ZERO)

    def report(self, status):
        self._status_publisher.publish(self._string(data=json.dumps(status, ensure_ascii=False, allow_nan=False)))

