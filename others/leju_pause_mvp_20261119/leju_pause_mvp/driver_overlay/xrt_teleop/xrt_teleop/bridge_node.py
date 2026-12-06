"""Publish XRoboToolkit Quest 3 controller data for the JAKA dual-arm demo."""

import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from xrt_teleop.xrt_adapter import (
    DEFAULT_HEADSET_TO_ROBOT,
    joy_payload,
    matrix_3x3,
    normalize_quaternion,
    raw_pose_is_valid,
    smooth_pose,
    transform_pose,
)


class XrtTeleopBridge(Node):
    """Translate XRoboToolkit SDK getters into the legacy ROS teleop contract."""

    def __init__(self):
        super().__init__("xrt_teleop_bridge")

        self.left_target_topic = str(
            self.declare_parameter("left_target_topic", "/rc_ctrl/left_target").value
        )
        self.right_target_topic = str(
            self.declare_parameter("right_target_topic", "/rc_ctrl/right_target").value
        )
        self.button_topic = str(
            self.declare_parameter("button_topic", "/rc_ctrl/button").value
        )
        self.publish_rate = float(
            self.declare_parameter("publish_rate", 125.0).value
        )
        self.smooth_alpha = float(
            self.declare_parameter("smooth_alpha", 0.4).value
        )
        self.pose_scale = float(
            self.declare_parameter("pose_scale", 1.0).value
        )
        self.grip_threshold = float(
            self.declare_parameter("grip_threshold", 0.5).value
        )
        self.enable_left = bool(
            self.declare_parameter("enable_left", True).value
        )
        self.enable_right = bool(
            self.declare_parameter("enable_right", True).value
        )
        # Legacy teleop: right B toggles "right controller drives both arms".
        # New stack leaves this false; B is a gripper-adjust input for the
        # supervisor. Old launch files set it true explicitly.
        self.legacy_dual_arm_toggle = bool(
            self.declare_parameter("legacy_dual_arm_toggle", False).value
        )
        self.robot_base_frame = str(
            self.declare_parameter("robot_base_frame", "world").value
        )
        self.quest_mac = str(
            self.declare_parameter("quest_mac", "50:99:03:0a:38:78").value
        )
        # P0: a cached/frozen Quest pose must not keep being republished with a
        # fresh bridge clock.  Use an SDK source timestamp and stop both target
        # streams after this many milliseconds without a source update.
        self.source_timeout_ms = float(
            self.declare_parameter("source_timeout_ms", 1500.0).value
        )
        self.guarded_joy_stream = bool(
            self.declare_parameter("guarded_joy_stream", False).value
        )
        self._guarded_source_advanced = False
        if self.guarded_joy_stream:
            topics = (self.left_target_topic, self.right_target_topic, self.button_topic)
            legacy = {"/rc_ctrl/left_target", "/rc_ctrl/right_target", "/rc_ctrl/button"}
            if self.legacy_dual_arm_toggle or len(set(topics)) != 3 or legacy.intersection(topics):
                raise ValueError("guarded_joy_stream needs unique passive topics and no legacy toggle")
            if not (self.enable_left and self.enable_right and 50.0 <= self.source_timeout_ms <= 250.0):
                raise ValueError("guarded_joy_stream needs both controllers and source timeout 50..250 ms")
        # Pose-static threshold: keep last pose/Joy, only mark `static`.
        self.pose_static_ms = float(
            self.declare_parameter("pose_static_ms", 500.0).value
        )
        self.input_trace_csv = str(
            self.declare_parameter("input_trace_csv", "log/xrt_input_trace.csv").value
        )
        self._trace_file = None
        self._trace_writer = None
        if self.input_trace_csv:
            try:
                import csv as _csv
                import os as _os
                _os.makedirs(_os.path.dirname(self.input_trace_csv) or ".", exist_ok=True)
                self._trace_file = open(self.input_trace_csv, "a", newline="",
                                        encoding="utf-8")
                self._trace_writer = _csv.writer(self._trace_file)
                if self._trace_file.tell() == 0:
                    self._trace_writer.writerow([
                        "t_mono", "sdk_ts_ns", "lax", "lay", "rax", "ray",
                        "grip_l", "grip_r", "trig_l", "trig_r", "published"])
                self.get_logger().info(
                    "input trace -> %s" % self.input_trace_csv)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning("input trace disabled: %s" % exc)
        self.source_timestamp_getter = str(
            self.declare_parameter(
                "source_timestamp_getter", "get_motion_timestamp_ns").value
        )
        self.source_health_topic = str(
            self.declare_parameter("source_health_topic",
                                    "/rc_ctrl/source_health").value
        )
        # Extra yaw (degrees) about the robot base z axis. The XRoboToolkit
        # tracking frame is anchored when the headset session starts, so its
        # heading can be rotated relative to the robot; 180 flips forward/back
        # and left/right hand motion without touching up/down. Read every cycle
        # so it can be corrected live with `ros2 param set`.
        self.headset_yaw_offset_deg = float(
            self.declare_parameter(
                "headset_yaw_offset_deg",
                0.0,
                ParameterDescriptor(dynamic_typing=True),
            ).value
        )

        mapping_values = self.declare_parameter(
            "headset_to_robot", list(DEFAULT_HEADSET_TO_ROBOT)
        ).value
        self.mapping = matrix_3x3(mapping_values)
        self.base_translation = self._vector_parameter(
            "tf_translation", (0.0, 0.0, 0.0), 3
        )
        self.base_rotation = normalize_quaternion(
            self._vector_parameter("tf_rotation", (1.0, 0.0, 0.0, 0.0), 4)
        )

        if self.publish_rate <= 0.0:
            raise ValueError("publish_rate must be positive")
        if self.pose_scale <= 0.0:
            raise ValueError("pose_scale must be positive")
        self.smooth_alpha = max(0.0, min(1.0, self.smooth_alpha))
        self.grip_threshold = max(0.0, min(1.0, self.grip_threshold))

        qos = QoSProfile(depth=1)
        self.left_publisher = self.create_publisher(
            PoseStamped, self.left_target_topic, qos
        )
        self.right_publisher = self.create_publisher(
            PoseStamped, self.right_target_topic, qos
        )
        self.button_publisher = self.create_publisher(
            Joy, self.button_topic, qos
        )
        self.source_health_publisher = self.create_publisher(
            String, self.source_health_topic, qos
        )

        self._filtered = {"left": None, "right": None}
        self._pose_was_valid = {"left": False, "right": False}
        self._last_valid_trigger = {"left": 0.0, "right": 0.0}
        self._last_axes = None
        self._last_buttons = None
        self._dual_arm_mode = False
        self._prev_b_button = False
        self._last_yaw_offset = None
        self._last_warning_time = 0.0
        self._last_source_stamp_ns = 0
        self._last_source_change_mono = None
        self._source_was_fresh = True
        self._last_source_health_mono = 0.0
        self._xrt = None
        self._sdk_initialized = False
        self._initialize_sdk()

        self.timer = self.create_timer(1.0 / self.publish_rate, self._publish)
        self.get_logger().info(
            "XRoboToolkit bridge started at %.1f Hz: left=%s right=%s buttons=%s"
            % (
                self.publish_rate,
                self.left_target_topic,
                self.right_target_topic,
                self.button_topic,
            )
        )
        self.get_logger().info(
            "Expected Quest 3 MAC %s (diagnostic metadata; PC-service performs "
            "device discovery)" % self.quest_mac
        )

    def _vector_parameter(self, name, default, length):
        values = self.declare_parameter(name, list(default)).value
        try:
            result = tuple(float(value) for value in values)
        except (TypeError, ValueError) as exc:
            raise ValueError("%s must contain %d numeric values" % (name, length)) from exc
        if len(result) != length or not all(math.isfinite(value) for value in result):
            raise ValueError("%s must contain %d finite values" % (name, length))
        return result

    def _initialize_sdk(self):
        try:
            import xrobotoolkit_sdk as xrt
        except ImportError as exc:
            raise RuntimeError(
                "xrobotoolkit_sdk is not installed. Install the XRoboToolkit "
                "PC-Service Python binding before launching this node."
            ) from exc

        try:
            xrt.init()
        except Exception as exc:
            raise RuntimeError(
                "XRoboToolkit SDK initialization failed. Start PC-service and "
                "check that the Quest app is connected."
            ) from exc
        self._xrt = xrt
        self._sdk_initialized = True

    def _safe_value(self, getter_name, default):
        try:
            return getattr(self._xrt, getter_name)()
        except Exception:
            return default

    @staticmethod
    def _finite_float(value, default):
        try:
            result = float(value)
        except (TypeError, ValueError):
            return default
        return result if math.isfinite(result) else default

    def _controller_state(self, side):
        prefix = "left" if side == "left" else "right"
        pose = self._safe_value("get_%s_controller_pose" % prefix, ())
        pose_valid = raw_pose_is_valid(pose)
        grip = self._finite_float(
            self._safe_value("get_%s_grip" % prefix, 0.0), 0.0
        )
        trigger = self._finite_float(
            self._safe_value("get_%s_trigger" % prefix, None),
            self._last_valid_trigger[side],
        )
        axis = self._safe_value("get_%s_axis" % prefix, (0.0, 0.0))
        if pose_valid:
            self._last_valid_trigger[side] = max(0.0, min(1.0, trigger))
        else:
            # Tracking loss must release the arm without commanding the gripper
            # to change state. Keep the last trigger value in the Joy message.
            trigger = self._last_valid_trigger[side]
        return {
            "pose": pose,
            "pose_valid": pose_valid,
            "grip": grip if pose_valid else 0.0,
            "trigger": trigger,
            "axis": axis if pose_valid else (0.0, 0.0),
            "X": (
                pose_valid
                and bool(self._safe_value("get_X_button", False))
                if side == "left" else False
            ),
            "Y": (
                pose_valid
                and bool(self._safe_value("get_Y_button", False))
                if side == "left" else False
            ),
            "A": (
                pose_valid
                and bool(self._safe_value("get_A_button", False))
                if side == "right" else False
            ),
            "B": (
                pose_valid
                and bool(self._safe_value("get_B_button", False))
                if side == "right" else False
            ),
            "menu": pose_valid and bool(
                self._safe_value("get_%s_menu_button" % prefix, False)
            ),
            "axis_click": pose_valid and bool(
                self._safe_value("get_%s_axis_click" % prefix, False)
            ),
        }

    def _pose_message(self, position, quaternion):
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.robot_base_frame
        message.pose.position.x = position[0]
        message.pose.position.y = position[1]
        message.pose.position.z = position[2]
        message.pose.orientation.w = quaternion[0]
        message.pose.orientation.x = quaternion[1]
        message.pose.orientation.y = quaternion[2]
        message.pose.orientation.z = quaternion[3]
        return message

    def _publish_pose(self, side, state, yaw_offset=0.0):
        publisher = self.left_publisher if side == "left" else self.right_publisher
        if not state["pose_valid"]:
            if self._pose_was_valid[side]:
                self._filtered[side] = None
                self.get_logger().warning(
                    "%s controller tracking lost; target publication stopped"
                    % side
                )
            self._pose_was_valid[side] = False
            return

        position, quaternion = transform_pose(
            state["pose"],
            mapping=self.mapping,
            scale=self.pose_scale,
            base_translation=self.base_translation,
            base_rotation=self.base_rotation,
            yaw_offset=yaw_offset,
        )
        filtered = smooth_pose(
            self._filtered[side], position, quaternion, self.smooth_alpha
        )
        self._filtered[side] = filtered
        publisher.publish(self._pose_message(*filtered))

        if not self._pose_was_valid[side]:
            self.get_logger().info("%s controller tracking acquired" % side)
        self._pose_was_valid[side] = True

    def _update_dual_arm_mode(self, right):
        """Legacy-only rising-edge B toggle (parameter gated)."""
        b_pressed = bool(right.get("B", False))
        if b_pressed and not self._prev_b_button:
            self._dual_arm_mode = not self._dual_arm_mode
            self._filtered["left"] = None
            self.get_logger().info(
                "Legacy dual-arm control %s (right controller drives both arms)"
                % ("enabled" if self._dual_arm_mode else "disabled"))
        self._prev_b_button = b_pressed

    def _sdk_source_stamp(self):
        stamp = self._safe_value(self.source_timestamp_getter, 0)
        try:
            return int(stamp)
        except (TypeError, ValueError, OverflowError):
            return 0

    def _source_is_fresh(self, now_mono, pose_present=False, sampled_stamp=None):
        """Connection/tracking freshness, not pose-motion freshness.

        A still hand must keep Joy/buttons alive. Only an explicit SDK tracking
        inactive/connection loss (or an unknown SDK that exceeds the fallback
        target timeout) marks the source stale.
        """
        stamp = self._sdk_source_stamp() if sampled_stamp is None else sampled_stamp
        if getattr(self, "guarded_joy_stream", False):
            self._guarded_source_advanced = stamp > self._last_source_stamp_ns
            if self._guarded_source_advanced:
                self._last_source_stamp_ns = stamp
                self._last_source_change_mono = now_mono
            return (stamp > 0 and stamp == self._last_source_stamp_ns
                    and pose_present
                    and self._source_age_ms(now_mono) <= self.source_timeout_ms)
        if stamp > 0 and stamp != self._last_source_stamp_ns:
            self._last_source_stamp_ns = stamp
            self._last_source_change_mono = now_mono
        active_values = []
        for getter in ("get_left_hand_is_active", "get_right_hand_is_active"):
            value = self._safe_value(getter, None)
            if isinstance(value, (bool, int)):
                active_values.append(bool(value))
        if any(active_values):
            return True
        age_ms = self._source_age_ms(now_mono)
        if active_values:
            # Controller-only / hand inactive: a valid controller pose is the
            # authoritative connected/tracking signal. Do not self-lock after
            # _reset_pose_filters cleared the old flag.
            if pose_present:
                return True
            return age_ms <= self.source_timeout_ms
        # SDK has no active getter (older build): use the target timeout only.
        return age_ms <= self.source_timeout_ms

    def _pose_is_static(self, now_mono):
        return (self._last_source_change_mono is not None
                and self._source_age_ms(now_mono) > self.pose_static_ms)

    def _source_age_ms(self, now_mono):
        if self._last_source_change_mono is None:
            return 0.0
        return max(0.0, (now_mono - self._last_source_change_mono) * 1000.0)

    def _publish_source_health(self, now_mono, source_fresh):
        static = bool(source_fresh and self._pose_is_static(now_mono))
        age_ms = self._source_age_ms(now_mono)
        payload = {
            "source_fresh": bool(source_fresh),
            "guarded_joy_stream": getattr(self, "guarded_joy_stream", False),
            "capture_unix_ns": time.time_ns() - round(age_ms * 1e6),
            "static": static,
            "pose_static_ms": round(age_ms, 2),
            "source_age_ms": round(age_ms, 2),
            "source_stamp_ns": int(self._last_source_stamp_ns),
            "source_timeout_ms": float(self.source_timeout_ms),
            "connection_active": bool(source_fresh),
            "pose_valid_left": bool(self._pose_was_valid["left"]),
            "pose_valid_right": bool(self._pose_was_valid["right"]),
            "tracking_lost": not bool(source_fresh),
            # SDK has no focus/worn getter; session-active is the only true
            # signal. Unknown/lost must be false (never default true).
            "headset_worn": bool(source_fresh),
            "app_focused": bool(source_fresh),
        }
        self.source_health_publisher.publish(
            String(data=json.dumps(payload, separators=(",", ":")))
        )
        self._last_source_health_mono = now_mono

    def _reset_pose_filters(self):
        self._filtered = {"left": None, "right": None}
        self._pose_was_valid = {"left": False, "right": False}

    def _publish(self):
        now_mono = time.monotonic()
        guarded = getattr(self, "guarded_joy_stream", False)
        stamp_before = self._sdk_source_stamp() if guarded else None
        left = self._controller_state("left") if self.enable_left else {}
        right = self._controller_state("right") if self.enable_right else {}
        if guarded:
            stamp_after = self._sdk_source_stamp()
            if stamp_before != stamp_after:
                return  # avoid pairing input values from different SDK packets
            poses_valid = bool(left.get("pose_valid") and right.get("pose_valid"))
            source_fresh = self._source_is_fresh(now_mono, poses_valid, stamp_before)
        else:
            pose_present = bool(left.get("pose_valid") or right.get("pose_valid"))
            source_fresh = self._source_is_fresh(now_mono, pose_present)
        health_period = 0.10 if guarded else 1.0
        static = bool(source_fresh and self._pose_is_static(now_mono))
        if not source_fresh:
            if self._source_was_fresh:
                self.get_logger().warning(
                    "Quest input stale; inhibiting guarded input" if guarded else
                    "Quest tracking/connection lost; stopping target publication (Joy/buttons continue)")
                self._reset_pose_filters()
                self._source_was_fresh = False
                self._publish_source_health(now_mono, False)
            elif now_mono - self._last_source_health_mono >= health_period:
                self._publish_source_health(now_mono, False)
        elif not self._source_was_fresh:
            self.get_logger().info("Quest source recovered; targets resume")
            self._reset_pose_filters()
            self._source_was_fresh = True
            self._publish_source_health(now_mono, True)

        if guarded and (not source_fresh or not self._guarded_source_advanced):
            if source_fresh and now_mono - self._last_source_health_mono >= health_period:
                self._publish_source_health(now_mono, True)
            return
        if not source_fresh:
            # Keep Joy/button frames flowing, but no stale target/pose.
            left["pose_valid"] = False
            right["pose_valid"] = False
        try:
            yaw_offset = math.radians(
                float(self.get_parameter("headset_yaw_offset_deg").value)
            )
        except (TypeError, ValueError):
            yaw_offset = 0.0
        if yaw_offset != self._last_yaw_offset:
            self.get_logger().info(
                "Headset yaw offset: %.1f deg (robot base z)"
                % math.degrees(yaw_offset)
            )
            self._last_yaw_offset = yaw_offset

        if self.legacy_dual_arm_toggle:
            self._update_dual_arm_mode(right)
            if self._dual_arm_mode:
                if self.enable_right and source_fresh:
                    self._publish_pose("right", right, yaw_offset)
                if self.enable_left and source_fresh:
                    self._publish_pose("left", right, yaw_offset)
            else:
                if self.enable_left and source_fresh:
                    self._publish_pose("left", left, yaw_offset)
                if self.enable_right and source_fresh:
                    self._publish_pose("right", right, yaw_offset)
            joy_left = left if not self._dual_arm_mode else dict(
                left, grip=right.get("grip", 0.0))
        else:
            if self.enable_left and source_fresh:
                self._publish_pose("left", left, yaw_offset)
            if self.enable_right and source_fresh:
                self._publish_pose("right", right, yaw_offset)
            joy_left = left

        axes, buttons = joy_payload(joy_left, right, self.grip_threshold)
        joy = Joy()
        joy.header.stamp = self.get_clock().now().to_msg()
        joy.axes = axes
        joy.buttons = buttons
        joy_changed = (
            self._last_axes is None
            or self._last_buttons is None
            or any(
                abs(current - previous) > 1e-6
                for current, previous in zip(axes, self._last_axes)
            )
            or buttons != self._last_buttons
        )
        if guarded or joy_changed:
            self.button_publisher.publish(joy)
            self._last_axes = list(axes)
            self._last_buttons = list(buttons)
        if self._trace_writer is not None:
            try:
                self._trace_writer.writerow([
                    "%.6f" % time.monotonic(),
                    str(self._safe_value(self.source_timestamp_getter, 0)),
                    "%.5f" % axes[4], "%.5f" % axes[5],
                    "%.5f" % axes[6], "%.5f" % axes[7],
                    "%.3f" % axes[0], "%.3f" % axes[1],
                    "%.3f" % axes[2], "%.3f" % axes[3],
                    "1" if joy_changed else "0"])
                self._trace_file.flush()
            except Exception:  # noqa: BLE001
                pass

        if (
            not source_fresh
            and time.monotonic() - self._last_warning_time > 5.0
        ):
            self.get_logger().warning(
                "No tracked Quest controllers; check PC-service, Quest app, "
                "tracking, and Send"
            )
            self._last_warning_time = time.monotonic()

        if now_mono - self._last_source_health_mono >= health_period:
            self._publish_source_health(now_mono, source_fresh)

    def close(self):
        if self._sdk_initialized and self._xrt is not None:
            try:
                self._xrt.close()
            except Exception:
                pass
            self._sdk_initialized = False


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = XrtTeleopBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError, ValueError) as exc:
        if isinstance(exc, (RuntimeError, ValueError)):
            print("[xrt_teleop_bridge] %s" % exc)
            exit_code = 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
