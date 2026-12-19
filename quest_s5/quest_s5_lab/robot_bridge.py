"""Translate gated WebXR input to the demo EDG driver's ROS message semantics."""
from .robot_gate import RobotGate
from XRToolKit.VR_safe.src.vr_safe_teleop.vr_safe_teleop.xrt_adapter import (
    joy_payload, raw_pose_is_valid, transform_pose,
)
import math
import time


class DriverFeedback:
    def __init__(self, timeout=0.25):
        self.timeout = timeout
        self.arms = {}

    def update(self, side, values, now):
        if side not in ('left', 'right'):
            raise ValueError('invalid arm')
        if len(values) != 18 or not all(math.isfinite(v) for v in values):
            self.arms.pop(side, None)
            return
        self.arms[side] = (now, tuple(values))

    def status(self, now):
        arms = {}
        for side in ('left', 'right'):
            entry = self.arms.get(side)
            fresh = bool(entry and 0 <= now-entry[0] < self.timeout)
            values = entry[1] if fresh else None
            arms[side] = dict(ready=bool(values and all(v == 1.0 for v in values[:3])),
                              tcp=values[5:11] if values else None,
                              joints=values[11:17] if values else None,
                              gripper_configured=bool(values and values[17]),
                              gripped=bool(values and values[3]),
                              latched=bool(values and values[4]))
        return dict(ready=all(arm['ready'] for arm in arms.values()), arms=arms)


class RobotCommands:
    def __init__(self):
        self.gate = RobotGate()

    def update(self, hands, now, enabled):
        gated = self.gate.accept(hands, now, enabled)
        poses = {s: transform_pose(gated[s]['pose']) for s in ('left', 'right')
                 if raw_pose_is_valid(gated[s].get('pose', ())) }
        # X and A are used by the WebXR UI, not the demo's gripper lock.
        left = {k: v for k, v in gated['left'].items() if k not in ('X', 'Y')}
        right = {k: v for k, v in gated['right'].items() if k not in ('A', 'B')}
        joy = joy_payload(left, right)
        return poses, joy


def combined_axes(poses, axes):
    if set(poses) != {'left', 'right'} or len(axes) != 8:
        return []
    result = list(axes)
    for side in ('left', 'right'):
        position, quaternion = poses[side]  # quaternion w, x, y, z
        result.extend(position)
        result.extend(quaternion)
    return result


class RosRobotPublisher:
    """ROS publisher; the caller must provide a fresh frame for every update.

    This adapter does not start or enable the robot driver. The driver's own
    input watchdog remains responsible for loss of this process.
    """
    def __init__(self):
        import rclpy
        from sensor_msgs.msg import Joy
        from std_msgs.msg import Float64MultiArray
        self.rclpy, self.Joy = rclpy, Joy
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('quest_s5_robot_bridge')
        self.joy = self.node.create_publisher(Joy, '/quest_s5/input', 1)
        self.commands = RobotCommands()
        self.feedback = DriverFeedback()
        self.subscriptions = [self.node.create_subscription(
            Float64MultiArray, '/rc_ctrl/' + side + '_state',
            lambda msg, s=side: self.feedback.update(s, msg.data, time.monotonic()), 1)
            for side in ('left', 'right')]

    def status(self, now):
        for _ in range(4):
            self.rclpy.spin_once(self.node, timeout_sec=0)
        return self.feedback.status(time.monotonic())

    def update(self, hands, now, enabled):
        poses, (axes, buttons) = self.commands.update(hands, now, enabled)
        stamp = self.node.get_clock().now().to_msg()
        msg = self.Joy()
        msg.header.stamp = stamp
        msg.axes, msg.buttons = combined_axes(poses, axes), buttons
        self.joy.publish(msg)

    def close(self):
        self.node.destroy_node()
