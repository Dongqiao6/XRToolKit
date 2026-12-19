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

    def update(self, side, message, now):
        if side not in ('left', 'right'):
            raise ValueError('invalid arm')
        try:
            tcp, joints = tuple(message.tcp), tuple(message.joints)
            if len(tcp)!=6 or len(joints)!=6 or not all(math.isfinite(v) for v in tcp+joints):
                raise ValueError('invalid state')
            data=dict(ready=message.connected and message.edg_active and message.feedback_fresh and not message.fault,
                      tcp=tcp, joints=joints, gripped=message.gripped, latched=message.latched,
                      gripper_configured=message.gripper_configured, fault=message.fault)
        except (AttributeError, TypeError, ValueError):
            self.arms.pop(side, None)
            return
        self.arms[side] = (now, data)

    def status(self, now):
        arms = {}
        for side in ('left', 'right'):
            entry = self.arms.get(side)
            fresh = bool(entry and 0 <= now-entry[0] < self.timeout)
            arms[side] = entry[1].copy() if fresh else dict(ready=False, tcp=None, joints=None,
                gripped=False, latched=True, gripper_configured=False, fault=False)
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
        from jaka_msgs.msg import TeleopState
        self.rclpy, self.Joy = rclpy, Joy
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('quest_s5_robot_bridge')
        self.joy = self.node.create_publisher(Joy, '/quest_s5/input', 1)
        self.commands = RobotCommands()
        self.feedback = DriverFeedback()
        self.subscriptions = [self.node.create_subscription(
            TeleopState, '/rc_ctrl/' + side + '_state',
            lambda msg, s=side: self.feedback.update(s, msg, time.monotonic()), 1)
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
