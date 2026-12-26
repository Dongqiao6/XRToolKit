"""Exercise the actual bridge timer callback without hardware or a ROS node."""
from types import SimpleNamespace
from unittest.mock import Mock

from builtin_interfaces.msg import Time

from xrt_teleop.bridge_node import XrtTeleopBridge


def test_unchanged_joy_is_published_each_timer_tick():
    controller = {"pose_valid": True, "grip": 1.0, "trigger": 0.0,
                  "axis": (0.0, 0.0)}
    publish = Mock()
    bridge = SimpleNamespace(
        enable_left=True, enable_right=True, _dual_arm_mode=False,
        _last_yaw_offset=0.0, _last_axes=None, _last_buttons=None,
        grip_threshold=0.5,
        _controller_state=lambda side: dict(controller),
        get_parameter=lambda name: SimpleNamespace(value=0.0),
        _update_dual_arm_mode=lambda right: None,
        _publish_pose=Mock(), button_publisher=SimpleNamespace(publish=publish),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
    )
    for _ in range(50):
        XrtTeleopBridge._publish(bridge)
    assert publish.call_count == 50
    assert all(call.args[0].axes[0] == 1.0 for call in publish.call_args_list)
    controller['grip'] = 0.0
    XrtTeleopBridge._publish(bridge)
    assert publish.call_args.args[0].axes[0] == 0.0
