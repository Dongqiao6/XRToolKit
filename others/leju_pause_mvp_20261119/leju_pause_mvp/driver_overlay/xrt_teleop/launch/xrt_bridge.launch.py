import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _project_python_prefix():
    venv = os.environ.get("XRT_VENV", "")
    interpreter = os.path.join(venv, "bin", "python")
    if not venv or not os.path.isfile(interpreter):
        raise RuntimeError(
            "XRT_VENV is not set or invalid; source demo/setup.zsh before launching"
        )
    return [interpreter]


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory("xrt_teleop"), "config", "xrt_bridge.yaml"
    )

    publish_rate_arg = DeclareLaunchArgument(
        "publish_rate", default_value="125.0",
        description="Pose and Joy publication rate in Hz"
    )
    smooth_alpha_arg = DeclareLaunchArgument(
        "smooth_alpha", default_value="0.4",
        description="Pose low-pass coefficient: 0 disables filtering, 1 follows raw"
    )
    grip_threshold_arg = DeclareLaunchArgument(
        "grip_threshold", default_value="0.5",
        description="Grip value used to classify the digital LG/RG buttons"
    )
    legacy_toggle_arg = DeclareLaunchArgument(
        "legacy_dual_arm_toggle", default_value="true",
        description=(
            "Legacy teleop: right B toggles right-controller-drives-both-arms. "
            "New supervisor stack must pass false so B stays gripper adjust."))
    headset_yaw_offset_arg = DeclareLaunchArgument(
        "headset_yaw_offset_deg", default_value="0.0",
        description=(
            "Extra yaw (deg) about the robot base z axis applied to headset "
            "poses; 180 corrects a headset tracking frame that was anchored "
            "facing the opposite way"
        )
    )
    # The task process must be the only writer.  Publishing the handle pose
    # and Grip on the legacy ``/rc_ctrl/*`` names would keep rc_ctrl's own
    # direct-from-handle path armed (target_callback + grip takeover), so a
    # Grip press would move the arm without the task process knowing.
    # The defaults are unchanged for the old teleop; the task round passes
    # ``/xrt/*`` names instead.
    left_target_topic_arg = DeclareLaunchArgument(
        "left_target_topic", default_value="/rc_ctrl/left_target",
        description="PoseStamped topic for the left handle target"
    )
    right_target_topic_arg = DeclareLaunchArgument(
        "right_target_topic", default_value="/rc_ctrl/right_target",
        description="PoseStamped topic for the right handle target"
    )
    button_topic_arg = DeclareLaunchArgument(
        "button_topic", default_value="/rc_ctrl/button",
        description="Joy topic carrying grip/trigger/stick/buttons"
    )
    source_health_topic_arg = DeclareLaunchArgument(
        "source_health_topic", default_value="/rc_ctrl/source_health",
        description="String JSON tracking-health topic"
    )

    guarded_arg = DeclareLaunchArgument(
        "guarded_joy_stream", default_value="false",
        description="Require advancing SDK source packets, disable legacy Joy behavior",
    )
    stamp_arg = DeclareLaunchArgument(
        "source_timestamp_getter", default_value="get_motion_timestamp_ns",
        description="SDK function returning timestamp of the controller source packet",
    )
    timeout_arg = DeclareLaunchArgument(
        "source_timeout_ms", default_value="1500.0",
        description="Maximum source stall before stopping publication",
    )

    bridge_node = Node(
        package="xrt_teleop",
        executable="xrt_bridge",
        name="xrt_teleop_bridge",
        output="screen",
        prefix=_project_python_prefix(),
        on_exit=Shutdown(reason="XRoboToolkit bridge exited"),
        parameters=[
            config_file,
            {
                "publish_rate": ParameterValue(
                    LaunchConfiguration("publish_rate"), value_type=float
                ),
                "smooth_alpha": ParameterValue(
                    LaunchConfiguration("smooth_alpha"), value_type=float
                ),
                "grip_threshold": ParameterValue(
                    LaunchConfiguration("grip_threshold"), value_type=float
                ),
                "headset_yaw_offset_deg": ParameterValue(
                    LaunchConfiguration("headset_yaw_offset_deg"), value_type=float
                ),
                "legacy_dual_arm_toggle": ParameterValue(
                    LaunchConfiguration("legacy_dual_arm_toggle"), value_type=bool
                ),
                "left_target_topic": LaunchConfiguration("left_target_topic"),
                "right_target_topic": LaunchConfiguration("right_target_topic"),
                "button_topic": LaunchConfiguration("button_topic"),
                "source_health_topic": LaunchConfiguration("source_health_topic"),
                "guarded_joy_stream": ParameterValue(
                    LaunchConfiguration("guarded_joy_stream"), value_type=bool),
                "source_timestamp_getter": LaunchConfiguration("source_timestamp_getter"),
                "source_timeout_ms": ParameterValue(
                    LaunchConfiguration("source_timeout_ms"), value_type=float),
            },
        ],
    )

    return LaunchDescription([
        publish_rate_arg,
        smooth_alpha_arg,
        grip_threshold_arg,
        legacy_toggle_arg,
        headset_yaw_offset_arg,
        left_target_topic_arg,
        right_target_topic_arg,
        button_topic_arg,
        source_health_topic_arg,
        guarded_arg,
        stamp_arg,
        timeout_arg,
        bridge_node,
    ])
