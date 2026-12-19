"""Standalone dual-arm EDG driver; starting it may power and enable the arms."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('robot_left_ip', default_value='192.168.71.37'),
        DeclareLaunchArgument('robot_right_ip', default_value='192.168.71.36'),
        DeclareLaunchArgument('edg_client_ip', default_value='192.168.71.51'),
        DeclareLaunchArgument('edg_left_port', default_value='10010'),
        DeclareLaunchArgument('edg_right_port', default_value='10011'),
        DeclareLaunchArgument('edg_enable_gripper', default_value='false'),
        DeclareLaunchArgument('gripper_initialize', default_value='false'),
    ]
    nodes = []
    for index, side in enumerate(('left', 'right')):
        nodes.append(Node(package='jaka_driver', executable='rc_ctrl_edg_node',
                          name='rc_ctrl_' + side + '_edg', output='screen',
                          parameters=[{
                              'arm_name': side,
                              'robot_ip': LaunchConfiguration('robot_' + side + '_ip'),
                              'target_topic': '/rc_ctrl/' + side + '_target',
                              'button_topic': '/rc_ctrl/button',
                              'grip_axis': index,
                              'gripper_axis': index + 2,
                              'use_rpy_ctrl': True,
                              'edg_client_ip': LaunchConfiguration('edg_client_ip'),
                              'edg_port': ParameterValue(LaunchConfiguration('edg_' + side + '_port'), value_type=int),
                              'edg_enable_gripper': ParameterValue(LaunchConfiguration('edg_enable_gripper'), value_type=bool),
                              'gripper_initialize': ParameterValue(LaunchConfiguration('gripper_initialize'), value_type=bool),
                          }]))
    return LaunchDescription(args + nodes)
