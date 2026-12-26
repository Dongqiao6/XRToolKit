import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Forwarded to RC_ctrl.launch.py so the arm IPs can be overridden from here,
    # e.g.  ros2 launch jaka_driver dual_arm_teleop.launch.py robot_left_ip:=192.168.71.36
    robot_left_ip_arg = DeclareLaunchArgument(
        'robot_left_ip', default_value='192.168.71.37',
        description='IP address of the left JAKA robot')
    robot_right_ip_arg = DeclareLaunchArgument(
        'robot_right_ip', default_value='192.168.71.36',
        description='IP address of the right JAKA robot')
    gripper_force_arg = DeclareLaunchArgument(
        'gripper_force', default_value='20', description='PGI force percentage (20..100)')
    gripper_speed_arg = DeclareLaunchArgument(
        'gripper_speed', default_value='100', description='PGI speed percentage (1..100)')
    gripper_baudrate_arg = DeclareLaunchArgument(
        'gripper_baudrate', default_value='115200',
        description='PGI RS485 baud rate (default 115200)')
    gripper_rs485_channel_arg = DeclareLaunchArgument(
        'gripper_rs485_channel', default_value='1',
        description='JAKA SDK RS485 channel: 0=RS485H/TIO channel 1, 1=RS485L/TIO channel 2')
    gripper_slave_id_arg = DeclareLaunchArgument(
        'gripper_slave_id', default_value='1', description='PGI Modbus slave ID')
    gripper_open_position_arg = DeclareLaunchArgument(
        'gripper_open_position', default_value='1000',
        description='PGI open target in per mille (0..1000)')
    gripper_closed_position_arg = DeclareLaunchArgument(
        'gripper_closed_position', default_value='0',
        description='PGI closed target in per mille (0..1000)')
    gripper_linear_arg = DeclareLaunchArgument(
        'gripper_linear', default_value='true',
        description='Use linear (analog axes) control for gripper by default')
    gripper_trigger_deadband_arg = DeclareLaunchArgument(
        'gripper_trigger_deadband', default_value='0.02',
        description='Minimal change in analog trigger to send a new Grip()')
    gripper_initialize_arg = DeclareLaunchArgument(
        'gripper_initialize', default_value='true',
        description='Initialize PGI grippers during node startup')
    gripper_initialize_command_arg = DeclareLaunchArgument(
        'gripper_initialize_command', default_value='1',
        description='PGI initialization command: 1 or 165 (0xA5)')
    gripper_initialize_delay_arg = DeclareLaunchArgument(
        'gripper_initialize_delay_ms', default_value='2000',
        description='Wait time after PGI initialization command')
    gripper_configure_tio_arg = DeclareLaunchArgument(
        'gripper_configure_tio', default_value='false',
        description='Configure TIO via SDK; false uses the JAKA App saved configuration')
    gripper_enable_tio_power_arg = DeclareLaunchArgument(
        'gripper_enable_tio_power', default_value='true',
        description='Enable JAKA TIO voltage output for the grippers')
    gripper_tio_voltage_arg = DeclareLaunchArgument(
        'gripper_tio_voltage', default_value='0',
        description='JAKA TIO output voltage: 0=24 V, 1=12 V')
    gripper_use_button_arg = DeclareLaunchArgument(
        'gripper_use_button', default_value='false',
        description='Use only Joy.buttons; default also accepts digital trigger fallback')
    gripper_button_index_arg = DeclareLaunchArgument(
        'gripper_button_index', default_value='-1',
        description='Joy.buttons index; -1 selects left LTr=10 or right RTr=11')
    use_rpy_ctrl_arg = DeclareLaunchArgument(
        'use_rpy_ctrl', default_value='false',
        description='true = 6D teleop including orientation; false = position only')
    rotation_scale_arg = DeclareLaunchArgument(
        'rotation_scale', default_value='0.5',
        description='Relative controller rotation mapped to robot orientation (0..1)')
    rotation_gain_arg = DeclareLaunchArgument(
        'rotation_gain', default_value='0.5',
        description='Fraction of remaining controller rotation applied per cycle (0..1)')
    rotation_deadband_arg = DeclareLaunchArgument(
        'rotation_deadband_rad', default_value='0.005',
        description='Ignore controller orientation changes below this angle in radians')
    rotation_max_step_arg = DeclareLaunchArgument(
        'rotation_max_step_rad', default_value='0.0015',
        description='Maximum commanded rotation per 8 ms servo cycle in radians')
    rotation_sign_arg = DeclareLaunchArgument(
        'rotation_sign', default_value='1',
        description='Robot rotation direction: 1 or -1, applied to all rotation axes')
    grip_press_threshold_arg = DeclareLaunchArgument(
        'grip_press_threshold', default_value='0.6',
        description='Grip value required to engage arm control')
    grip_release_threshold_arg = DeclareLaunchArgument(
        'grip_release_threshold', default_value='0.4',
        description='Grip value below which arm control is released')
    enable_y_limit_arg = DeclareLaunchArgument(
        'enable_y_limit', default_value='true',
        description='true = clamp arm TCP y (left > -110 mm, right < 110 mm)')
    servo_max_tran_step_mm_arg = DeclareLaunchArgument(
        'servo_max_tran_step_mm', default_value='2.0',
        description='Translation step cap per 8 ms cycle in mm (2.0 = 250 mm/s)')
    servo_trans_accel_mm_s2_arg = DeclareLaunchArgument(
        'servo_trans_accel_mm_s2', default_value='1500.0',
        description='Cartesian acceleration limit for the per-cycle increment (0 disables)')
    servo_singularity_slowdown_arg = DeclareLaunchArgument(
        'servo_singularity_slowdown', default_value='true',
        description='Scale translation and rotation steps down near the wrist singularity')
    servo_timer_driven_arg = DeclareLaunchArgument(
        'servo_timer_driven', default_value='false',
        description='true = drive servo_p from the 8 ms timer, false = from pose messages')
    servo_min_period_ms_arg = DeclareLaunchArgument(
        'servo_min_period_ms', default_value='8.5',
        description='Minimum spacing between message-driven servo_p commands in ms')
    servo_feedback_budget_us_arg = DeclareLaunchArgument(
        'servo_feedback_budget_us', default_value='200.0',
        description='Average feedback-poll budget per 8 ms cycle in us; larger '
                    'values shrink the decimation stride (1500 => poll every cycle)')
    debug_arg = DeclareLaunchArgument(
        'debug', default_value='false',
        description='Enable debug logging for rc_ctrl_node')
    xrt_publish_rate_arg = DeclareLaunchArgument(
        'xrt_publish_rate', default_value='125.0',
        description='XRoboToolkit pose and Joy publication rate in Hz')
    xrt_smooth_alpha_arg = DeclareLaunchArgument(
        'xrt_smooth_alpha', default_value='0.4',
        description='XRoboToolkit pose low-pass coefficient (0 disables filtering)')
    xrt_grip_threshold_arg = DeclareLaunchArgument(
        'xrt_grip_threshold', default_value='0.5',
        description='Threshold used for the digital LG/RG and LTr/RTr Joy buttons')
    headset_yaw_offset_arg = DeclareLaunchArgument(
        'headset_yaw_offset_deg', default_value='0.0',
        description=(
            'Extra yaw (deg) about the robot base z axis applied to headset '
            'poses; 180 corrects a headset tracking frame anchored opposite '
            'to the robot'))
    start_amr_arg = DeclareLaunchArgument(
        'start_amr', default_value='true',
        description='false = do not start the AMR chassis controller')
    connect_ip_arg = DeclareLaunchArgument(
        'connect_ip', default_value='192.168.71.50',
        description='AMR controller IP; used only when start_amr:=true')

    rc_ctrl_arg = DeclareLaunchArgument(
        'rc_ctrl', default_value='true',
        description='false = do not start the arm control nodes')
    use_edg_arg = DeclareLaunchArgument(
        'use_edg', default_value='true',
        description='true = EDG Cartesian node (default), false = legacy servo_p node')
    edg_client_ip_arg = DeclareLaunchArgument(
        'edg_client_ip', default_value='192.168.71.51',
        description='Client NIC IP for EDG feedback')
    edg_left_port_arg = DeclareLaunchArgument(
        'edg_left_port', default_value='10010',
        description='EDG feedback UDP port for the left arm')
    edg_right_port_arg = DeclareLaunchArgument(
        'edg_right_port', default_value='10011',
        description='EDG feedback UDP port for the right arm')
    edg_enable_gripper_arg = DeclareLaunchArgument(
        'edg_enable_gripper', default_value='false',
        description='true = enable PGI gripper with the EDG node')
    # The XRoboToolkit bridge publishes the same topics that quest_reader used,
    # so the JAKA and AMR consumers remain unchanged.
    xrt_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('xrt_teleop'), 'launch', 'xrt_bridge.launch.py'])
        ]),
        launch_arguments={
            'publish_rate': LaunchConfiguration('xrt_publish_rate'),
            'smooth_alpha': LaunchConfiguration('xrt_smooth_alpha'),
            'grip_threshold': LaunchConfiguration('xrt_grip_threshold'),
            'headset_yaw_offset_deg': LaunchConfiguration('headset_yaw_offset_deg'),
        }.items(),
    )
    rc_ctrl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('jaka_driver'), 'launch', 'RC_ctrl.launch.py'])
        ]),
        launch_arguments={
            'rc_ctrl': LaunchConfiguration('rc_ctrl'),
            'use_edg': LaunchConfiguration('use_edg'),
            'edg_client_ip': LaunchConfiguration('edg_client_ip'),
            'edg_left_port': LaunchConfiguration('edg_left_port'),
            'edg_right_port': LaunchConfiguration('edg_right_port'),
            'edg_enable_gripper': LaunchConfiguration('edg_enable_gripper'),
            'robot_left_ip': LaunchConfiguration('robot_left_ip'),
            'robot_right_ip': LaunchConfiguration('robot_right_ip'),
            'gripper_force': LaunchConfiguration('gripper_force'),
            'gripper_speed': LaunchConfiguration('gripper_speed'),
            'gripper_baudrate': LaunchConfiguration('gripper_baudrate'),
            'gripper_rs485_channel': LaunchConfiguration('gripper_rs485_channel'),
            'gripper_slave_id': LaunchConfiguration('gripper_slave_id'),
            'gripper_open_position': LaunchConfiguration('gripper_open_position'),
            'gripper_closed_position': LaunchConfiguration('gripper_closed_position'),
            'gripper_linear': LaunchConfiguration('gripper_linear'),
            'gripper_trigger_deadband': LaunchConfiguration('gripper_trigger_deadband'),
            'gripper_initialize': LaunchConfiguration('gripper_initialize'),
            'gripper_initialize_command': LaunchConfiguration('gripper_initialize_command'),
            'gripper_initialize_delay_ms': LaunchConfiguration('gripper_initialize_delay_ms'),
            'gripper_configure_tio': LaunchConfiguration('gripper_configure_tio'),
            'gripper_enable_tio_power': LaunchConfiguration('gripper_enable_tio_power'),
            'gripper_tio_voltage': LaunchConfiguration('gripper_tio_voltage'),
            'gripper_use_button': LaunchConfiguration('gripper_use_button'),
            'gripper_button_index': LaunchConfiguration('gripper_button_index'),
            'use_rpy_ctrl': LaunchConfiguration('use_rpy_ctrl'),
            'rotation_scale': LaunchConfiguration('rotation_scale'),
            'rotation_gain': LaunchConfiguration('rotation_gain'),
            'rotation_deadband_rad': LaunchConfiguration('rotation_deadband_rad'),
            'rotation_max_step_rad': LaunchConfiguration('rotation_max_step_rad'),
            'rotation_sign': LaunchConfiguration('rotation_sign'),
            'grip_press_threshold': LaunchConfiguration('grip_press_threshold'),
            'grip_release_threshold': LaunchConfiguration('grip_release_threshold'),
            'enable_y_limit': LaunchConfiguration('enable_y_limit'),
            'servo_max_tran_step_mm': LaunchConfiguration('servo_max_tran_step_mm'),
            'servo_trans_accel_mm_s2': LaunchConfiguration('servo_trans_accel_mm_s2'),
            'servo_singularity_slowdown': LaunchConfiguration('servo_singularity_slowdown'),
            'servo_timer_driven': LaunchConfiguration('servo_timer_driven'),
            'servo_min_period_ms': LaunchConfiguration('servo_min_period_ms'),
            'servo_feedback_budget_us': LaunchConfiguration('servo_feedback_budget_us'),
            'debug': LaunchConfiguration('debug'),
        }.items(),
    )
    amr_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('sr_amr_control'), 'launch', 'amr_control.launch.py'])
        ]),
        condition=IfCondition(LaunchConfiguration('start_amr')),
        launch_arguments={
            'connect_ip': LaunchConfiguration('connect_ip'),
        }.items(),
    )

    return LaunchDescription([
        robot_left_ip_arg,
        robot_right_ip_arg,
        gripper_force_arg,
        gripper_speed_arg,
        gripper_baudrate_arg,
        gripper_rs485_channel_arg,
        gripper_slave_id_arg,
        gripper_open_position_arg,
        gripper_closed_position_arg,
        gripper_linear_arg,
        gripper_trigger_deadband_arg,
        gripper_initialize_arg,
        gripper_initialize_command_arg,
        gripper_initialize_delay_arg,
        gripper_configure_tio_arg,
        gripper_enable_tio_power_arg,
        gripper_tio_voltage_arg,
        gripper_use_button_arg,
        gripper_button_index_arg,
        use_rpy_ctrl_arg,
        rotation_scale_arg,
        rotation_gain_arg,
        rotation_deadband_arg,
        rotation_max_step_arg,
        rotation_sign_arg,
        grip_press_threshold_arg,
        grip_release_threshold_arg,
        enable_y_limit_arg,
        servo_max_tran_step_mm_arg,
        servo_trans_accel_mm_s2_arg,
        servo_singularity_slowdown_arg,
        servo_timer_driven_arg,
        servo_min_period_ms_arg,
        servo_feedback_budget_us_arg,
        debug_arg,
        xrt_publish_rate_arg,
        xrt_smooth_alpha_arg,
        xrt_grip_threshold_arg,
        headset_yaw_offset_arg,
        start_amr_arg,
        connect_ip_arg,
        rc_ctrl_arg,
        use_edg_arg,
        edg_client_ip_arg,
        edg_left_port_arg,
        edg_right_port_arg,
        edg_enable_gripper_arg,
        xrt_bridge_launch,
        rc_ctrl_launch,
        amr_control_launch,
    ])
