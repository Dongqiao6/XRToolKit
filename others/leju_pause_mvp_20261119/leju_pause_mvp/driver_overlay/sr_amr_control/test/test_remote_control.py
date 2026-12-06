import asyncio
import time
import importlib.util
import json
import sys
import types
import unittest
from pathlib import Path
from unittest import mock


class Twist:
  def __init__(self):
    self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
    self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


class TwistStamped:
  def __init__(self, twist=None, stamp_ns=None, frame='base_link'):
    sec, nanosec = divmod(time.time_ns() if stamp_ns is None else stamp_ns, 10**9)
    self.header = types.SimpleNamespace(
      frame_id=frame, stamp=types.SimpleNamespace(sec=sec, nanosec=nanosec)
    )
    self.twist = twist or Twist()


class Joy:
  def __init__(self, axes=None, buttons=None):
    self.axes = list(axes or [])
    self.buttons = list(buttons or [])


class SetBool:
  class Request:
    def __init__(self, data=False):
      self.data = data

  class Response:
    def __init__(self):
      self.success = False
      self.message = ''


class RequestFailedError(Exception):
  def __init__(self, result_code):
    super().__init__(result_code)
    self.result_code = result_code


def _install_ros_stubs():
  geometry_msgs = types.ModuleType('geometry_msgs')
  geometry_msgs_msg = types.ModuleType('geometry_msgs.msg')
  geometry_msgs_msg.Twist = Twist
  geometry_msgs_msg.TwistStamped = TwistStamped

  sensor_msgs = types.ModuleType('sensor_msgs')
  sensor_msgs_msg = types.ModuleType('sensor_msgs.msg')
  sensor_msgs_msg.Joy = Joy

  rclpy = types.ModuleType('rclpy')
  callback_groups = types.ModuleType('rclpy.callback_groups')
  callback_groups.MutuallyExclusiveCallbackGroup = type(
    'MutuallyExclusiveCallbackGroup',
    (),
    {'__init__': lambda self, *args, **kwargs: None},
  )
  node_module = types.ModuleType('rclpy.node')
  node_module.Node = object

  sros_sdk_py = types.ModuleType('sros_sdk_py')
  sros_sdk_py.SrpClient = object
  sros_sdk_py.SrpConnectionConfig = object
  main_pb2 = types.ModuleType('sros_sdk_py.main_pb2')
  main_pb2.SystemState = type(
    'SystemState',
    (),
    {
      'OperationState': type('OperationState', (), {'OPERATION_MANUAL': 'manual'}),
      'EmergencyState': type(
        'EmergencyState',
        (),
        {
          'STATE_EMERGENCY_NA': 0,
          'STATE_EMERGENCY_NONE': 1,
          'STATE_EMERGENCY_TRIGGER': 2,
          'STATE_EMERGENCY_RECOVERABLE': 3,
        },
      ),
    },
  )
  srp = types.ModuleType('sros_sdk_py.srp')
  srp.RequestFailedError = RequestFailedError

  std_srvs = types.ModuleType('std_srvs')
  std_srvs_srv = types.ModuleType('std_srvs.srv')
  std_srvs_srv.SetBool = SetBool
  std_msgs = types.ModuleType('std_msgs')
  std_msgs_msg = types.ModuleType('std_msgs.msg')
  std_msgs_msg.String = types.SimpleNamespace
  ros_bridge = types.ModuleType('sr_amr_control.utils.ros_bridge')
  ros_bridge.ros_to_srp_unit = lambda value: value * 1000.0

  return {
    'geometry_msgs': geometry_msgs,
    'geometry_msgs.msg': geometry_msgs_msg,
    'sensor_msgs': sensor_msgs,
    'sensor_msgs.msg': sensor_msgs_msg,
    'rclpy': rclpy,
    'rclpy.callback_groups': callback_groups,
    'rclpy.node': node_module,
    'sros_sdk_py': sros_sdk_py,
    'sros_sdk_py.main_pb2': main_pb2,
    'sros_sdk_py.srp': srp,
    'std_srvs': std_srvs,
    'std_srvs.srv': std_srvs_srv,
    'std_msgs': std_msgs,
    'std_msgs.msg': std_msgs_msg,
    'sr_amr_control.utils.ros_bridge': ros_bridge,
  }


def _load_remote_controller():
  package_dir = Path(__file__).resolve().parents[1] / 'sr_amr_control'
  stubs = _install_ros_stubs()
  stubs['sr_amr_control'] = types.ModuleType('sr_amr_control')
  stubs['sr_amr_control'].__path__ = []
  stubs['sr_amr_control.utils'] = types.ModuleType('sr_amr_control.utils')
  stubs['sr_amr_control.utils'].__path__ = []
  spec = importlib.util.spec_from_file_location(
    'sr_amr_control.remote_control', package_dir / 'remote_control.py'
  )
  module = importlib.util.module_from_spec(spec)
  with mock.patch.dict(sys.modules, stubs):
    spec.loader.exec_module(module)
  return module.RemoteController


class FakeLogger:
  def __init__(self):
    self.errors = []
    self.infos = []
    self.warnings = []

  def error(self, message):
    self.errors.append(message)

  def info(self, message):
    self.infos.append(message)

  def warning(self, message):
    self.warnings.append(message)


class FakeNode:
  def __init__(self):
    self.logger = FakeLogger()
    self.parameters = {}
    self.subscriptions = []
    self.published = []
    self.publishers = []

  def create_service(self, *args, **kwargs):
    return (args, kwargs)

  def create_subscription(self, *args, **kwargs):
    self.subscriptions.append(args[1])
    return types.SimpleNamespace(topic_name='/sr_amr_control/' + args[1])

  def create_publisher(self, *args):
    return types.SimpleNamespace(publish=self.published.append)

  def get_publishers_info_by_topic(self, topic):
    return self.publishers

  def create_timer(self, period, callback, *args, **kwargs):
    self.watchdog_callback = callback
    self.watchdog_period = period
    return (period, callback)

  def declare_parameter(self, name, default_value=None, descriptor=None):
    value = self.parameters.get(name, default_value)
    return types.SimpleNamespace(value=value)

  def get_logger(self):
    return self.logger


class FakeSrpClient:
  def __init__(self):
    self.remote_control_requests = []
    self.oba_requests = []
    self.speed_requests = []
    self.emergency_stop_calls = []
    self.release_emergency_stop_calls = []
    self.system_state = None
    self.system_state_callbacks = []

  def set_remote_control(self, enabled):
    self.remote_control_requests.append(enabled)
    if self.system_state is not None:
      self.system_state.operation_state = 'manual' if enabled else 'idle'
      for callback in self.system_state_callbacks:
        callback(self.system_state)

  def add_system_state_callback(self, callback):
    self.system_state_callbacks.append(callback)

  def set_remote_control_oba(self, enabled):
    self.oba_requests.append(enabled)

  def set_remote_control_speed(self, linear_x, linear_y, angular_z):
    self.speed_requests.append((linear_x, linear_y, angular_z))

  def emergency_stop(self):
    self.emergency_stop_calls.append(True)

  def release_emergency_stop(self):
    self.release_emergency_stop_calls.append(True)

  def get_current_system_state(self):
    return self.system_state

  @property
  def _system_state(self):
    return self.system_state


class FakeStateChecker:
  def __init__(self, remote_statuses):
    self.remote_statuses = list(remote_statuses)

  def check_remote_control_status(self, enabled):
    if not self.remote_statuses:
      return False
    return self.remote_statuses.pop(0) == enabled


def make_cmd_vel(linear_x=0.5, linear_y=-0.25, angular_z=0.1):
  msg = Twist()
  msg.linear.x = linear_x
  msg.linear.y = linear_y
  msg.angular.z = angular_z
  return msg


def make_joy(left_x=0.0, left_y=0.0, buttons=None):
  axes = [0.0, 0.0, 0.0, 0.0, left_x, left_y, 0.0, 0.0]
  return Joy(axes=axes, buttons=buttons)


class FakeSystemState:
  def __init__(self, emergency_state=1, operation_state=None):
    self.emergency_state = emergency_state
    self.operation_state = operation_state
    self.manual_control_oba_state = True
    self.motion_feedback_present = True

  def HasField(self, name):
    return name == 'mc_state' and self.motion_feedback_present


class TestRemoteController(unittest.TestCase):
  def test_successful_enable_opens_cmd_vel_gate(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._state_checker = FakeStateChecker([True])

    response = controller._handle_remote_control_enabled(
      SetBool.Request(data=True), SetBool.Response()
    )
    controller._handle_cmd_vel(make_cmd_vel())

    self.assertTrue(response.success)
    self.assertTrue(controller._remote_control_enabled)
    self.assertEqual(srp_client.remote_control_requests, [True])
    self.assertEqual(srp_client.oba_requests, [])
    self.assertEqual(srp_client.speed_requests, [(500, -250, 100)])

  def test_successful_disable_closes_cmd_vel_gate(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True
    controller._state_checker = FakeStateChecker([False])

    response = controller._handle_remote_control_enabled(
      SetBool.Request(data=False), SetBool.Response()
    )
    controller._handle_cmd_vel(make_cmd_vel())

    self.assertTrue(response.success)
    self.assertFalse(controller._remote_control_enabled)
    self.assertEqual(srp_client.remote_control_requests, [False])
    self.assertEqual(srp_client.oba_requests, [])
    self.assertEqual(srp_client.speed_requests, [])

  def test_timeout_preserves_previous_cmd_vel_gate(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._TIMEOUT_SEC = 0
    controller._remote_control_enabled = False
    controller._state_checker = FakeStateChecker([])

    response = controller._handle_remote_control_enabled(
      SetBool.Request(data=True), SetBool.Response()
    )
    controller._handle_cmd_vel(make_cmd_vel())

    self.assertFalse(response.success)
    self.assertFalse(controller._remote_control_enabled)
    self.assertEqual(srp_client.remote_control_requests, [True])
    self.assertEqual(srp_client.oba_requests, [])
    self.assertEqual(srp_client.speed_requests, [])

  def test_joy_cmd_service_disables_direct_path_and_zeroes_speed(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    response = controller._handle_joy_cmd_enabled(
      SetBool.Request(data=False), SetBool.Response()
    )

    self.assertTrue(response.success)
    self.assertFalse(controller._joy_cmd_enabled)
    # The disable call drops the previously accepted direct-Joy speed.
    self.assertEqual(srp_client.speed_requests, [(0, 0, 0)])

    controller._handle_button(make_joy(left_y=1.0))
    self.assertEqual(srp_client.speed_requests, [(0, 0, 0)])

    response = controller._handle_joy_cmd_enabled(
      SetBool.Request(data=True), SetBool.Response()
    )
    self.assertTrue(response.success)
    controller._handle_button(make_joy(left_y=1.0))
    self.assertEqual(srp_client.speed_requests, [(0, 0, 0), (500, 0, 0)])

  def test_joy_cmd_disabled_at_startup_ignores_joystick(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    node = FakeNode()
    node.parameters['joy_cmd_enabled'] = False
    controller = remote_controller(node, srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(left_y=1.0))

    self.assertEqual(srp_client.speed_requests, [])

  def test_joy_centered_maps_to_stop(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy())

    self.assertEqual(srp_client.speed_requests, [(0, 0, 0)])

  def test_joy_forward_is_linear(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(left_y=1.0))

    self.assertEqual(srp_client.speed_requests, [(500, 0, 0)])

  def test_joy_backward_is_linear(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(left_y=-1.0))

    self.assertEqual(srp_client.speed_requests, [(-500, 0, 0)])

  def test_joy_left_is_angular(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(left_x=-1.0))

    self.assertEqual(srp_client.speed_requests, [(0, 0, 800)])

  def test_joy_right_is_angular(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(left_x=1.0))

    self.assertEqual(srp_client.speed_requests, [(0, 0, -800)])

  def test_joy_deadzone_blocks_motion(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(left_x=0.1, left_y=0.0))

    self.assertEqual(srp_client.speed_requests, [(0, 0, 0)])

  def test_joy_uses_dominant_axis(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(left_x=0.4, left_y=0.6))

    self.assertEqual(srp_client.speed_requests, [(250, 0, 0)])

  def test_x_button_triggers_emergency_stop(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller._handle_button(make_joy(buttons=[1, 0]))

    self.assertEqual(srp_client.remote_control_requests, [False])
    self.assertEqual(srp_client.emergency_stop_calls, [True])
    self.assertFalse(controller._remote_control_enabled)

  def test_x_button_triggers_emergency_stop_even_if_exit_manual_fails(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()

    def fail_set_remote_control(enabled):
      raise RequestFailedError(70001)

    srp_client.set_remote_control = fail_set_remote_control
    controller = remote_controller(FakeNode(), srp_client)

    controller._handle_button(make_joy(buttons=[1, 0]))

    self.assertEqual(srp_client.emergency_stop_calls, [True])
    self.assertFalse(controller._remote_control_enabled)

  def test_x_button_only_triggers_on_rising_edge(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)

    controller._handle_button(make_joy(buttons=[1, 0]))
    controller._handle_button(make_joy(buttons=[1, 0]))

    self.assertEqual(srp_client.emergency_stop_calls, [True])

  def test_y_button_enables_remote_control_without_emergency_stop(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    srp_client.system_state = FakeSystemState(emergency_state=1)  # STATE_EMERGENCY_NONE
    controller._state_checker = FakeStateChecker([True])

    controller._handle_button(make_joy(buttons=[0, 1]))

    # 没有急停时 cancelEmergencyState 会返回 30001，不能因此中止：必须直接
    # 打开手动控制，否则底盘永远不会响应摇杆。
    self.assertEqual(srp_client.release_emergency_stop_calls, [])
    self.assertEqual(srp_client.remote_control_requests, [True])
    self.assertEqual(srp_client.oba_requests, [])
    self.assertTrue(controller._remote_control_enabled)

  def test_y_button_releases_estop_before_enabling(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    srp_client.system_state = FakeSystemState(emergency_state=2)  # TRIGGER
    controller._wait_until_emergency_released = lambda timeout=5.0: True
    controller._state_checker = FakeStateChecker([True])

    controller._handle_button(make_joy(buttons=[0, 1]))

    self.assertEqual(srp_client.release_emergency_stop_calls, [True])
    self.assertEqual(srp_client.remote_control_requests, [True])
    self.assertTrue(controller._remote_control_enabled)

  def test_y_button_tolerates_cancel_emergency_30001_when_state_is_clear(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    srp_client.system_state = FakeSystemState(emergency_state=2)

    def fail_release():
      srp_client.release_emergency_stop_calls.append(True)
      srp_client.system_state = FakeSystemState(emergency_state=1)
      raise RequestFailedError(30001)

    srp_client.release_emergency_stop = fail_release
    controller._wait_until_emergency_released = lambda timeout=5.0: True
    controller._state_checker = FakeStateChecker([True])

    controller._handle_button(make_joy(buttons=[0, 1]))

    self.assertEqual(srp_client.release_emergency_stop_calls, [True])
    self.assertEqual(srp_client.remote_control_requests, [True])
    self.assertTrue(controller._remote_control_enabled)

  def test_y_button_only_triggers_on_rising_edge(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    srp_client.system_state = FakeSystemState(emergency_state=1)
    controller._state_checker = FakeStateChecker([True])

    controller._handle_button(make_joy(buttons=[0, 1]))
    controller._handle_button(make_joy(buttons=[0, 1]))

    self.assertEqual(srp_client.release_emergency_stop_calls, [])
    self.assertEqual(srp_client.remote_control_requests, [True])

  def test_y_button_does_not_enable_when_estop_still_active(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    srp_client.system_state = FakeSystemState(emergency_state=2)
    controller._wait_until_emergency_released = lambda timeout=5.0: False

    controller._handle_button(make_joy(buttons=[0, 1]))

    self.assertEqual(srp_client.release_emergency_stop_calls, [True])
    self.assertEqual(srp_client.remote_control_requests, [])
    self.assertFalse(controller._remote_control_enabled)

  def test_y_button_does_not_enable_when_cancel_emergency_cannot_recover(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    srp_client.system_state = FakeSystemState(emergency_state=2)

    def fail_release():
      srp_client.release_emergency_stop_calls.append(True)
      raise RequestFailedError(30001)

    srp_client.release_emergency_stop = fail_release

    controller._handle_button(make_joy(buttons=[0, 1]))

    self.assertEqual(srp_client.release_emergency_stop_calls, [True])
    self.assertEqual(srp_client.remote_control_requests, [])
    self.assertFalse(controller._remote_control_enabled)

  def test_cmd_vel_is_ignored_and_warned_when_remote_control_disabled(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    node = FakeNode()
    controller = remote_controller(node, srp_client)

    controller._handle_cmd_vel(make_cmd_vel())
    controller._handle_cmd_vel(make_cmd_vel())

    self.assertEqual(srp_client.speed_requests, [])
    self.assertEqual(len(node.logger.warnings), 1)
    self.assertIn('left Y', node.logger.warnings[0])

  def test_shutdown_disables_remote_control(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True

    controller.shutdown()

    self.assertEqual(srp_client.remote_control_requests, [False])
    self.assertFalse(controller._remote_control_enabled)

  def test_shutdown_is_noop_when_remote_control_was_never_enabled(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)

    controller.shutdown()

    self.assertEqual(srp_client.remote_control_requests, [])


class TestBaseWatchdog(unittest.TestCase):
  def test_watchdog_sends_zero_after_timeout(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    controller = remote_controller(FakeNode(), srp_client)
    controller._remote_control_enabled = True
    controller._cmd_vel_timeout = 0.2
    controller._last_cmd_vel_time = time.monotonic() - 1.0
    controller._cmd_vel_watchdog()
    self.assertEqual(srp_client.speed_requests, [(0, 0, 0)])
    self.assertTrue(controller._cmd_vel_timeout_logged)

  def test_explicit_oba_disable_still_available(self):
    remote_controller = _load_remote_controller()
    srp_client = FakeSrpClient()
    node = FakeNode()
    node.parameters['remote_control_disable_oba_on_enable'] = True
    controller = remote_controller(node, srp_client)
    controller._state_checker = FakeStateChecker([True])
    response = controller._handle_remote_control_enabled(
      SetBool.Request(data=True), SetBool.Response()
    )
    self.assertTrue(response.success)
    self.assertEqual(srp_client.oba_requests, [False])
    self.assertIn('OBA disable', ' '.join(node.logger.warnings))

  def test_disable_reenable_never_replays_old_nonzero(self):
    srp_client = FakeSrpClient()
    srp_client.system_state = FakeSystemState(operation_state='idle')
    controller = _load_remote_controller()(FakeNode(), srp_client)
    self.assertTrue(controller._set_remote_control(True)[0])
    controller._handle_cmd_vel(make_cmd_vel(linear_x=0.05, linear_y=0, angular_z=0))
    self.assertTrue(controller._set_remote_control(False)[0])
    self.assertTrue(controller._set_remote_control(True)[0])
    controller._apply_pending()
    self.assertEqual(srp_client.speed_requests, [(50, 0, 0), (0, 0, 0)])

  def test_failed_disable_closes_gate_instead_of_replaying(self):
    srp_client = FakeSrpClient()
    controller = _load_remote_controller()(FakeNode(), srp_client)
    controller._remote_control_enabled = True
    controller._handle_cmd_vel(make_cmd_vel())
    with mock.patch.object(srp_client, 'set_remote_control', side_effect=RequestFailedError(70001)):
      self.assertFalse(controller._set_remote_control(False)[0])
    controller._apply_pending()
    self.assertEqual(srp_client.speed_requests, [(500, -250, 100), (0, 0, 0)])
    self.assertFalse(controller._remote_control_enabled)


class TestGuardedBase(unittest.TestCase):
  def setUp(self):
    self.wall_ns = time.time_ns()
    clock = mock.patch.object(time, 'time_ns', side_effect=lambda: self.wall_ns)
    clock.start()
    self.addCleanup(clock.stop)
    self.node = FakeNode()
    self.node.publishers = [types.SimpleNamespace(
      node_namespace='/', node_name='leju_mvp_control', endpoint_gid=[1] * 24,
    )]
    self.node.parameters['remote_control_disable_oba_on_enable'] = True
    self.client = FakeSrpClient()
    self.client.system_state = FakeSystemState(operation_state='idle')
    self.controller = _load_remote_controller()(self.node, self.client, guarded=True)
    self.assertTrue(self.controller._set_remote_control(True)[0])

  def drive(self, x=0.05, y=0.0, z=0.0, *, stamp_ns=None, frame='base_link'):
    self.wall_ns += 2_000_000
    cmd = TwistStamped(make_cmd_vel(x, y, z), stamp_ns, frame)
    self.controller._handle_guard_cmd_vel(cmd)
    return cmd

  def test_only_dedicated_input_and_oba_cannot_be_disabled(self):
    self.assertEqual(self.node.subscriptions, ['leju_mvp_cmd_vel'])
    self.assertEqual(self.client.oba_requests, [])
    self.assertFalse(self.controller._handle_remote_control_oba_enabled(
      SetBool.Request(False), SetBool.Response()).success)
    self.assertFalse(self.controller._handle_joy_cmd_enabled(
      SetBool.Request(True), SetBool.Response()).success)
    self.controller._handle_button(make_joy(left_y=1.0, buttons=[0, 1]))
    self.controller._handle_cmd_vel(make_cmd_vel())
    self.assertEqual(self.client.speed_requests, [])
    self.assertEqual(self.client.remote_control_requests, [True])

  def test_first_zero_ack_required_and_status_reflects_it(self):
    self.drive()
    self.assertEqual(self.client.speed_requests, [])
    self.controller._publish_guard_status()
    self.drive(0.0)
    self.controller._publish_guard_status()
    first, second = (json.loads(msg.data) for msg in self.node.published)
    self.assertFalse(first['command_primed'])
    self.assertTrue(second['command_primed'])
    self.assertTrue(second['remote_enabled'])
    self.assertGreater(second['sequence'], first['sequence'])
    self.drive()
    self.assertEqual(self.client.speed_requests, [(0, 0, 0), (50, 0, 0)])

  def test_expiry_requires_fresh_zero_before_motion(self):
    self.drive(0.0)
    self.drive()
    self.wall_ns += 400_000_000
    self.controller._apply_pending()
    self.drive()
    self.assertEqual(self.client.speed_requests, [(0, 0, 0), (50, 0, 0), (0, 0, 0)])
    self.drive(0.0)
    self.drive()
    self.assertEqual(self.client.speed_requests[-1], (50, 0, 0))

  def test_invalid_stamps_and_wrong_frame_disarm(self):
    for kwargs in ({'stamp_ns': time.time_ns() - 400_000_000},
                   {'stamp_ns': time.time_ns() + 100_000_000_000},
                   {'frame': 'map'}):
      with self.subTest(kwargs=kwargs):
        self.drive(0.0)
        self.drive()
        self.drive(**kwargs)
        self.drive()
        self.assertEqual(self.client.speed_requests[-2:], [(50, 0, 0), (0, 0, 0)])

  def test_duplicate_and_pre_enable_sample_cannot_prime(self):
    self.drive(0.0, stamp_ns=self.controller._guard_session_start_ns - 1)
    self.drive()
    self.assertEqual(self.client.speed_requests, [(0, 0, 0)])
    self.drive(0.0)
    cmd = self.drive()
    self.controller._handle_guard_cmd_vel(cmd)
    self.assertEqual(self.client.speed_requests[-2:], [(50, 0, 0), (0, 0, 0)])

  def test_second_or_changed_writer_forces_stop_and_new_zero(self):
    self.drive(0.0)
    self.drive()
    original = self.node.publishers[0]
    self.node.publishers.append(types.SimpleNamespace(
      node_namespace='/', node_name='other', endpoint_gid=[2] * 24,
    ))
    self.controller._apply_pending()
    self.node.publishers = [original]
    self.drive()
    self.assertEqual(self.client.speed_requests[-1], (0, 0, 0))
    self.drive(0.0)
    self.drive()
    self.node.publishers[0].endpoint_gid = [3] * 24
    self.controller._apply_pending()
    self.assertEqual(self.client.speed_requests[-2:], [(50, 0, 0), (0, 0, 0)])

  def test_oba_loss_and_bad_vectors_never_send_motion(self):
    self.drive(0.0)
    self.drive()
    self.client.system_state.manual_control_oba_state = False
    self.controller._apply_pending()
    self.assertEqual(self.client.speed_requests[-2:], [(50, 0, 0), (0, 0, 0)])
    self.client.system_state.manual_control_oba_state = True
    for args in ((float('nan'), 0.0, 0.0), (0.11, 0.0, 0.0), (0.05, 0.01, 0.0)):
      self.drive(0.0)
      self.drive(*args)
      self.drive()
      self.assertEqual(self.client.speed_requests[-1], (0, 0, 0))

  def test_sdk_failure_retries_zero_before_any_other_motion(self):
    self.drive(0.0)
    with mock.patch.object(self.client, 'set_remote_control_speed', side_effect=OSError):
      self.drive()
    self.controller._apply_pending()
    self.drive()
    self.assertEqual(self.client.speed_requests, [(0, 0, 0), (0, 0, 0)])

  def test_stale_vendor_cache_cannot_keep_motion_alive(self):
    self.drive(0.0)
    self.drive()
    self.controller._guard_system_state = (time.monotonic() - 1.0, self.client.system_state)
    self.controller._apply_pending()
    self.drive(0.0)
    self.drive()
    self.assertEqual(self.client.speed_requests, [(0, 0, 0), (50, 0, 0), (0, 0, 0)])

  def test_missing_vendor_velocity_group_disarms_even_if_mode_and_oba_are_valid(self):
    self.drive(0.0)
    self.drive()
    self.client.system_state.motion_feedback_present = False
    self.controller._on_guard_system_state(self.client.system_state)
    self.controller._apply_pending()
    self.drive(0.0)
    self.drive()
    self.assertEqual(self.client.speed_requests, [(0, 0, 0), (50, 0, 0), (0, 0, 0)])

  def test_vendor_timeout_on_mode_change_leaves_speed_gate_closed(self):
    self.drive(0.0)
    self.drive()
    with mock.patch.object(self.client, 'set_remote_control', side_effect=asyncio.TimeoutError):
      self.assertFalse(self.controller._set_remote_control(False)[0])
    self.controller._apply_pending()
    self.drive()
    self.assertEqual(self.client.speed_requests, [(0, 0, 0), (50, 0, 0), (0, 0, 0)])
    self.assertFalse(self.controller._remote_control_enabled)


if __name__ == '__main__':
  unittest.main()
