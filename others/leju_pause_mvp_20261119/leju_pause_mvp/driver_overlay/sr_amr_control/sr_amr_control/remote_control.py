import asyncio
import json
import math
import threading
import time
from concurrent.futures import CancelledError
from typing import Optional

from geometry_msgs.msg import Twist, TwistStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from sros_sdk_py import SrpClient
from sros_sdk_py.main_pb2 import SystemState
from sros_sdk_py.srp import RequestFailedError
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .utils.ros_bridge import ros_to_srp_unit


ZERO_SPEED = (0, 0, 0)
GUARD_MAX_AGE_NS = 200_000_000
GUARD_FUTURE_NS = 10_000_000
GUARD_STATE_MAX_AGE_S = 0.8
GUARD_OWNER = ('/', 'leju_mvp_control')
SRP_ERRORS = (RequestFailedError, OSError, asyncio.TimeoutError, CancelledError, RuntimeError)


class RemoteControlStateChecker:
  _srp_client: SrpClient

  def __init__(self, client: SrpClient):
    self._srp_client = client

  def get_remote_control_status(self) -> Optional[bool]:
    system_state = self._srp_client.get_current_system_state()
    if system_state is None:
      return None
    return system_state.operation_state == SystemState.OperationState.OPERATION_MANUAL

  def get_remote_control_oba_status(self) -> Optional[bool]:
    system_state = self._srp_client._system_state
    if system_state is None:
      return None
    return system_state.manual_control_oba_state

  def check_remote_control_status(self, enabled: bool) -> bool:
    status = self.get_remote_control_status()
    if status is None:
      return False
    return status == enabled

  def check_remote_control_oba_status(self, enabled: bool) -> bool:
    status = self.get_remote_control_oba_status()
    if status is None:
      return False
    return status == enabled


class RemoteController:
  _node: Node
  _srp_client: SrpClient
  _TIMEOUT_SEC = 5

  # SRP ResultCode 中与手动遥控相关的常见错误，日志里带上含义便于现场排查。
  _RESULT_CODE_HINTS = {
    30001: 'CANCEL_EMERGENCY_CAN_NOT_RECOVER（没有可解除的急停）',
    70001: 'MANUAL_CONTROL_NOT_ON（底盘尚未进入手动控制）',
    70002: 'START_MANUAL_CONTROL_IN_EMERGENCY（急停未解除）',
    70003: 'START_MANUAL_CONTROL_IN_BRAKE_SW（抱闸开关未释放）',
    70004: 'MANUAL_CONTROL_MOVEMENT_RUNNING（移动任务执行中）',
    70005: 'MANUAL_CONTROL_MISSION_RUNNING（mission 执行中）',
  }

  _service_group = MutuallyExclusiveCallbackGroup()
  _topic_group = MutuallyExclusiveCallbackGroup()

  _state_checker: RemoteControlStateChecker

  _remote_control_enabled: bool = False

  def __init__(self, node: Node, srp_client: SrpClient, guarded: bool = False):
    self._node = node
    self._srp_client = srp_client
    self._state_checker = RemoteControlStateChecker(srp_client)
    self._guarded = guarded
    self._transition_lock = threading.RLock()
    self._speed_lock = threading.Lock()
    self._remote_control_enabled = False
    self._guard_zero_seen = False
    self._guard_sequence = 0
    self._guard_writer = None
    self._guard_session_start_ns = 0
    self._guard_last_stamp_ns = 0
    self._guard_pending_stamp_ns = 0
    self._guard_system_state = (0.0, None)
    if guarded:
      srp_client.add_system_state_callback(self._on_guard_system_state)

    self._button_topic = node.declare_parameter(
      'button_topic', '/rc_ctrl/button'
    ).value
    self._joy_deadzone = float(node.declare_parameter('joy_deadzone', 0.2).value)
    self._max_linear_speed = float(
      node.declare_parameter('joy_max_linear_speed', 0.5).value
    )
    self._max_angular_speed = float(
      node.declare_parameter('joy_max_angular_speed', 0.8).value
    )
    self._estop_button = int(node.declare_parameter('estop_button', 0).value)
    self._estop_release_button = int(
      node.declare_parameter('estop_release_button', 1).value
    )

    self._estop_button_prev = False
    self._estop_release_button_prev = False
    self._last_disabled_cmd_vel_warning_time = 0.0
    self._cmd_vel_timeout = float(
      node.declare_parameter('cmd_vel_timeout', 0.4).value
    )
    # Keep the field-approved OBA state unless the operator explicitly opts in.
    self._disable_oba_on_enable = bool(
      node.declare_parameter('remote_control_disable_oba_on_enable', False).value
    )
    self._last_cmd_vel_time = 0.0
    self._cmd_vel_timeout_logged = False
    # The task core is the single command writer in the terminal task.  Keep
    # the legacy direct-Joy path available for standalone debugging, but let
    # the core disable it explicitly while it owns the base.
    self._joy_cmd_enabled = bool(
      node.declare_parameter('joy_cmd_enabled', True).value
    ) and not guarded
    self._pending_speed = None
    self._last_sent_speed = None
    self._call_count = 0
    self._call_sum_ms = 0.0
    self._call_max_ms = 0.0

    self._remote_control_enabled_srv = node.create_service(
      SetBool,
      'remote_control_enabled',
      self._handle_remote_control_enabled,
      callback_group=self._service_group,
    )

    self._remote_control_oba_enabled_srv = node.create_service(
      SetBool,
      'remote_control_oba_enabled',
      self._handle_remote_control_oba_enabled,
      callback_group=self._service_group,
    )

    self._joy_cmd_enabled_srv = node.create_service(
      SetBool,
      'remote_control_joy_cmd_enabled',
      self._handle_joy_cmd_enabled,
      callback_group=self._service_group,
    )

    if guarded:
      self._cmd_vel_subscriber = node.create_subscription(
        TwistStamped,
        'leju_mvp_cmd_vel',
        self._handle_guard_cmd_vel,
        1,
        callback_group=self._topic_group,
      )
      self._guard_pub = node.create_publisher(String, 'leju_mvp_guard_status', 1)
      self._guard_timer = node.create_timer(0.1, self._publish_guard_status)
    else:
      self._cmd_vel_subscriber = node.create_subscription(
        Twist,
        'remote_control_cmd_vel',
        self._handle_cmd_vel,
        1,
        callback_group=self._topic_group,
      )
      self._button_subscriber = node.create_subscription(
        Joy,
        self._button_topic,
        self._handle_button,
        10,
        callback_group=self._topic_group,
      )
    # If the task core dies or the operator releases a deadman without sending
    # a final zero, the last speed must not persist indefinitely.
    self._cmd_vel_watchdog_timer = node.create_timer(
      0.1, self._cmd_vel_watchdog
    )
    # The vendor command times out without a 10 Hz keep-alive. The timer
    # checks the command age again before repeating a speed.
    self._send_timer = node.create_timer(0.1, self._apply_pending)

  def _publish_guard_status(self):
    with self._speed_lock:
      self._guard_sequence += 1
      payload = {
        'enabled': self._guarded,
        'sequence': self._guard_sequence,
        'capture_unix_ns': time.time_ns(),
        'remote_enabled': self._remote_control_enabled,
        'command_primed': self._guard_zero_seen and self._guard_motion_state_live(),
      }
    message = String()
    message.data = json.dumps(payload, separators=(',', ':'))
    self._guard_pub.publish(message)

  def _on_guard_system_state(self, state):
    # Vendor callbacks run on the SDK loop. They must not take the speed lock
    # while a synchronous speed request is waiting for that same loop.
    self._guard_system_state = (time.monotonic(), state if state.HasField('mc_state') else None)

  def _guard_motion_state_live(self):
    received, state = self._guard_system_state
    return bool(
      state is not None and time.monotonic() - received <= GUARD_STATE_MAX_AGE_S
      and state.operation_state == SystemState.OperationState.OPERATION_MANUAL
      and state.manual_control_oba_state
      and state.emergency_state == SystemState.EmergencyState.STATE_EMERGENCY_NONE
    )

  def _close_speed_gate_locked(self):
    self._remote_control_enabled = False
    self._guard_zero_seen = False
    self._guard_writer = None
    self._guard_session_start_ns = 0
    self._guard_last_stamp_ns = 0
    self._guard_pending_stamp_ns = 0
    self._pending_speed = None
    self._last_sent_speed = None
    self._last_cmd_vel_time = 0.0
    self._cmd_vel_timeout_logged = False

  def _joy_to_twist(self, msg: Joy) -> Twist:
    twist = Twist()
    if len(msg.axes) < 6:
      return twist

    left_js_x = float(msg.axes[4])
    left_js_y = float(msg.axes[5])
    dominant = max(abs(left_js_x), abs(left_js_y))
    if dominant <= self._joy_deadzone:
      return twist

    span = max(1e-6, 1.0 - self._joy_deadzone)
    scale = min(1.0, max(0.0, (dominant - self._joy_deadzone) / span))

    if abs(left_js_y) >= abs(left_js_x):
      twist.linear.x = scale * self._max_linear_speed * (
        1.0 if left_js_y >= 0.0 else -1.0
      )
    else:
      twist.angular.z = scale * self._max_angular_speed * (
        -1.0 if left_js_x >= 0.0 else 1.0
      )

    return twist

  def _button_pressed(self, msg: Joy, index: int) -> bool:
    return index < len(msg.buttons) and bool(msg.buttons[index])

  def _handle_estop_buttons(self, msg: Joy):
    estop_pressed = self._button_pressed(msg, self._estop_button)
    release_pressed = self._button_pressed(msg, self._estop_release_button)

    if estop_pressed and not self._estop_button_prev:
      self._trigger_emergency_stop()
    if release_pressed and not self._estop_release_button_prev:
      self._release_emergency_stop_and_enable()

    self._estop_button_prev = estop_pressed
    self._estop_release_button_prev = release_pressed

  def _trigger_emergency_stop(self):
    with self._transition_lock:
      with self._speed_lock:
        self._close_speed_gate_locked()
      # Leave vendor manual mode before issuing this legacy button stop.
      try:
        self._srp_client.set_remote_control(False)
      except RequestFailedError as e:
        self._node.get_logger().warning(
          f'Exit remote control before emergency stop failed, error_code: {e.result_code}'
        )
      try:
        self._srp_client.emergency_stop()
        self._node.get_logger().info('Emergency stop triggered by button')
      except RequestFailedError as e:
        self._node.get_logger().error(
          f'Emergency stop failed, error_code: {e.result_code}'
        )

  def _release_emergency_stop_and_enable(self):
    estop_active = self._is_emergency_stopped()

    if estop_active is None:
      # 状态尚未同步时无法判断是否处于急停。此时不要调用 cancelEmergencyState
      # （无急停时会返回 30001），直接请求手动控制；若急停确实存在，底盘会以
      # 70002 拒绝，不会产生运动。
      self._node.get_logger().warning(
        'AMR emergency state not received yet; requesting remote control directly'
      )
    elif estop_active:
      try:
        self._srp_client.release_emergency_stop()
      except RequestFailedError as e:
        # 30001 (CANCEL_EMERGENCY_CAN_NOT_RECOVER) 也可能表示急停状态已经被
        # 清除。只有确认急停仍然存在时才中止，否则继续开启手动控制。
        if self._is_emergency_stopped() is not False:
          self._node.get_logger().error(
            'Release emergency stop failed, error_code: '
            f'{self._describe_result_code(e.result_code)}; '
            'check the physical E-stop, safety laser and brake switch'
          )
          return
        self._node.get_logger().warning(
          'Release emergency stop returned '
          f'{self._describe_result_code(e.result_code)}, '
          'but the emergency state is already clear'
        )
      if not self._wait_until_emergency_released():
        return
    else:
      # 正常上电时底盘并不处于急停状态，此时 cancelEmergencyState 会返回
      # 30001。旧逻辑把它当作失败并直接 return，导致 Y 键永远打不开手动
      # 控制、底盘不动，因此这里直接开启手动控制。
      self._node.get_logger().info(
        'AMR is not in emergency stop; enabling remote control directly'
      )

    self._set_remote_control(True)

  def _describe_result_code(self, code: int) -> str:
    hint = self._RESULT_CODE_HINTS.get(code)
    return f'{code}' if hint is None else f'{code} {hint}'

  def _describe_srp_error(self, error: Exception) -> str:
    if isinstance(error, RequestFailedError):
      return self._describe_result_code(error.result_code)
    return type(error).__name__

  def shutdown(self):
    """Release manual control so the chassis does not stay in MANUAL after exit."""
    with self._transition_lock:
      with self._speed_lock:
        should_stop = self._remote_control_enabled or (
          self._guarded and self._state_checker.get_remote_control_status() is True
        )
        if not should_stop:
          return
        self._close_speed_gate_locked()
        self._send_speed_locked(ZERO_SPEED)
      try:
        self._srp_client.set_remote_control(False)
        self._node.get_logger().info('AMR remote control disabled on shutdown.')
      except SRP_ERRORS as e:
        self._node.get_logger().warning(
          'Failed to disable AMR remote control on shutdown, error_code: '
          f'{self._describe_srp_error(e)}'
        )

  def _is_emergency_stopped(self):
    state = self._srp_client.get_current_system_state()
    if state is None:
      return None
    es_state = state.emergency_state
    State = SystemState.EmergencyState
    return (
      es_state != State.STATE_EMERGENCY_NA
      and es_state != State.STATE_EMERGENCY_NONE
    )

  def _wait_until_emergency_released(self, timeout: float = 5.0) -> bool:
    # RECOVERABLE(3) 表示急停触源已释放、可恢复，但 cancel_emergency 之后从
    # RECOVERABLE 清到 NONE(1) 需要电机/安全系统重新初始化，耗时可能超过 2 秒，
    # 因此这里放宽到 5 秒（与 _TIMEOUT_SEC 一致），避免误判为解除失败。
    start_time = time.monotonic()
    last_emergency_state = None
    while time.monotonic() - start_time < timeout:
      state = self._srp_client.get_current_system_state()
      if state is not None:
        last_emergency_state = state.emergency_state
      if self._is_emergency_stopped() is False:
        return True
      time.sleep(0.1)
    self._node.get_logger().error(
      'Timeout waiting for emergency stop to clear, '
      f'emergency_state stayed at {last_emergency_state}'
    )
    return False

  def _handle_button(self, msg: Joy):
    if self._guarded:
      return
    self._handle_estop_buttons(msg)
    self._accept_cmd_vel(self._joy_to_twist(msg), from_joy=True)

  def _handle_joy_cmd_enabled(
    self, request: SetBool.Request, response: SetBool.Response
  ):
    if self._guarded:
      response.success = not request.data
      response.message = 'Direct Joy is disabled in guarded mode.'
      return response
    with self._speed_lock:
      self._joy_cmd_enabled = bool(request.data)
      if not self._joy_cmd_enabled and self._remote_control_enabled:
        self._accept_speed_locked(ZERO_SPEED)
    response.success = True
    response.message = (
      'direct Joy cmd_vel ' + ('enabled' if self._joy_cmd_enabled else 'disabled')
    )
    self._node.get_logger().info(
      'Remote control direct Joy path: '
      f'{"enabled" if self._joy_cmd_enabled else "disabled"}'
    )
    return response

  def _set_remote_control(self, target_enable: bool):
    with self._transition_lock:
      return self._transition_remote_control(target_enable)

  def _transition_remote_control(self, target_enable: bool):
    # Drop both the queued target and SDK send cache before opening a new
    # session. Serialize against the 10 Hz timer and callbacks at the SDK edge.
    with self._speed_lock:
      should_stop = self._remote_control_enabled and (
        self._guarded or self._pending_speed not in (None, ZERO_SPEED)
        or self._last_sent_speed not in (None, ZERO_SPEED)
      )
      self._close_speed_gate_locked()
      if should_stop:
        self._send_speed_locked(ZERO_SPEED)

    request_started = time.monotonic()
    try:
      self._srp_client.set_remote_control(target_enable)
      if target_enable and self._disable_oba_on_enable and not self._guarded:
        # Explicit opt-in only: the normal field configuration keeps OBA as
        # approved.  Never change it as a hidden side effect of enable.
        self._srp_client.set_remote_control_oba(False)
        self._node.get_logger().warning(
          'Remote control enabled with explicit OBA disable '
          '(remote_control_disable_oba_on_enable=true)'
        )
    except SRP_ERRORS as e:
      detail = self._describe_srp_error(e)
      self._node.get_logger().error(
        f'Remote control srv called failed: {detail}'
      )
      return False, detail

    start_time = time.monotonic()

    while time.monotonic() - start_time < self._TIMEOUT_SEC:
      time.sleep(0.1)
      received, sampled_state = self._guard_system_state
      guarded_update = (not self._guarded
                        or (sampled_state is not None and received >= request_started))
      if guarded_update and self._state_checker.check_remote_control_status(target_enable):
        with self._speed_lock:
          self._remote_control_enabled = target_enable
          self._last_sent_speed = None
          if target_enable:
            self._last_cmd_vel_time = time.monotonic()
            self._guard_session_start_ns = time.time_ns()
        self._node.get_logger().info(
          f'Remote control state transitioned to {target_enable} successfully.'
        )
        return True, f'Remote control successfully set to {target_enable}.'

    message = f'Timeout ({self._TIMEOUT_SEC}s) while waiting for remote control state to switch to {target_enable}'  # noqa: E501
    self._node.get_logger().error(f'Remote control command FAILED: {message}')

    return False, message

  def _handle_remote_control_enabled(
    self, request: SetBool.Request, response: SetBool.Response
  ):
    response.success, response.message = self._set_remote_control(request.data)
    return response

  def _handle_remote_control_oba_enabled(
    self, request: SetBool.Request, response: SetBool.Response
  ):
    target_enable = request.data
    if self._guarded and not target_enable:
      response.success = False
      response.message = 'OBA cannot be disabled in guarded mode.'
      return response

    with self._transition_lock:
      with self._speed_lock:
        try:
          self._srp_client.set_remote_control_oba(target_enable)
        except SRP_ERRORS as e:
          detail = self._describe_srp_error(e)
          self._node.get_logger().error(
            f'Remote control oba srv called failed: {detail}'
          )
          response.success = False
          response.message = detail
          return response

    start_time = time.monotonic()

    while time.monotonic() - start_time < self._TIMEOUT_SEC:
      time.sleep(0.1)
      if self._state_checker.check_remote_control_oba_status(target_enable):
        response.success = True
        response.message = f'Remote control oba successfully set to {target_enable}.'
        self._node.get_logger().info(
          f'Remote control oba state transitioned to {target_enable} successfully.'
        )
        return response

    response.success = False
    response.message = f'Timeout ({self._TIMEOUT_SEC}s) while waiting for remote control oba state to switch to {target_enable}'  # noqa: E501
    self._node.get_logger().error(
      f'Remote control oba command FAILED: {response.message}'
    )

    return response

  def _cmd_vel_watchdog(self):
    with self._speed_lock:
      if self._expire_speed_locked(time.monotonic()):
        self._apply_pending_locked()

  def _expire_speed_locked(self, now):
    if (not self._remote_control_enabled or self._last_cmd_vel_time <= 0.0
        or now - self._last_cmd_vel_time <= self._cmd_vel_timeout):
      return False
    self._pending_speed = ZERO_SPEED
    self._guard_zero_seen = False
    if not self._cmd_vel_timeout_logged:
      self._cmd_vel_timeout_logged = True
      self._node.get_logger().warning(
        'No remote_control_cmd_vel for '
        f'{now - self._last_cmd_vel_time:.2f}s; sending zero speed'
      )
    return True

  def _apply_pending(self):
    with self._speed_lock:
      self._expire_speed_locked(time.monotonic())
      self._apply_pending_locked()

  def _apply_pending_locked(self):
    if not self._remote_control_enabled:
      return False
    pending = self._pending_speed
    if pending is None:
      return False
    if self._guarded and pending != ZERO_SPEED:
      if (not self._guard_writer_present_locked() or not self._guard_zero_seen
          or not self._guard_stamp_fresh(self._guard_pending_stamp_ns)
          or not self._guard_motion_state_live()):
        self._guard_zero_seen = False
        self._pending_speed = pending = ZERO_SPEED
    if pending == ZERO_SPEED and pending == self._last_sent_speed:
      return True
    return self._send_speed_locked(pending)

  def _send_speed_locked(self, pending):
    t0 = time.monotonic()
    try:
      self._srp_client.set_remote_control_speed(*pending)
      self._last_sent_speed = pending
      dt_ms = (time.monotonic() - t0) * 1000.0
      self._call_count += 1
      self._call_sum_ms += dt_ms
      self._call_max_ms = max(self._call_max_ms, dt_ms)
      if dt_ms > 50.0:
        self._node.get_logger().warning(
          f'SRP set speed took {dt_ms:.0f} ms')
      if self._call_count % 20 == 0:
        self._node.get_logger().info(
          'SRP set speed: n=%d mean=%.0f ms max=%.0f ms'
          % (self._call_count, self._call_sum_ms / self._call_count,
             self._call_max_ms))
      return True
    except SRP_ERRORS as error:
      detail = self._describe_srp_error(error)
      self._node.get_logger().error(
        f'Set remote control speed failed: {detail}'
      )
      if self._guarded:
        # A failed request is ambiguous. Retry a stop, never that motion.
        self._last_sent_speed = None
        self._pending_speed = ZERO_SPEED
        self._guard_zero_seen = False
      return False

  def _handle_cmd_vel(self, msg: Twist):
    self._accept_cmd_vel(msg, from_joy=False)

  def _guard_stamp_fresh(self, stamp_ns):
    age_ns = time.time_ns() - stamp_ns
    return (stamp_ns > self._guard_session_start_ns
            and -GUARD_FUTURE_NS <= age_ns <= GUARD_MAX_AGE_NS)

  def _guard_writer_present_locked(self):
    try:
      endpoints = self._node.get_publishers_info_by_topic(
        self._cmd_vel_subscriber.topic_name
      )
      endpoint = endpoints[0] if len(endpoints) == 1 else None
      writer = (tuple(endpoint.endpoint_gid) if endpoint is not None
                and (endpoint.node_namespace, endpoint.node_name) == GUARD_OWNER
                else None)
    except (RuntimeError, AttributeError, ValueError):
      writer = None
    if self._guard_writer is not None and self._guard_writer != writer:
      self._guard_zero_seen = False
      self._pending_speed = ZERO_SPEED
    self._guard_writer = writer
    return bool(writer and any(writer))

  def _handle_guard_cmd_vel(self, msg: TwistStamped):
    stamp = msg.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    velocity = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
    with self._speed_lock:
      if not self._remote_control_enabled:
        return
      if (not self._guard_writer_present_locked() or msg.header.frame_id != 'base_link'
          or not 0 <= stamp.nanosec < 1_000_000_000
          or not self._guard_stamp_fresh(stamp_ns)
          or stamp_ns <= self._guard_last_stamp_ns):
        self._guard_zero_seen = False
        self._accept_speed_locked(ZERO_SPEED, explicit=False)
        return
      self._guard_last_stamp_ns = stamp_ns
      self._guard_pending_stamp_ns = stamp_ns
      self._accept_twist_locked(velocity)

  def _accept_cmd_vel(self, msg: Twist, from_joy: bool):
    velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
    with self._speed_lock:
      if self._guarded or (from_joy and not self._joy_cmd_enabled):
        return
      if not self._remote_control_enabled:
        now = time.monotonic()
        if any(velocity) and now - self._last_disabled_cmd_vel_warning_time > 5.0:
          self._last_disabled_cmd_vel_warning_time = now
          self._node.get_logger().warning(
            'Ignoring joystick speed: AMR remote control is not enabled. '
            'Press the left Y button once to enable it.'
          )
        return
      self._accept_twist_locked(velocity)

  def _accept_twist_locked(self, velocity):
    vx, vy, wz = velocity
    if (not all(math.isfinite(component) for component in velocity)
        or (self._guarded and (abs(vx) > 0.10 or vy != 0.0 or abs(wz) > 0.30))):
      self._guard_zero_seen = False
      self._accept_speed_locked(ZERO_SPEED, explicit=False)
      return
    speed = tuple(int(round(ros_to_srp_unit(component))) for component in velocity)
    # An approximately zero command may quantize to zero; only an explicit
    # zero can start a new guarded session.
    self._accept_speed_locked(speed, explicit=velocity == (0.0, 0.0, 0.0))

  def _accept_speed_locked(self, speed, explicit=True):
    if self._guarded and speed != ZERO_SPEED and not self._guard_zero_seen:
      return
    self._last_cmd_vel_time = time.monotonic()
    self._cmd_vel_timeout_logged = False
    self._pending_speed = speed
    sent = self._apply_pending_locked()
    if self._guarded and explicit and speed == ZERO_SPEED and sent:
      self._guard_zero_seen = self._guard_motion_state_live()
