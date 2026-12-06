import json
import math
from collections import deque
from types import SimpleNamespace

import pytest

from leju_pause_mvp import ros_io
from leju_pause_mvp.core import Output


def packet(**fields):
    return SimpleNamespace(data=json.dumps(fields))


def test_capture_is_neither_receipt_time_nor_future_stamp():
    wall = 1_800_000_000_000_000_000
    assert ros_io._local_capture(wall - 30_000_000, wall, 42.0) == pytest.approx(41.97)
    assert ros_io._local_capture(wall + 51_000_000, wall, 42.0) is None
    assert ros_io._local_capture(0, wall, 42.0) is None
    assert ros_io._local_capture(wall - 6_000_000_000, wall, 42.0) is None


def test_tcp_speed_handles_wrap_and_rejects_oversized_sample_gap():
    orig = (0.0, 0.0, 0.0)
    linear, angular = ros_io._tcp_speeds(
        orig, (0.0, 0.0, math.pi - 0.001),
        (0.1, 0.0, 0.0), (0.0, 0.0, -math.pi + 0.001), 0.05,
    )
    assert linear == pytest.approx(2.0)
    assert angular == pytest.approx(0.04)
    assert ros_io._tcp_speeds(orig, orig, orig, orig, 0.45) == (math.inf, math.inf)


def test_arm_that_requires_a_new_driver_session_is_reported_unhealthy():
    common = dict(arm="left", logged_in=True, powered_on=1, enabled=1,
                  status_ret=0, servo=True, estop=False, errcode=0,
                  mode="ENABLED", tcp_valid=True, mode_fault=False,
                  force_trip=False, velocity_fault_latched=False,
                  velocity_dry_run=False)
    assert ros_io._ok_status(dict(common, mvp_rearm_required=False), "left")
    assert not ros_io._ok_status(dict(common, mvp_rearm_required=True), "left")
    assert not ros_io._ok_status(common, "left")

def test_replayed_clear_cannot_replace_unknown_with_same_camera_frame():
    io = ros_io.RosIO.__new__(ros_io.RosIO)
    io._capture = lambda ns: ns / 100 if ns else None
    io._signal = {"vision": None}
    io._signal_key = {}
    io._retired_epochs = {"vision": set()}
    original = dict(epoch="e1", seq=1, capture_unix_ns=100)
    io._on_signal("vision", packet(**original, state="CLEAR"))
    assert io._signal["vision"].state == "CLEAR"
    io._on_signal("vision", packet(**original, state="UNKNOWN", reason="frozen"))
    io._on_signal("vision", packet(**original, state="CLEAR"))
    io._on_signal("vision", packet(epoch="e1", seq=2, capture_unix_ns=100, state="CLEAR"))
    assert io._signal["vision"].state == "UNKNOWN"
    io._on_signal("vision", packet(epoch="e1", seq=3, capture_unix_ns=101, state="CLEAR"))
    assert io._signal["vision"].seq == 3


def test_quest_cached_source_health_does_not_refresh_input(monkeypatch):
    io = ros_io.RosIO.__new__(ros_io.RosIO)
    io._source, io._source_stamp = None, 0
    io._capture = lambda ns: ns / 100 if ns else None
    fields = dict(source_stamp_ns=100, capture_unix_ns=500, source_age_ms=0.0, guarded_joy_stream=True,
                  source_fresh=True, connection_active=True, tracking_lost=False,
                  pose_valid_left=True, pose_valid_right=True)
    monkeypatch.setattr(ros_io.time, "monotonic", lambda: 5.0)
    io._on_quest_source(packet(**fields))
    assert io._source == 5.0
    monkeypatch.setattr(ros_io.time, "monotonic", lambda: 5.2)
    io._on_quest_source(packet(**fields))
    assert io._source == 5.0
    fields["guarded_joy_stream"] = False
    io._on_quest_source(packet(**fields))
    assert io._source is None


def test_pause_wins_and_discards_queued_release_or_reset(monkeypatch):
    io = ros_io.RosIO.__new__(ros_io.RosIO)
    io._pause_action = False
    io._actions = deque(maxlen=16)
    io._action_key = None
    io._signal = {"view": ros_io.View("viewer", 10, 9.95)}
    io._capture = lambda ns, _now: ns / 100
    monkeypatch.setattr(ros_io.time, "monotonic", lambda: 10.0)
    io._on_action(packet(action="release", epoch="viewer", seq=1, issued_unix_ns=995))
    assert io._actions
    io._on_action(SimpleNamespace(data="pause"))
    io._on_action(packet(action="reset", epoch="viewer", seq=2, issued_unix_ns=995))
    assert io.take_actions() == ["pause"]
    assert io.take_actions() == []
    io._on_action(packet(action="reset", epoch="viewer", seq=2, issued_unix_ns=995))
    io._on_action(packet(action="reset", epoch="viewer", seq=3, issued_unix_ns=970))
    io._on_action(packet(action="reset", epoch="old-viewer", seq=4, issued_unix_ns=995))
    assert io.take_actions() == []
    io._on_action(packet(action="reset", epoch="viewer", seq=4, issued_unix_ns=995))
    assert io.take_actions() == ["reset"]


def test_new_motion_session_is_zero_primed_and_graph_fault_zeroes_both(monkeypatch):
    io = ros_io.RosIO.__new__(ros_io.RosIO)
    io.observe = False
    io._arm_limit, io._base_limit, io._yaw_limit = (5, 0.1, 0.25)
    io._core_session = io._base_session = io._arm_token = None
    io._arm_rearm, io._arm_rearm_handled = {}, {}
    io._output_inhibit = io._command_fault = ""
    io._arm_last_active = io._base_prime_until = -math.inf
    clock = [6.0]
    monkeypatch.setattr(ros_io.time, "monotonic", lambda: clock[0])
    base, arms = [], []
    io._send_base = lambda *args: base.append(args)
    io._send_arms = lambda *args: arms.append(args)
    drive = Output(ros_io.ZERO, ros_io.ZERO, 0.04, 0, 1, True)
    align = Output((1, 0, 0), (1, 0, 0), 0, 0, 2, True)

    def send(cmd):
        io._last_feedback_at = clock[0]
        io.send(cmd)

    send(drive)
    assert base[-1] == (0, 0)
    assert arms[-1] == (ros_io.ZERO, ros_io.ZERO)
    clock[0] += 0.14
    send(drive)
    assert base[-1] == (0.04, 0)
    assert arms[-1] == (ros_io.ZERO, ros_io.ZERO)
    send(align)
    assert base[-1] == (0, 0)
    assert arms[-1] == (ros_io.ZERO, ros_io.ZERO)
    clock[0] += 0.14
    send(align)
    assert arms[-1] == ((1, 0, 0), (1, 0, 0))
    io._output_inhibit = "foreign writer"
    send(align)
    assert base[-1] == (0, 0)
    assert arms[-1] == (ros_io.ZERO, ros_io.ZERO)
    io._output_inhibit = ""
    send(Output(align.left, align.right, drive.base_vx, drive.base_wz, 3, True))
    assert io._command_fault
    assert base[-1] == (0, 0)
    assert arms[-1] == (ros_io.ZERO, ros_io.ZERO)


def test_driver_watchdog_rearms_with_zero_once_per_event_in_same_core_session(monkeypatch):
    io = ros_io.RosIO.__new__(ros_io.RosIO)
    io.observe = False
    io._arm_limit, io._base_limit, io._yaw_limit = (5, 0.1, 0.25)
    io._core_session = io._base_session = 1
    io._arm_token = 100
    io._status, io._stamps, io._arm_rearm, io._arm_rearm_handled = {}, {}, {}, {}
    io._output_inhibit = io._command_fault = ""
    io._arm_last_active = io._base_prime_until = io._prime_until = 0.0
    clock = [6.0]
    monkeypatch.setattr(ros_io.time, "monotonic", lambda: clock[0])
    io._capture = lambda _stamp: clock[0]
    base, arms = [], []
    io._send_base = lambda *args: base.append(args)
    io._send_arms = lambda *args: arms.append((io._arm_token, args))
    drive = Output(ros_io.ZERO, ros_io.ZERO, 0.04, 0, 1, True)
    align = Output((1, 0, 0), (1, 0, 0), 0, 0, 1, True)

    def arm_status(session, rearm):
        io._on_arm_status("left", packet(ts=clock[0], velocity_session=session,
                                        mvp_guarded=True, mvp_rearm_required=rearm))

    def send(output):
        io._last_feedback_at = clock[0]
        io.send(output)

    arm_status(100, True)
    send(drive)
    first = io._arm_token
    assert first > 100 and base[-1] == (0, 0)
    assert arms[-1] == (first, (ros_io.ZERO, ros_io.ZERO))
    clock[0] += 0.2
    arm_status(100, True)
    send(align)
    assert arms[-1] == (first, (ros_io.ZERO, ros_io.ZERO))
    clock[0] += 0.2
    arm_status(first, True)
    send(align)
    second = io._arm_token
    assert second > first
    assert arms[-1] == (second, (ros_io.ZERO, ros_io.ZERO))
    clock[0] += 0.2
    arm_status(second, False)
    send(Output(ros_io.ZERO, ros_io.ZERO, 0, 0, 1, True))
    assert arms[-1] == (second, (ros_io.ZERO, ros_io.ZERO))

