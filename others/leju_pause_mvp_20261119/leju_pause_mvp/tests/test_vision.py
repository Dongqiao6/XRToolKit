from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from leju_pause_mvp.vision import CameraBinding, Monitor, Settings, STREAMS, judge


BASE = 1_700_000_000_000_000_000


def settings(**overrides):
    config = {
        "commissioned": True,
        "serial": "123456",
        "depth_scale_m": 0.001,
        "image_size": [8, 8],
        "model_path": "person.tflite",
        "rois": [{"name": "front", "xyxy": [0, 0, 8, 8], "min_depth_m": 0.12,
                  "max_depth_m": 0.6, "valid_max_depth_m": 2.0,
                  "min_valid_fraction": 0.8, "min_obstacle_pixels": 3}],
    }
    return Settings.from_dict({**config, **overrides}, Path("."))


def header(stamp, frame_id):
    sec, nanosec = divmod(stamp, 1_000_000_000)
    return SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec), frame_id=frame_id)


class Detector:
    candidates = ()
    error = False

    def boxes(self, bgr):
        assert bgr.shape == (8, 8, 3)
        if self.error:
            raise RuntimeError("test inference failure")
        return self.candidates


def frames(stamp, frame_number, *, color_value=1, depth_value=800, serial="123456"):
    color_frame = "d405_color_optical_frame"
    color = SimpleNamespace(header=header(stamp, color_frame), encoding="bgr8", width=8,
                            height=8, step=24, data=bytes([color_value]) * 192)
    depth = SimpleNamespace(header=header(stamp, "d405_aligned_depth_optical_frame"),
                            encoding="16UC1", width=8, height=8, step=16, is_bigendian=False,
                            data=np.full((8, 8), depth_value, dtype="<u2").tobytes())
    meta = SimpleNamespace(header=header(stamp, color_frame), serial=serial,
                           product="Intel RealSense", frame_number=frame_number,
                           hardware_timestamp_ms=frame_number * 33,
                           timestamp_domain="hardware_clock", depth_scale=0.001,
                           width=8, height=8)
    return color, depth, meta


def add_frame(monitor, triple):
    for stream, message in zip(STREAMS, triple):
        monitor.frames.add(stream, message)


def test_uncommissioned_and_synthetic_serial_rejected():
    with pytest.raises(ValueError, match="uncommissioned"):
        settings(commissioned=False)
    with pytest.raises(ValueError, match="physical camera serial"):
        settings(serial="TEST-0001")


def test_person_and_near_depth_can_each_occupy_the_zone():
    depth = np.full((8, 8), 0.8, dtype=float)
    rois = settings().rois
    assert judge(rois, (), depth)[0] == "CLEAR"
    assert judge(rois, [(7, 7, 10, 10)], depth) == ("OCCUPIED", "person:front")
    assert judge(rois, [(8, 8, 10, 10)], depth)[0] == "CLEAR"
    depth[3, 1:4] = 0.5
    assert judge(rois, (), depth) == ("OCCUPIED", "depth_occupied:front")


def test_local_occlusion_is_unknown_even_if_roi_average_is_healthy():
    depth = np.full((8, 8), 0.8, dtype=float)
    depth[0:2, 0:3] = 0
    assert float((depth > 0).mean()) > 0.8
    assert judge(settings().rois, (), depth) == ("UNKNOWN", "depth_coverage:front")


def test_close_returns_below_reliable_depth_do_not_count_as_clear():
    depth = np.full((8, 8), 0.8, dtype=float)
    depth[0, 0:3] = 0.08
    assert judge(settings().rois, (), depth) == ("UNKNOWN", "depth_too_close:front")


def test_capture_requires_matching_rgb_depth_and_meta_then_expires():
    now = [BASE]
    monitor = Monitor(settings(), Detector(), lambda: now[0])
    color, depth, meta = frames(BASE, 1)
    monitor.frames.add("color", color)
    monitor.frames.add("depth", frames(BASE - 1, 1)[1])
    monitor.frames.add("meta", meta)
    initial = monitor.tick()
    assert (initial["state"], initial["seq"], initial["capture_unix_ns"]) == ("UNKNOWN", 0, 0)
    monitor.frames.add("depth", depth)
    decision = monitor.tick()
    assert (decision["state"], decision["seq"], decision["capture_unix_ns"]) == ("CLEAR", 1, BASE)
    assert monitor.tick() == decision
    add_frame(monitor, frames(BASE, 1))
    now[0] += monitor.settings.max_age_ns + 1
    expired = monitor.tick()
    assert (expired["state"], expired["seq"], expired["capture_unix_ns"]) == ("UNKNOWN", 1, BASE)


def test_hardware_counter_rollback_and_wrong_serial_are_unknown():
    now = [BASE]
    monitor = Monitor(settings(), Detector(), lambda: now[0])
    add_frame(monitor, frames(BASE, 2))
    assert monitor.tick()["state"] == "CLEAR"
    now[0] += 50_000_000
    add_frame(monitor, frames(now[0], 3, serial="other"))
    assert monitor.tick()["reason"] == "camera_identity_or_timestamp_domain"
    now[0] += 50_000_000
    add_frame(monitor, frames(now[0], 1))
    assert monitor.tick()["reason"] == "camera_sequence_or_clock_rollback"


def test_independently_frozen_color_is_unknown_with_advancing_metadata():
    now = [BASE]
    monitor = Monitor(settings(freeze_s=0.1), Detector(), lambda: now[0])
    add_frame(monitor, frames(BASE, 1))
    assert monitor.tick()["state"] == "CLEAR"
    now[0] += 150_000_000
    add_frame(monitor, frames(now[0], 2, depth_value=801))
    assert monitor.tick()["reason"] == "identical_camera_frames"


def test_detector_exception_and_slow_inference_never_produce_clear():
    now = [BASE]
    detector = Detector()
    detector.error = True
    monitor = Monitor(settings(), detector, lambda: now[0])
    add_frame(monitor, frames(BASE, 1))
    assert monitor.tick()["reason"] == "vision_evaluation_error:RuntimeError"

    def slow_detector(bgr):
        now[0] += monitor.settings.max_age_ns + 1
        return []

    detector.boxes = slow_detector
    now[0] = BASE + 30_000_000
    add_frame(monitor, frames(now[0], 2, color_value=2))
    decision = monitor.tick()
    assert (decision["state"], decision["reason"]) == ("UNKNOWN", "capture_stale_after_inference")


def test_changed_depth_scale_is_unknown_even_with_clear_rgb():
    monitor = Monitor(settings(), Detector(), lambda: BASE)
    triple = frames(BASE, 1)
    triple[2].depth_scale = 0.0001
    add_frame(monitor, triple)
    assert monitor.tick()["reason"] == "camera_depth_scale_changed"


def test_extra_unexpected_or_restarted_camera_publisher_disallows_clear():
    config = settings()
    binding = CameraBinding()
    color = config.topics[0]
    publishers = {topic: [SimpleNamespace(node_name="leju_vision", node_namespace="/",
                                         endpoint_gid=bytes([index]))]
                  for index, topic in enumerate(config.topics)}
    assert binding.error(config, publishers.get) is None
    publishers[color].append(publishers[color][0])
    assert binding.error(config, publishers.get) == "camera_color_publisher_count"
    publishers[color].pop()
    publishers[color][0].node_name = "replay"
    assert binding.error(config, publishers.get) == "camera_color_publisher_identity"
    publishers[color][0].node_name = "leju_vision"
    publishers[color][0].endpoint_gid = b"new"
    error = binding.error(config, publishers.get)
    assert error == "camera_publisher_replaced_restart_monitor"
    monitor = Monitor(config, Detector(), lambda: BASE)
    add_frame(monitor, frames(BASE, 1))
    decision = monitor.tick(error)
    assert (decision["state"], decision["seq"], decision["reason"]) == ("UNKNOWN", 0, error)
    assert monitor.tick()["state"] == "UNKNOWN"
