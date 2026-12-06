"""First-person RGB-D intrusion monitor. It grants no motion by itself."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import time
import uuid
import zipfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np


NS_PER_SECOND = 1_000_000_000
OUTPUT_TOPIC = "/leju_mvp/vision"
STREAMS = ("color", "depth", "meta")
DEFAULT_TOPICS = (
    "/leju/cameras/d405/color/image_raw",
    "/leju/cameras/d405/depth_aligned/image_raw",
    "/leju/cameras/d405/meta",
)


def _number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _integers(value, size, name):
    if not isinstance(value, list) or len(value) != size or any(type(v) is not int for v in value):
        raise ValueError(f"{name} must contain {size} integers")
    return tuple(value)


def _string(value, name):
    if not isinstance(value, str) or not value.strip() or value != value.strip():
        raise ValueError(f"{name} must be a nonempty string without surrounding whitespace")
    return value


@dataclass(frozen=True)
class Region:
    name: str
    xyxy: tuple[int, int, int, int]
    min_depth_m: float
    max_depth_m: float
    valid_max_depth_m: float
    min_valid_fraction: float
    min_obstacle_pixels: int

    @classmethod
    def from_dict(cls, row, width, height):
        x0, y0, x1, y1 = _integers(row["xyxy"], 4, "roi.xyxy")
        if not (0 <= x0 <= x1 - 4 < x1 <= width and 0 <= y0 <= y1 - 4 < y1 <= height):
            raise ValueError("ROI must lie within the calibrated image and span at least 4x4 pixels")
        near = _number(row["min_depth_m"], "roi.min_depth_m")
        far = _number(row["max_depth_m"], "roi.max_depth_m")
        valid_far = _number(row["valid_max_depth_m"], "roi.valid_max_depth_m")
        fraction = _number(row["min_valid_fraction"], "roi.min_valid_fraction")
        min_pixels = row["min_obstacle_pixels"]
        if not 0 < near < far < valid_far or not 0.5 <= fraction <= 1.0:
            raise ValueError("ROI depth limits or minimum valid depth fraction are invalid")
        if type(min_pixels) is not int or not 1 <= min_pixels <= (x1 - x0) * (y1 - y0):
            raise ValueError("ROI minimum obstacle pixels are invalid")
        return cls(_string(row["name"], "roi.name"), (x0, y0, x1, y1),
                   near, far, valid_far, fraction, min_pixels)


@dataclass(frozen=True)
class Settings:
    serial: str
    camera_node: str
    frame_id: str
    depth_frame_id: str
    depth_scale_m: float
    image_size: tuple[int, int]
    model_path: Path
    confidence: float
    max_age_ns: int
    freeze_ns: int
    rois: tuple[Region, ...]
    topics: tuple[str, str, str]

    @classmethod
    def from_dict(cls, vision, directory):
        if vision.get("commissioned") is not True:
            raise ValueError("vision_uncommissioned")
        width, height = _integers(vision["image_size"], 2, "image_size")
        if not (4 <= width <= 4096 and 4 <= height <= 4096):
            raise ValueError("invalid calibrated image_size")
        serial = _string(vision["serial"], "serial")
        if serial.upper().startswith(("TEST", "SIM", "MOCK")):
            raise ValueError("physical camera serial required")
        camera_node = _string(vision.get("camera_node", "/leju_vision"), "camera_node")
        if not camera_node.startswith("/"):
            raise ValueError("camera_node must be an absolute ROS node name")
        depth_scale = _number(vision["depth_scale_m"], "depth_scale_m")
        if not 0 < depth_scale <= 0.1:
            raise ValueError("a measured camera depth scale is required")
        model_path = directory / _string(vision["model_path"], "model_path")
        confidence = _number(vision.get("confidence", 0.5), "confidence")
        max_age = _number(vision.get("max_age_s", 0.35), "max_age_s")
        freeze = _number(vision.get("freeze_s", 0.35), "freeze_s")
        if not 0 < confidence < 1 or not 0.05 <= max_age <= 1.0 or not 0.05 <= freeze <= 1.0:
            raise ValueError("invalid detector confidence or freshness window")
        rois = tuple(Region.from_dict(row, width, height) for row in vision["rois"])
        if not rois or len({region.name for region in rois}) != len(rois):
            raise ValueError("unique commissioned ROIs are required")
        topics = tuple(_string(vision.get(f"{channel}_topic", default), f"{channel}_topic")
                       for channel, default in zip(STREAMS, DEFAULT_TOPICS))
        if len(set(topics)) != len(topics) or any(not topic.startswith("/") for topic in topics):
            raise ValueError("distinct absolute ROS topic names are required")
        return cls(serial, camera_node,
                   _string(vision.get("frame_id", "d405_color_optical_frame"), "frame_id"),
                   _string(vision.get("depth_frame_id", "d405_aligned_depth_optical_frame"),
                           "depth_frame_id"),
                   depth_scale, (width, height), model_path, confidence, int(max_age * NS_PER_SECOND),
                   int(freeze * NS_PER_SECOND), rois, topics)


def stamp_ns(message):
    stamp = message.header.stamp
    if stamp.sec <= 0 or not 0 <= stamp.nanosec < NS_PER_SECOND:
        return 0
    return stamp.sec * NS_PER_SECOND + stamp.nanosec


class CaptureBuffer:
    """Pair only captures with identical acquisition stamps from leju_vision."""

    def __init__(self):
        self.last_stamp = 0
        self.pending = {stream: {} for stream in STREAMS}

    def add(self, stream, message):
        stamp = stamp_ns(message)
        if stamp <= self.last_stamp:
            return
        frames = self.pending[stream]
        frames[stamp] = message
        if len(frames) > 6:
            del frames[min(frames)]

    def take(self):
        common = set.intersection(*(set(self.pending[stream]) for stream in STREAMS))
        if not common:
            return None
        self.last_stamp = max(common)
        result = tuple(self.pending[stream][self.last_stamp] for stream in STREAMS)
        for frames in self.pending.values():
            for stamp in tuple(frames):
                if stamp <= self.last_stamp:
                    del frames[stamp]
        return self.last_stamp, result

    def discard_pending(self):
        for frames in self.pending.values():
            frames.clear()


class CameraBinding:
    """Require the commissioned camera node to own every input stream."""

    def __init__(self):
        self._gids = None

    def error(self, settings, endpoints):
        signature = []
        for channel, topic in zip(STREAMS, settings.topics):
            publishers = endpoints(topic)
            if len(publishers) != 1:
                return f"camera_{channel}_publisher_count"
            publisher = publishers[0]
            node_name = f"{publisher.node_namespace.rstrip('/')}/{publisher.node_name}"
            if node_name != settings.camera_node:
                return f"camera_{channel}_publisher_identity"
            signature.append(tuple(publisher.endpoint_gid))
        gids = tuple(signature)
        if self._gids is not None and gids != self._gids:
            return "camera_publisher_replaced_restart_monitor"
        self._gids = gids
        return None


def _image_array(message, size, depth=False):
    width, height = size
    encoding = "16UC1" if depth else "bgr8"
    pixel_bytes = 2 if depth else 3
    if message.encoding != encoding or (message.width, message.height) != size:
        raise ValueError("image_encoding_or_size")
    if not width * pixel_bytes <= message.step <= width * pixel_bytes + 4096:
        raise ValueError("image_stride")
    if len(message.data) != message.step * height:
        raise ValueError("image_byte_count")
    if depth:
        dtype = ">u2" if message.is_bigendian else "<u2"
        return np.ndarray((height, width), dtype=dtype, buffer=message.data,
                          strides=(message.step, 2))
    return np.ndarray((height, width, 3), dtype=np.uint8, buffer=message.data,
                      strides=(message.step, 3, 1))


def _overlap(a, b):
    return max(a[0], b[0]) < min(a[2], b[2]) and max(a[1], b[1]) < min(a[3], b[3])


def judge(regions, people, depth_m):
    """Treat either person evidence or credible depth occupancy as intrusion."""
    poor_depth = None
    for region in regions:
        if any(_overlap(region.xyxy, person) for person in people):
            return "OCCUPIED", f"person:{region.name}"
        x0, y0, x1, y1 = region.xyxy
        depth = depth_m[y0:y1, x0:x1]
        valid = (depth >= region.min_depth_m) & (depth <= region.valid_max_depth_m)
        near = valid & (depth <= region.max_depth_m)
        if np.count_nonzero(near) >= region.min_obstacle_pixels:
            return "OCCUPIED", f"depth_occupied:{region.name}"
        too_near = (depth > 0) & (depth < region.min_depth_m)
        if np.count_nonzero(too_near) >= region.min_obstacle_pixels:
            poor_depth = poor_depth or f"depth_too_close:{region.name}"
        # Detect a blind subsection even when the ROI-wide average looks good.
        tile_rows = np.array_split(valid, 2)
        if any(float(tile.mean()) < region.min_valid_fraction
               for row in tile_rows for tile in np.array_split(row, 2, axis=1)):
            poor_depth = poor_depth or f"depth_coverage:{region.name}"
    if poor_depth:
        return "UNKNOWN", poor_depth
    return "CLEAR", "observed_regions_clear"


class PersonDetector:
    def __init__(self, path, confidence):
        import mediapipe as mp

        if not path.is_file():
            raise ValueError(f"person model file missing: {path}")
        # A valid generic model with the wrong label map otherwise silently
        # returns zero detections once the person allowlist is applied.
        with zipfile.ZipFile(path) as archive:
            label_files = [member for member in archive.infolist()
                           if member.filename.lower().endswith(".txt") and member.file_size <= 65536]
            has_person_label = any(b"person" in map(bytes.strip, archive.read(member).splitlines())
                                   for member in label_files)
        if not has_person_label:
            raise ValueError("TFLite person model must embed a text label map with a person label")
        self._mp = mp
        vision = mp.tasks.vision
        options = vision.ObjectDetectorOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=str(path)),
            category_allowlist=["person"], score_threshold=confidence,
        )
        self._model = vision.ObjectDetector.create_from_options(options)

    def boxes(self, bgr):
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        boxes = []
        for detection in self._model.detect(image).detections:
            if not any(category.category_name == "person" for category in detection.categories):
                raise ValueError("unexpected_detector_category")
            box = detection.bounding_box
            if box.width <= 0 or box.height <= 0:
                raise ValueError("invalid_person_box")
            boxes.append((box.origin_x, box.origin_y,
                          box.origin_x + box.width, box.origin_y + box.height))
        return boxes

    def close(self):
        self._model.close()


class Monitor:
    def __init__(self, settings, detector, unix_time=time.time_ns):
        self.settings = settings
        self.detector = detector
        self.unix_time = unix_time
        self.frames = CaptureBuffer()
        self.epoch = uuid.uuid4().hex
        self.seq = 0
        self.capture = 0
        self.state = "UNKNOWN"
        self.reason = "waiting_for_synchronized_capture"
        self._hardware_frame = None
        self._fingerprints = {}

    def _fresh(self):
        return 0 <= self.unix_time() - self.capture <= self.settings.max_age_ns

    def _frozen(self, stream, data):
        fingerprint = hashlib.blake2b(data, digest_size=16).digest()
        previous = self._fingerprints.get(stream)
        if previous is None or previous[0] != fingerprint:
            self._fingerprints[stream] = (fingerprint, self.capture)
            return False
        return self.capture - previous[1] >= self.settings.freeze_ns

    def _evaluate(self, color_message, depth_message, meta):
        settings = self.settings
        if not self._fresh():
            return "UNKNOWN", "capture_stale_or_future"
        if (meta.serial != settings.serial or not meta.product or
                meta.product.upper().startswith(("TEST", "SIM", "MOCK")) or
                meta.timestamp_domain not in ("hardware_clock", "system_time", "global_time")):
            return "UNKNOWN", "camera_identity_or_timestamp_domain"
        if (color_message.header.frame_id != settings.frame_id or
                meta.header.frame_id != settings.frame_id or
                depth_message.header.frame_id != settings.depth_frame_id or
                (meta.width, meta.height) != settings.image_size):
            return "UNKNOWN", "camera_frame_or_calibrated_size"
        if not math.isclose(meta.depth_scale, settings.depth_scale_m, rel_tol=1e-5):
            return "UNKNOWN", "camera_depth_scale_changed"
        hw = (meta.frame_number, meta.hardware_timestamp_ms, meta.timestamp_domain)
        previous = self._hardware_frame
        if (hw[0] <= 0 or hw[1] <= 0 or
                (previous is not None and
                 (hw[0] <= previous[0] or hw[1] <= previous[1] or hw[2] != previous[2]))):
            return "UNKNOWN", "camera_sequence_or_clock_rollback"
        self._hardware_frame = hw
        bgr = _image_array(color_message, settings.image_size)
        depth = _image_array(depth_message, settings.image_size, depth=True)
        color_frozen = self._frozen("color", bgr.tobytes())
        depth_frozen = self._frozen("depth", depth.tobytes())
        if color_frozen or depth_frozen:
            return "UNKNOWN", "identical_camera_frames"
        people = self.detector.boxes(bgr)
        decision = judge(settings.rois, people, depth.astype(np.float32) * meta.depth_scale)
        if not self._fresh():
            return "UNKNOWN", "capture_stale_after_inference"
        return decision

    def tick(self, camera_error=None):
        if camera_error:
            self.frames.discard_pending()
            self.state, self.reason = "UNKNOWN", camera_error
        capture = self.frames.take()
        if capture is not None:
            self.capture, messages = capture
            self.seq += 1
            try:
                self.state, self.reason = self._evaluate(*messages)
            except Exception as exc:
                self.state, self.reason = "UNKNOWN", f"vision_evaluation_error:{type(exc).__name__}"
        elif not camera_error and self.capture and not self._fresh():
            self.state, self.reason = "UNKNOWN", "synchronized_capture_stale"
        return {"epoch": self.epoch, "seq": self.seq, "capture_unix_ns": self.capture,
                "state": self.state, "reason": self.reason}


def main(argv=None):
    parser = argparse.ArgumentParser(description="Monitor commissioned first-person RGB-D regions")
    parser.add_argument("--config", type=Path, required=True)
    args = parser.parse_args(argv)

    import rclpy
    from leju_interfaces.msg import CameraFrameMeta
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    rclpy.init()
    node = Node("leju_mvp_vision")
    detector = None
    monitor = None
    output_topic = OUTPUT_TOPIC
    try:
        try:
            with args.config.open(encoding="utf-8") as config:
                raw = json.load(config)
            requested_topic = _string(raw.get("io", {}).get("vision_topic", OUTPUT_TOPIC), "vision_topic")
            if not requested_topic.startswith("/"):
                raise ValueError("vision_topic must be an absolute ROS topic name")
            output_topic = requested_topic
            settings = Settings.from_dict(raw["vision"], args.config.resolve().parent)
            if output_topic in settings.topics:
                output_topic = OUTPUT_TOPIC
                raise ValueError("vision_topic must differ from camera topics")
            detector = PersonDetector(settings.model_path, settings.confidence)
            monitor = Monitor(settings, detector)
            qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
            for stream, msg_type, topic in zip(STREAMS, (Image, Image, CameraFrameMeta), settings.topics):
                node.create_subscription(msg_type, topic,
                                         lambda msg, name=stream: monitor.frames.add(name, msg), qos)
        except Exception as exc:
            node.get_logger().error(f"Vision unavailable: {exc}")
            monitor = None
            unavailable = {"epoch": uuid.uuid4().hex, "seq": 0, "capture_unix_ns": 0,
                           "state": "UNKNOWN", "reason": f"vision_unavailable:{exc}"}

        pub = node.create_publisher(String, output_topic, 1)
        binding = CameraBinding()
        checked_at = -math.inf
        camera_error = None

        def publish():
            nonlocal checked_at, camera_error
            now = time.monotonic()
            if monitor is not None and now - checked_at >= 0.1:
                checked_at = now
                previous_error = camera_error
                try:
                    camera_error = binding.error(settings, node.get_publishers_info_by_topic)
                except RuntimeError:
                    camera_error = "camera_graph_unavailable"
                if previous_error and not camera_error:
                    monitor.frames.discard_pending()
            data = monitor.tick(camera_error) if monitor is not None else unavailable
            pub.publish(String(data=json.dumps(data, separators=(",", ":"))))

        node.create_timer(0.04, publish)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if detector is not None:
            detector.close()


if __name__ == "__main__":
    main()
