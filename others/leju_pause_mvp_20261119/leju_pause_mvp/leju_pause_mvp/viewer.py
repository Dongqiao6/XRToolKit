"""First-person operator window with rendered-frame heartbeat and pause controls."""

import argparse
import json
from pathlib import Path
import time
import uuid


WINDOW = "Leju | first-person operator"
KEYS = {ord(" "): "pause", ord("r"): "reset", ord("s"): "start",
        ord("a"): "arrive", ord("t"): "tare", ord("g"): "grasp",
        ord("c"): "support", ord("o"): "release"}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    args = parser.parse_args(argv)
    with args.config.open(encoding="utf-8") as file:
        config = json.load(file)

    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    from .vision import _image_array, stamp_ns

    vision = config["vision"]
    io = config.get("io", {})
    size = tuple(vision["image_size"])
    max_age_ns = int(float(vision.get("max_age_s", 0.35)) * 1e9)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("leju_mvp_viewer")
    latest = None
    status = {}
    status_at = 0.0
    epoch = uuid.uuid4().hex
    seq, action_seq, last_drawn_stamp = 0, 0, 0
    last_key, last_key_at = None, 0.0
    viewer_pub = node.create_publisher(String, io.get("viewer_topic", "/leju_mvp/viewer"), 1)
    action_pub = node.create_publisher(String, io.get("action_topic", "/leju_mvp/action"), 10)

    def receive(message):
        nonlocal latest
        if message.header.frame_id == vision["frame_id"]:
            latest = message

    def receive_status(message):
        nonlocal status, status_at
        try:
            decoded = json.loads(message.data)
        except ValueError:
            return
        if isinstance(decoded, dict):
            status = decoded
            status_at = time.monotonic()

    node.create_subscription(Image, vision["color_topic"], receive, qos_profile_sensor_data)
    node.create_subscription(String, io.get("status_topic", "/leju_mvp/status"), receive_status, 3)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 1040, 720)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.008)
            stamp = stamp_ns(latest) if latest is not None else 0
            frame = None
            if stamp and -50_000_000 <= time.time_ns() - stamp <= max_age_ns:
                try:
                    frame = _image_array(latest, size).copy()
                except ValueError:
                    pass
            valid_frame = frame is not None
            if not valid_frame:
                frame = np.zeros((size[1], size[0], 3), dtype=np.uint8)
            else:
                for region in vision["rois"]:
                    x0, y0, x1, y1 = region["xyxy"]
                    cv2.rectangle(frame, (x0, y0), (x1, y1), (40, 220, 255), 1)
            height = 152
            frame = cv2.copyMakeBorder(frame, 0, height, 0, 0, cv2.BORDER_CONSTANT)
            current_status = time.monotonic() - status_at < 0.7
            summary = "  ".join(str(status.get(field, "")) for field in ("stage", "pause", "load"))
            detail = str(status.get("reason") or status.get("blocker") or status.get("notice") or "")
            forces = status.get("normal_n")
            force = f"{forces[0]:.1f}/{forces[1]:.1f} N" if isinstance(forces, list) and len(forces) == 2 else "--"
            image_state = "CAMERA LIVE" if valid_frame else "CAMERA STALE"
            lines = [f"{image_state}  |  Zone {status.get('vision', 'UNKNOWN')}  |  Clamp {force}",
                     summary if current_status else "CONTROLLER STATUS UNAVAILABLE",
                     detail if current_status else "",
                     "SPACE pause  R reset  S confirm empty/start  A arrived",
                     "T tare  G grasp  C confirm support  O release  ESC exit"]
            for i, line in enumerate(lines):
                color = (140, 230, 245) if i < 3 else (220, 220, 220)
                cv2.putText(frame, line[:88], (10, size[1] + 24 + 27*i),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.46, color, 1, cv2.LINE_AA)
            cv2.imshow(WINDOW, frame)
            key = cv2.waitKey(10) & 0xff
            if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in KEYS:
                key_at = time.monotonic()
                # Collapse a burst of repeated keypress events into one request.
                if key == ord(" "):
                    action_pub.publish(String(data="pause"))
                elif valid_frame and (key != last_key or key_at - last_key_at > 1.5):
                    action_seq += 1
                    action_pub.publish(String(data=json.dumps(
                        {"action": KEYS[key], "epoch": epoch, "seq": action_seq,
                         "issued_unix_ns": time.time_ns()})))
                last_key, last_key_at = key, key_at
            if valid_frame and stamp > last_drawn_stamp:
                last_drawn_stamp = stamp
                seq += 1
                viewer_pub.publish(String(data=json.dumps(
                    {"epoch": epoch, "seq": seq, "capture_unix_ns": stamp})))
    except KeyboardInterrupt:
        pass
    finally:
        try:
            action_pub.publish(String(data="pause"))
            rclpy.spin_once(node, timeout_sec=0.02)
        finally:
            cv2.destroyAllWindows()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
