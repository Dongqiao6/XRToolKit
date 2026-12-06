"""Run the ROS 2 task loop with monitored final command outputs."""

import argparse
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import sys
import time

from .core import Controller, Settings, Stage


CONTROL_PERIOD_S = 0.02
CONTROL_OVERRUN_S = 0.10


def load_site(path):
    with path.open(encoding="utf-8") as file:
        config = json.load(file)
    settings = Settings(**config["control"])
    if settings.commissioned:
        evidence = config.get("evidence", {})
        for key in ("robot_setup", "force_axis", "workspace_and_stations", "loaded_hold",
                    "stop_distance", "vision_coverage", "input_freshness"):
            if not isinstance(evidence.get(key), str) or not evidence[key].strip():
                raise ValueError(f"commissioning evidence missing: {key}")
        if config.get("vision", {}).get("commissioned") is not True:
            raise ValueError("vision is not commissioned")
    return config, settings


def json_numbers(value):
    if isinstance(value, dict):
        return {key: json_numbers(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_numbers(item) for item in value]
    return None if isinstance(value, float) and not math.isfinite(value) else value


def write_log(file, sample, now, status, output):
    feedback = asdict(sample)
    for side in ("left", "right"):
        arm = feedback[side]
        if arm:
            for clock in ("tcp_at", "status_at", "force_at"):
                arm[clock.removesuffix("_at") + "_age_s"] = round(now - arm[clock], 4)
    row = {"unix_ns": time.time_ns(), "monotonic_s": now, "status": status,
           "feedback": feedback, "output": asdict(output)}
    file.write(json.dumps(json_numbers(row), ensure_ascii=False, allow_nan=False) + "\n")
    file.flush()


class LoadMarker:
    """Keep unknown payload state across application restarts."""

    def __init__(self, path):
        self.path = path

    def check_empty(self):
        if self.path.exists():
            raise ValueError("previous load is unresolved; arrange physical support and confirm empty")

    def mark(self):
        temporary = self.path.with_suffix(".tmp")
        with temporary.open("w", encoding="utf-8") as file:
            file.write(f"{time.time_ns()}\n")
            file.flush()
            os.fsync(file.fileno())
        temporary.replace(self.path)
        self.sync_directory()

    def clear(self):
        self.path.unlink(missing_ok=True)
        self.sync_directory()

    def sync_directory(self):
        if not hasattr(os, "O_DIRECTORY"):
            return
        descriptor = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)


def control_loop(config, settings, logfile, observe, marker=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    from .ros_io import RosIO

    control = Controller(settings, time.time_ns())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("leju_mvp_observer" if observe else "leju_mvp_control")
    io = None
    try:
        io = RosIO(node, config, observe=observe)
        print("Observation only." if observe else "Guarded task ready. Focus the viewer for controls.", flush=True)
        last_tick = last_status_at = 0.0
        last_event = None
        marker_active = False
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.005)
            now = time.monotonic()
            if now - last_tick < CONTROL_PERIOD_S:
                continue
            previous = last_tick
            last_tick = now
            if control.started and previous and now - previous > CONTROL_OVERRUN_S:
                control.pause(now, "CONTROL_LOOP_OVERRUN")
            sample = io.feedback(now)
            actions = io.take_actions()
            output = control.tick(sample, now, () if observe else actions)
            if not observe:
                if control.contact_possible and not marker_active:
                    marker.mark()
                    marker_active = True
                if marker_active and control.stage == Stage.DONE:
                    marker.clear()
                    marker_active = False
                io.send(output)
            status = control.status(sample, now)
            status["observation_only"] = observe
            status["io_interlock"] = sample.interlock
            if sample.vision:
                status["vision"] = sample.vision.state
                status["vision_reason"] = sample.vision.reason
            event = tuple(status[k] for k in ("stage", "pause", "reason", "blocker", "notice", "load"))
            if event != last_event or now - last_status_at >= 0.20:
                io.report(status)
                write_log(logfile, sample, now, status, output)
                last_status_at = now
            if event != last_event:
                print(" | ".join(str(item) for item in event if item), flush=True)
                last_event = event
    except KeyboardInterrupt:
        print("Closing. Using driver watchdogs if zero commands do not reach the controllers.", flush=True)
    finally:
        try:
            if io is not None and not observe:
                for _ in range(10):
                    io.emergency_zero()
                    time.sleep(CONTROL_PERIOD_S)
                if control.contact_possible:
                    print("Load state unresolved. Keep the exclusion area and arrange physical support.", file=sys.stderr)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--mode", required=True, choices=("observe", "robot", "confirm-empty"))
    parser.add_argument("--log-dir", type=Path, default=Path("runs"))
    args = parser.parse_args(argv)
    try:
        config, settings = load_site(args.config.resolve())
        if args.mode == "robot" and not settings.commissioned:
            raise ValueError("site is uncommissioned; use --mode observe")
        args.log_dir.mkdir(parents=True, exist_ok=True)
        log_path = args.log_dir / f"mvp-{time.time_ns()}.jsonl"
        if args.mode == "observe":
            with log_path.open("x", encoding="utf-8") as logfile:
                control_loop(config, settings, logfile, observe=True)
        else:
            import fcntl

            state_dir = Path.home() / ".local" / "state" / "leju_pause_mvp"
            state_dir.mkdir(parents=True, exist_ok=True)
            marker = LoadMarker(state_dir / "load_pending.json")
            with Path("/tmp/leju_mvp_control.lock").open("a", encoding="utf-8") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                if args.mode == "confirm-empty":
                    marker.clear()
                    print("Empty confirmed by operator. No motion commands were issued.")
                else:
                    marker.check_empty()
                    with log_path.open("x", encoding="utf-8") as logfile:
                        control_loop(config, settings, logfile, observe=False, marker=marker)
    except (OSError, ImportError, ValueError, KeyError) as exc:
        print(f"leju_mvp: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
