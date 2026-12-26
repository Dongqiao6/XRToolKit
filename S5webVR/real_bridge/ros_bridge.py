"""Publish atomic paired WebXR samples and collect measured EDG feedback."""
import json
import os
import threading
import time
import urllib.request

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from .core import ArmFeedback, BridgeGate, DUPLICATE, INPUT_FRAME, INPUT_TOPIC, MAX_INT32, SIDES
from .record import Journal

URL = 'http://127.0.0.1:8730'
# Loopback is deliberate. Do not inherit HTTP_PROXY from a desktop shell.
HTTP = urllib.request.build_opener(urllib.request.ProxyHandler({}))


class Bridge(Node):
    def __init__(self):
        super().__init__('s5_webxr_bridge')
        self.gate = BridgeGate()
        self.snapshot = None
        self.arms = {side: ArmFeedback() for side in SIDES}
        self.last_target = None
        self.control_state = 'waiting_feedback'
        self.camera = (0., False, 0)
        self.transport_epoch = 0
        self.dependency_epochs = None
        self.publish_seq = 0
        self.mutex = threading.Lock()
        self.token = os.environ['S5_BRIDGE_TOKEN']
        self.journal = Journal(os.environ.get('S5_RECORD_DIR', 'real_web/records'))
        self.publisher = self.create_publisher(Joy, INPUT_TOPIC, 1)
        self.subscriptions_edg = [
            self.create_subscription(String, '/s5webvr/' + side + '/feedback',
                                     lambda msg, side=side: self.on_feedback(side, msg), 1)
            for side in SIDES
        ]
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.01, self.tick, clock=self.clock)
        self.stop = threading.Event()
        self.threads = [threading.Thread(target=task, daemon=True)
                        for task in (self.poll_input, self.send_feedback)]
        for thread in self.threads:
            thread.start()

    def on_feedback(self, side, msg):
        try:
            data = json.loads(msg.data)
            # Reject JSON's optional nonfinite number extensions before journaling.
            json.dumps(data, allow_nan=False)
        except (ValueError, TypeError, RecursionError):
            data = None
        now = time.monotonic_ns()
        with self.mutex:
            self.arms[side].accept(data, now)
        self.journal.put('feedback', {'side': side, 'feedback': data})

    def poll_input(self):
        while not self.stop.is_set():
            try:
                with HTTP.open(URL + '/api/status', timeout=.12) as response:
                    status = json.loads(response.read(65537))
                snapshot, camera = status['input'], status['camera']
                camera_fresh = camera['fresh'] is True
                camera_epoch = camera['loss_epoch']
                with self.mutex:
                    self.snapshot = snapshot
                    self.camera = (time.monotonic(), camera_fresh, camera_epoch)
            except (OSError, ValueError, TypeError, KeyError):
                with self.mutex:
                    if self.snapshot is not None:
                        self.transport_epoch += 1
                    self.snapshot = None
            self.stop.wait(.012)

    def send_feedback(self):
        while not self.stop.is_set():
            with self.mutex:
                now = time.monotonic_ns()
                arms = {side: dict(stream.data or {}, valid=stream.fresh(now),
                                   bridge_age_s=stream.age(now))
                        for side, stream in self.arms.items()}
                target = self.last_target
                control = self.control_state
            body = json.dumps({'arms': arms, 'target': target, 'control': control}, allow_nan=False).encode()
            request = urllib.request.Request(URL + '/api/feedback', data=body,
                headers={'Content-Type': 'application/json', 'X-Bridge-Token': self.token}, method='POST')
            try:
                with HTTP.open(request, timeout=.12):
                    pass
            except OSError:
                # Status upload is separate from the control input watchdog.
                pass
            self.stop.wait(.10)

    def publish(self, *, received_ns, allow, axes, clutches):
        self.publish_seq += 1
        if max(self.publish_seq, self.gate.epoch, *clutches) > MAX_INT32:
            raise RuntimeError('paired input counter exhausted; restart the session')
        msg = Joy()
        msg.header.frame_id = INPUT_FRAME
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(received_ns, 10**9)
        msg.axes = axes
        msg.buttons = [int(allow), self.publish_seq, self.gate.epoch, *clutches]
        self.publisher.publish(msg)

    def release(self, now_ns, reason):
        with self.mutex:
            previous = self.last_target
            self.last_target = None
            self.control_state = reason
        if previous is not None and previous['allowed']:
            self.journal.put('event', {'reason': reason, 'epoch': self.gate.epoch})
        self.publish(received_ns=now_ns, allow=False, axes=[0.] * 16, clutches=self.gate.clutches)

    def tick(self):
        with self.mutex:
            now_ns = time.monotonic_ns()
            snapshot, camera = self.snapshot, self.camera
            arm_fresh = all(stream.fresh(now_ns) for stream in self.arms.values())
            epochs = (self.transport_epoch, camera[2], *(stream.loss_epoch for stream in self.arms.values()))
        if self.dependency_epochs != epochs:
            self.gate.suspend()
            self.dependency_epochs = epochs
        blocked = None
        if self.journal.fault.is_set():
            blocked = 'journal_fault'
        elif not arm_fresh:
            blocked = 'waiting_feedback'
        elif not camera[1] or now_ns/1e9-camera[0] > .25:
            blocked = 'waiting_camera'
        result = self.gate.update(snapshot, now_ns/1e9, blocked is None)
        if result is DUPLICATE:
            return
        if result is None:
            self.release(now_ns, blocked or 'input_unavailable')
            return
        target = {'session': result.session, 'seq': result.seq, 'received_monotonic_ns': result.received_ns,
                  'poses': result.poses, 'grips': result.grips, 'allowed': result.allow,
                  'epoch': result.epoch, 'clutch_epochs': result.clutches,
                  'input_seq': self.publish_seq + 1}
        if not self.journal.put('target', target):
            self.gate.suspend()
            self.release(now_ns, 'journal_fault')
            return
        self.publish(received_ns=result.received_ns, allow=result.allow,
                     axes=result.axes, clutches=result.clutches)
        with self.mutex:
            self.last_target = target
            self.control_state = 'ready' if result.allow else 'waiting_release'

    def destroy_node(self):
        self.stop.set()
        for thread in self.threads:
            thread.join(timeout=.25)
        self.journal.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
