"""Loopback HTTP and ROS integration with synthetic camera and EDG feedback."""
import http.client
import json
import os
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from .server import Hub, Server

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Joy
    from std_msgs.msg import String
except ImportError:
    rclpy = None


class FakeCamera:
    def latest(self):
        return b'', {'fresh': True, 'loss_epoch': 0, 'age_s': 0.}


@unittest.skipIf(rclpy is None, 'ROS 2 Python dependencies are unavailable')
class BridgeIntegration(unittest.TestCase):
    def test_publish_paired_target_then_revoke_it(self):
        from real_bridge import ros_bridge

        root = '/test_webxr_' + str(os.getpid())
        remaps = ['--ros-args']
        for topic in ('input', 'left/feedback', 'right/feedback'):
            remaps += ['-r', '/s5webvr/' + topic + ':=' + root + '/' + topic]
        token = 'offline-integration-token'
        hub = Hub()
        with tempfile.TemporaryDirectory() as tmp, Server(('127.0.0.1', 0), hub, FakeCamera(), token, tmp) as server:
            options = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '117',
                       'S5_BRIDGE_TOKEN': token, 'S5_RECORD_DIR': tmp}
            with patch.dict(os.environ, options), patch.object(ros_bridge, 'URL', 'http://127.0.0.1:' + str(server.server_port)):
                t = threading.Thread(target=server.serve_forever, daemon=True)
                t.start()
                try:
                    self.run_bridge(server, remaps)
                finally:
                    server.shutdown()
                    t.join()

    def run_bridge(self, server, remaps):
        from real_bridge.ros_bridge import Bridge

        rclpy.init(args=remaps)
        bridge = Bridge()
        fixture = Node('s5_offline_test_fixture')
        pubs = [fixture.create_publisher(String, '/s5webvr/' + side + '/feedback', 1)
                for side in ('left', 'right')]
        output = []
        fixture.create_subscription(Joy, '/s5webvr/input', output.append, 1)
        host = '127.0.0.1:' + str(server.server_port)
        seq = 0

        def feed(grip, focused):
            nonlocal seq
            seq += 1
            hand = {'pose': [1., 2., 3., 0., 0., 0., 1.], 'grip': grip, 'trigger': 0.}
            body = json.dumps({'id': 1, 'seq': seq, 'focused': focused, 'left': hand, 'right': hand})
            conn = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=1)
            try:
                conn.request('POST', '/api/input', body, {'Content-Type': 'application/json',
                           'Origin': 'http://' + host})
                response = conn.getresponse()
                self.assertEqual(response.status, 200)
                response.read()
            finally:
                conn.close()

        def pump(grip, focused, predicate):
            deadline = time.monotonic() + 3.
            while time.monotonic() < deadline:
                feed(grip, focused)
                feedback = String(data=json.dumps({'valid': True, 'frame_monotonic_ns': time.monotonic_ns(),
                    'position_mm': [0.] * 3, 'rpy_rad': [0.] * 3, 'joint_rad': [0.] * 6, 'wrench': [0.] * 6}))
                for pub in pubs:
                    pub.publish(feedback)
                for _ in range(4):
                    rclpy.spin_once(bridge, timeout_sec=.01)
                    rclpy.spin_once(fixture, timeout_sec=.01)
                if output and predicate(output[-1]):
                    return output[-1]
            self.fail('expected paired input was never observed')

        try:
            released = pump(0., True, lambda msg: msg.buttons[0] and msg.axes[-2] == 0.)
            active = pump(.9, True, lambda msg: msg.buttons[0] and msg.axes[-2] > .8)
            self.assertEqual(active.header.frame_id, 'robot_base')
            self.assertEqual(list(active.axes[:3]), [-3., -1., 2.])
            self.assertEqual(list(active.axes[7:10]), [-3., -1., 2.])
            self.assertEqual(active.buttons[2], released.buttons[2])
            lost = pump(.9, False, lambda msg: not msg.buttons[0] and msg.buttons[2] > active.buttons[2])
            self.assertEqual(list(lost.axes), [0.] * 16)
        finally:
            bridge.destroy_node()
            fixture.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    unittest.main()
