"""Regression: motion gating must never overwrite the optional permit gate."""
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

os.environ.setdefault('ROS_DOMAIN_ID', '142')
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
import camera_zone as zone


class GateSeparationTest(unittest.TestCase):
    def run_one_frame(self, direct):
        frame = SimpleNamespace(color=np.zeros((4, 4, 3), dtype=np.uint8),
                                depth=np.ones((4, 4), dtype=np.float32))
        camera = Mock(intr=None)
        camera.frames.return_value = iter([frame])
        pose = Mock()
        pose.detect_for_video.return_value = SimpleNamespace(pose_landmarks=[])
        hands = Mock()
        hands.detect_for_video.return_value = SimpleNamespace(hand_landmarks=[])
        permit = Mock()
        args = ['camera_zone.py', '--no-base-frame']
        if direct:
            args.append('--direct-permit')
        with patch.object(sys, 'argv', args), \
             patch.object(zone, 'open_camera', return_value=camera), \
             patch.object(zone, 'make_pose', return_value=pose), \
             patch.object(zone, 'make_hands', return_value=hands), \
             patch.object(zone, 'frame_quality', return_value=(True, 'ok')), \
             patch.object(zone, 'judge', return_value=('空闲', 'test frame', {})) as judge, \
             patch.object(zone, 'PermitGate', return_value=permit) as factory, \
             patch.object(zone.cv2, 'destroyAllWindows'):
            self.assertEqual(zone.main(), 0)
        self.assertIsInstance(judge.call_args.args[5], zone.MotionGate)
        if direct:
            factory.assert_called_once()
            permit.feed.assert_called_once()
            permit.shutdown.assert_called_once()
        else:
            factory.assert_not_called()
            permit.feed.assert_not_called()
        camera.close.assert_called_once()
        pose.close.assert_called_once()
        hands.close.assert_called_once()

    def test_without_direct_permit(self):
        self.run_one_frame(False)

    def test_with_direct_permit(self):
        self.run_one_frame(True)


if __name__ == '__main__':
    unittest.main()
