"""Offline frame conversion and WebXR-to-ROS control-permit tests."""
import math
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from real_bridge.core import ArmFeedback, BridgeGate, DUPLICATE, transform_pose
from real_web.server import Hub


def payload(seq, left=0., right=0.):
    def hand(grip):
        return {'pose': [0., 0., 0., 0., 0., 0., 1.], 'grip': grip, 'trigger': 0.}
    return {'id': 1, 'seq': seq, 'focused': True, 'left': hand(left), 'right': hand(right)}


class FrameTests(unittest.TestCase):
    def test_webxr_axes_to_robot_axes(self):
        # XR right -> -Y, up -> +Z, back -> -X. Positions remain metres.
        expected = [([1, 0, 0], [0, -1, 0]), ([0, 1, 0], [0, 0, 1]),
                    ([0, 0, 1], [-1, 0, 0])]
        for source, result in expected:
            with self.subTest(source=source):
                np.testing.assert_allclose(transform_pose(source + [0, 0, 0, 1])[:3], result, atol=1e-12)

    def test_orientation_changes_basis_not_only_position(self):
        # A +90 degree XR-up turn becomes a +90 degree robot-Z turn.
        q = Rotation.from_euler('y', math.pi/2).as_quat().tolist()
        transformed = transform_pose([0., 0., 0.] + q)
        np.testing.assert_allclose(Rotation.from_quat(transformed[3:]).as_matrix(),
                                   Rotation.from_euler('z', math.pi/2).as_matrix(), atol=1e-12)
        # Quaternions q and -q are the same physical orientation.
        inverted = transform_pose([0., 0., 0.] + [-v for v in q])
        np.testing.assert_allclose(Rotation.from_quat(transformed[3:]).as_matrix(),
                                   Rotation.from_quat(inverted[3:]).as_matrix(), atol=1e-12)

    def test_invalid_quaternion_rejected(self):
        for pose in ([0, 0, 0, 0, 0, 0, 0], [0, 0, 0, math.nan, 0, 0, 1]):
            with self.assertRaises(ValueError):
                transform_pose(pose)


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.hub, self.bridge = Hub(), BridgeGate()

    def next(self, seq, t, left=0., right=0., fresh=True):
        self.assertTrue(self.hub.receive(payload(seq, left, right), now=t))
        return self.bridge.update(self.hub.snapshot(now=t), t, fresh)

    def test_duplicate_does_not_turn_grip_into_release(self):
        self.next(1, 10.)
        command = self.next(2, 10.01, .9, .8)
        self.assertEqual(command.grips, (.9, .8))
        self.assertEqual(len(command.axes), 16)
        self.assertEqual(command.received_ns, 10_010_000_000)
        snap = self.hub.snapshot(now=10.02)
        self.assertIs(self.bridge.update(snap, 10.02, True), DUPLICATE)
        self.assertEqual(self.next(3, 10.03, .9, .8).grips, (.9, .8))

    def test_timeout_and_lost_feedback_require_two_released_hands(self):
        self.next(1, 20.)
        self.next(2, 20.01, .9, .8)
        self.assertIsNone(self.bridge.update(self.hub.snapshot(now=20.30), 20.30, True))
        self.assertIsNone(self.next(3, 20.31, .9, .8))
        self.assertIsNone(self.next(4, 20.32, 0., .8))
        self.assertEqual(self.next(5, 20.33).grips, (0., 0.))
        self.assertEqual(self.next(6, 20.34, .9, .8).grips, (.9, .8))
        self.assertIsNone(self.next(7, 20.35, .9, .8, fresh=False))
        self.assertFalse(self.next(8, 20.36, .9, .8).allow)
        self.next(9, 20.37)
        self.assertEqual(self.next(10, 20.38, .9, .8).grips, (.9, .8))

    def test_loss_and_resume_between_polls_still_disarm(self):
        self.next(1, 30.)
        before = self.next(2, 30.01, .9, .8)
        lost = payload(3, .9, .8)
        lost['focused'] = False
        self.hub.receive(lost, now=30.02)
        self.hub.receive(payload(4), now=30.03)
        # The browser has already released and regripped. An HTTP poll that
        # missed that whole transition still observes a changed epoch.
        after = self.next(5, 30.04, .9, .8)
        self.assertGreater(after.epoch, before.epoch)
        self.assertFalse(after.allow)

    def test_left_grip_release_between_polls_does_not_reset_right(self):
        self.next(1, 40.)
        before = self.next(2, 40.01, .9, .8)
        self.hub.receive(payload(3, .0, .8), now=40.02)
        after = self.next(4, 40.03, .9, .8)
        self.assertGreater(after.clutches[0], before.clutches[0])
        self.assertEqual(after.clutches[1], before.clutches[1])
        self.assertEqual(after.epoch, before.epoch)
        self.assertEqual(after.grips, (.9, .8))

    def test_release_used_during_lost_feedback_cannot_rearm(self):
        self.next(1, 50.)
        self.next(2, 50.01, .9, .8)
        self.next(3, 50.02, fresh=False)
        self.assertIsNone(self.bridge.update(self.hub.snapshot(now=50.03), 50.03, True))
        self.assertFalse(self.next(4, 50.04, .9, .8).allow)


class FeedbackTests(unittest.TestCase):
    @staticmethod
    def sample(stamp):
        return {'valid': True, 'frame_monotonic_ns': stamp, 'position_mm': [0.] * 3,
                'rpy_rad': [0.] * 3, 'joint_rad': [0.] * 6, 'wrench': [0.] * 6}

    def test_duplicate_cannot_extend_freshness(self):
        feedback = ArmFeedback()
        fb = self.sample(1_000_000_000)
        feedback.accept(fb, 1_010_000_000)
        self.assertTrue(feedback.fresh(1_020_000_000))
        feedback.accept(fb, 1_260_000_000)
        self.assertFalse(feedback.fresh(1_260_000_000))
        self.assertEqual(feedback.loss_epoch, 1)

    def test_invalid_and_recovery_leave_evidence_for_next_poll(self):
        feedback = ArmFeedback()
        feedback.accept(self.sample(2_000_000_000), 2_010_000_000)
        feedback.accept({'valid': False}, 2_020_000_000)
        feedback.accept(self.sample(2_030_000_000), 2_040_000_000)
        self.assertTrue(feedback.fresh(2_040_000_000))
        self.assertEqual(feedback.loss_epoch, 1)


if __name__ == '__main__':
    unittest.main()
