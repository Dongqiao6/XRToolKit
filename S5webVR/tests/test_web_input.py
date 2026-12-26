"""Offline WebXR transport and release-to-rearm tests. No ROS or hardware."""
import copy
import unittest

from real_web.server import Hub, TIMEOUT


def frame(seq, left=0.0, right=0.0, *, session=123, focused=True):
    def hand(grip):
        return {'pose': [0., 0., 0., 0., 0., 0., 1.],
                'grip': grip, 'trigger': 0.}
    return {'id': session, 'seq': seq, 'focused': focused,
            'left': hand(left), 'right': hand(right)}


class WebInputTests(unittest.TestCase):
    def setUp(self):
        self.hub = Hub()

    def send(self, seq, t, left=0., right=0., **kw):
        return self.hub.receive(frame(seq, left, right, **kw), now=t)

    def test_start_requires_both_released_then_allows_independent_grips(self):
        self.assertTrue(self.send(1, 1., 0.8, 0.))
        self.assertFalse(self.hub.snapshot(now=1.)['armed'])
        self.assertTrue(self.send(2, 1.01, 0., .8))
        self.assertFalse(self.hub.snapshot(now=1.01)['armed'])
        self.assertTrue(self.send(3, 1.02, .39, .39))
        self.assertTrue(self.hub.snapshot(now=1.02)['armed'])
        self.assertTrue(self.send(4, 1.03, .8, 0.))
        self.assertTrue(self.hub.snapshot(now=1.03)['armed'])

    def test_timeout_and_tracking_loss_require_a_fresh_both_release(self):
        self.send(1, 1.)
        self.send(2, 1.01, .8, .8)
        self.assertFalse(self.hub.snapshot(now=1.01 + TIMEOUT + .001)['armed'])
        self.send(3, 1.30, .8, .8)
        self.assertFalse(self.hub.snapshot(now=1.30)['armed'])
        self.send(4, 1.31, 0., .8)
        self.assertFalse(self.hub.snapshot(now=1.31)['armed'])
        self.send(5, 1.32, 0., 0.)
        self.assertTrue(self.hub.snapshot(now=1.32)['armed'])
        self.send(6, 1.33, .8, .8, focused=False)
        self.assertFalse(self.hub.snapshot(now=1.33)['armed'])
        self.send(7, 1.34, .8, 0.)
        self.assertFalse(self.hub.snapshot(now=1.34)['armed'])
        self.send(8, 1.35)
        self.assertTrue(self.hub.snapshot(now=1.35)['armed'])

    def test_bad_tracking_does_not_preserve_previous_permission(self):
        self.send(1, 2.)
        packet = frame(2, .8, .8)
        packet['left']['pose'] = None
        self.assertTrue(self.hub.receive(packet, now=2.01))
        self.assertFalse(self.hub.snapshot(now=2.01)['armed'])
        self.send(3, 2.02, .8, 0.)
        self.assertFalse(self.hub.snapshot(now=2.02)['armed'])

    def test_old_sequence_cannot_extend_lease_or_change_data(self):
        self.send(1, 3.)
        self.send(2, 3.01, .8, 0.)
        old = self.hub.snapshot(now=3.02)
        self.assertFalse(self.send(2, 3.20))
        self.assertFalse(self.send(1, 3.21))
        self.assertEqual(self.hub.snapshot(now=3.21)['seq'], old['seq'])
        self.assertFalse(self.hub.snapshot(now=3.01 + TIMEOUT + .001)['armed'])

    def test_session_replacement_and_retired_session_replay(self):
        self.send(1, 4.)
        self.assertFalse(self.send(1, 4.01, session=456))
        self.assertFalse(self.send(2, 4.30, session=456))
        self.assertTrue(self.send(1, 4.31, .8, 0., session=456))
        self.assertFalse(self.hub.snapshot(now=4.31)['armed'])
        self.assertTrue(self.send(2, 4.32, session=456))
        self.assertTrue(self.hub.snapshot(now=4.32)['armed'])
        self.assertFalse(self.send(3, 4.60, session=123))
        self.assertFalse(self.send(1, 4.60, session=123))

    def test_snapshot_does_not_allow_external_mutation(self):
        self.send(1, 5.)
        snap = self.hub.snapshot(now=5.)
        before = copy.deepcopy(snap)
        snap['hands']['left']['pose'][0] = 10.
        self.assertEqual(self.hub.snapshot(now=5.), before)

    def test_browser_can_report_release_missed_by_http(self):
        self.send(1, 6.)
        self.send(2, 6.01, .8, .8)
        before = self.hub.snapshot(now=6.01)
        packet = frame(3, .8, .8)
        packet['clutch'] = [1, 0]
        self.assertTrue(self.hub.receive(packet, now=6.02))
        after = self.hub.snapshot(now=6.02)
        self.assertEqual(after['clutch_epochs'], [before['clutch_epochs'][0] + 1, before['clutch_epochs'][1]])
        self.assertEqual(after['hands']['left']['grip'], .8)

    def test_camera_disconnect_invalidates_retained_image(self):
        import time
        from real_web.server import Camera
        camera = Camera(None)
        camera.healthy = True
        camera.at = time.monotonic()
        self.assertTrue(camera.latest()[1]['fresh'])
        camera._invalidate('capture_failed')
        state = camera.latest()[1]
        self.assertFalse(state['fresh'])
        self.assertEqual(state['loss_epoch'], 1)


if __name__ == '__main__':
    unittest.main()
