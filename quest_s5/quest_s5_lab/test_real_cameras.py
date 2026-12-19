import unittest
from .real_cameras import CameraFrames, RealCameraStream


class CameraFramesTest(unittest.TestCase):
    def test_triptych_requires_three_fresh_real_frames(self):
        import cv2
        import numpy as np
        stream = RealCameraStream(clock=lambda: 10.0)
        image = np.full((20, 20, 3), 127, dtype=np.uint8)
        jpeg = cv2.imencode('.jpg', image)[1].tobytes()
        stream.submit(7, 53)
        stream.frames.put('head', jpeg, 9.9)
        stream.frames.put('left', jpeg, 9.9)
        self.assertFalse(stream.ready())
        self.assertEqual(stream.latest(), b'')
        stream.frames.put('right', jpeg, 9.9)
        self.assertTrue(stream.ready())
        packet=stream.latest()
        self.assertEqual(int.from_bytes(packet[:4], 'little'), 7)
        self.assertGreaterEqual(int.from_bytes(packet[16:20], 'little'), 99)
        self.assertGreater(len(packet), 24)

    def test_missing_stale_and_clear(self):
        frames = CameraFrames(max_age=0.45)
        self.assertIsNone(frames.current('head', 1.0))
        frames.put('head', b'frame', 1.0)
        self.assertEqual(frames.current('head', 1.2), b'frame')
        self.assertIsNone(frames.current('head', 1.5))
        frames.clear('head')
        self.assertIsNone(frames.current('head', 1.2))

    def test_corrupt_camera_data_cannot_enable_real_mode(self):
        stream = RealCameraStream(clock=lambda: 10.0)
        for name in ('head','left','right'):
            stream.frames.put(name, b'not a jpeg', 9.9)
        self.assertFalse(stream.ready())
