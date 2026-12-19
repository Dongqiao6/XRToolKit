"""Offscreen checks with the actual S5 model. No HTTP server or headset needed."""
from dataclasses import replace
import time
import unittest

import cv2
import numpy as np

from .box_task import BoxTask
from .camera_stream import (
    CameraStream, HEADER, HEIGHT, MAX_POINTS, POINT, TABLE_Z, WIDTH, WORKCELL,
    _Sensors, _Snapshot, _cloud_view,
)
from .teach_model import Sim


def decode(jpeg):
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


def orange_pixels(bgr):
    b, g, r = cv2.split(bgr)
    return np.count_nonzero((r > 180) & (g > 90) & (b < 100))


class ProjectionTest(unittest.TestCase):
    def test_only_visible_finite_depth_samples_are_back_projected(self):
        depth = np.full((6, 10), .5)
        mask = np.zeros((*depth.shape, 2), np.int32)
        rgb = np.zeros((*depth.shape, 3), np.uint8)
        mask[2, 2:9, 0] = WORKCELL
        depth[2, [2, 6, 8]] = [0., np.inf, np.nan]
        rgb[2, 4] = [80, 90, 100]
        xyz, colors = _cloud_view(rgb, depth, mask, [.5, 0, 1.5], np.eye(3), 90.)
        # The only visible pixel is half a pixel left and up from the centre.
        np.testing.assert_allclose(xyz, [[.5 - .5 * .5 / 3, .5 * .5 / 3, 1.]])
        np.testing.assert_array_equal(colors, [[80, 90, 100]])


class RenderTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sim = Sim()
        cls.frame = _Snapshot(sim.q, sim.gaps, BoxTask().state(), 0, 53, True)
        cls.cameras = _Sensors()
        cls.addClassCleanup(cls.cameras.close)

    def test_camera_mount_and_visible_handles(self):
        camera = self.cameras.ids[0]
        data = self.cameras.scene.d
        views = {}
        for tilt in (53, 18):
            jpeg, cloud = self.cameras.render(replace(self.frame, tilt=tilt))
            self.assertEqual(len(jpeg) % 4, 0)
            bgr = decode(jpeg)
            self.assertEqual(bgr.shape, (HEIGHT, 3 * WIDTH, 3))
            views[tilt] = bgr
            if tilt == 53:
                origin = data.cam_xpos[camera].copy()
            else:
                np.testing.assert_allclose(data.cam_xpos[camera], origin)
            angle = np.radians(tilt)
            np.testing.assert_allclose(-data.cam_xmat[camera].reshape(3, 3)[:, 2],
                                       [np.cos(angle), 0, -np.sin(angle)], atol=1e-6)
            top, left, right = np.split(bgr, 3, axis=1)
            self.assertGreater(min(orange_pixels(left), orange_pixels(right)), 500)
            if tilt == 53:
                self.assertGreater(orange_pixels(top), 80)
            else:
                self.assertLess(orange_pixels(top), 20)
            points = np.frombuffer(cloud, POINT)
            self.assertLessEqual(len(points), MAX_POINTS)
            self.assertTrue(np.all(points["rgba"][:, 3] == 255))
            x, y, z = points["xyz"].T
            # Both wrists see the handles even if the head does not.
            for cx, cy, cz in self.frame.task["handles"]:
                seen = (abs(x - cx) < .06) & (abs(y - cy) < .02) & (abs(z - cz - .011) < .003)
                self.assertGreater(np.count_nonzero(seen), 10)
        # Ignore the JPEG chroma interpolation across the edge of the first tile.
        np.testing.assert_array_equal(views[53][:, WIDTH + 2:], views[18][:, WIDTH + 2:])

    def test_table_without_task_has_no_robot_points(self):
        _, cloud = self.cameras.render(replace(self.frame, task=None))
        xyz = np.frombuffer(cloud, POINT)["xyz"]
        self.assertGreater(len(xyz), 100)
        np.testing.assert_allclose(xyz[:, 2], TABLE_Z, atol=.003)

    def test_outcome_flags_do_not_change_pixels_or_depth(self):
        task = dict(self.frame.task, held=True, done=True, phase="done", lifted=True)
        expected = self.cameras.render(self.frame)
        self.assertEqual(self.cameras.render(replace(self.frame, task=task)), expected)


class StreamTest(unittest.TestCase):
    def poll(self, stream, seq):
        timeout = time.monotonic() + 8
        while time.monotonic() < timeout:
            frame = stream.latest()
            if frame and HEADER.unpack_from(frame)[0] == seq:
                return frame
            if stream.error:
                self.fail(stream.error)
            time.sleep(.015)
        self.fail(f"Missing camera frame {seq}")

    def test_first_static_frame_and_latest_pose_after_burst(self):
        sim = Sim()
        stream = CameraStream()
        self.addCleanup(stream.close)
        task = BoxTask().state()
        stream.submit(sim.q, sim.gaps, task, 0, 53, True)
        task.clear()  # The worker should have its own copy even before the first GET.
        packet = self.poll(stream, 0)
        seq, tilt, size, count, age, cloud = HEADER.unpack_from(packet)
        self.assertEqual((seq, tilt, cloud), (0, 53, 1))
        self.assertGreater(count, 1000)
        self.assertEqual(len(packet), HEADER.size + size + 16 * count)
        self.assertEqual((HEADER.size + size) % 4, 0)
        self.assertEqual(decode(packet[HEADER.size:HEADER.size + size]).shape,
                         (HEIGHT, 3 * WIDTH, 3))
        for seq in range(1, 21):
            stream.submit(sim.q, sim.gaps, None, seq, 18, False)
        packet = self.poll(stream, 20)
        seq, tilt, size, count, age, cloud = HEADER.unpack_from(packet)
        self.assertEqual((seq, tilt, cloud, count), (20, 18, 0, 0))
        self.assertEqual(len(packet), HEADER.size + size)
        stream.close()
        self.assertEqual(stream.latest(), b"")


if __name__ == "__main__":
    unittest.main()
