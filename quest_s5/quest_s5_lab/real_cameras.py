"""Thread-safe storage for real-camera adapters; missing frames stay unavailable."""
import threading


class CameraFrames:
    SIDES = ('head', 'left', 'right')

    def __init__(self, max_age=0.45):
        self.max_age = max_age
        self._lock = threading.Lock()
        self._frames = {}

    def put(self, name, image, timestamp):
        if name not in self.SIDES:
            raise ValueError('unknown camera')
        with self._lock:
            self._frames[name] = (timestamp, image)

    def clear(self, name):
        with self._lock:
            self._frames.pop(name, None)

    def current(self, name, now):
        with self._lock:
            frame = self._frames.get(name)
        if frame is None or not 0 <= now - frame[0] < self.max_age:
            return None
        return frame[1]

    def snapshot(self, now):
        with self._lock:
            frames = [self._frames.get(name) for name in self.SIDES]
        if any(f is None or not 0 <= now-f[0] < self.max_age for f in frames):
            return None
        return [f[1] for f in frames], max(now-f[0] for f in frames)

    def status(self, now):
        with self._lock:
            frames = dict(self._frames)
        return {name: {'fresh': bool(name in frames and 0 <= now-frames[name][0] < self.max_age),
                       'age_ms': max(0, int((now-frames[name][0])*1000)) if name in frames else None}
                for name in self.SIDES}


class RealCameraStream:
    """Three JPEG sources, converted to the existing camera-only wire format.

    Device adapters call frames.put(name, jpeg_bytes, time.monotonic()). A
    missing or stale camera makes the entire strip unavailable.
    """
    def __init__(self, clock=None):
        import time
        self.clock = clock or time.monotonic
        self.frames = CameraFrames()
        self.seq = 0
        self.tilt = 53
        self.error = ''

    def submit(self, seq, tilt):
        self.seq, self.tilt = int(seq), int(tilt)

    def ready(self):
        import cv2
        import numpy as np
        snapshot = self.frames.snapshot(self.clock())
        if snapshot is None:
            return False
        try:
            return all(cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR) is not None
                       for image in snapshot[0])
        except (ValueError, cv2.error):
            return False

    def latest(self):
        import cv2
        import numpy as np
        import struct
        now = self.clock()
        snapshot = self.frames.snapshot(now)
        if snapshot is None:
            return b''
        images, age = snapshot
        try:
            decoded = [cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR) for image in images]
        except (ValueError, cv2.error):
            return b''
        if any(image is None for image in decoded):
            return b''
        strip = np.concatenate([cv2.resize(image, (384, 216)) for image in decoded], axis=1)
        ok, data = cv2.imencode('.jpg', strip, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            return b''
        jpeg = data.tobytes()
        jpeg += b'\0' * (-len(jpeg) % 4)
        age_ms = int((age + max(0., self.clock()-now))*1000)
        return struct.pack('<6I', self.seq, self.tilt, len(jpeg), 0, age_ms, 0) + jpeg

    def close(self):
        for name in CameraFrames.SIDES:
            self.frames.clear(name)


class VideoDevice:
    """Optional V4L2 color adapter for devices that expose a video node."""
    def __init__(self, name, path, frames):
        import time
        self.name, self.path, self.frames = name, path, frames
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name='camera-' + name)
        self._time = time
        self._thread.start()

    def _run(self):
        import cv2
        while not self._stop.is_set():
            cap = cv2.VideoCapture(self.path, cv2.CAP_V4L2)
            try:
                if not cap.isOpened():
                    self.frames.clear(self.name)
                    self._stop.wait(1.0)
                    continue
                while not self._stop.is_set():
                    ok, image = cap.read()
                    acquired = self._time.monotonic()
                    if not ok or image is None:
                        self.frames.clear(self.name)
                        break
                    image = cv2.resize(image, (384, 216))
                    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 85])
                    if ok:
                        self.frames.put(self.name, jpeg.tobytes(), acquired)
            finally:
                cap.release()
            self.frames.clear(self.name)
            self._stop.wait(0.5)

    def close(self):
        self._stop.set()
        self.frames.clear(self.name)
        self._thread.join(timeout=1.0)
