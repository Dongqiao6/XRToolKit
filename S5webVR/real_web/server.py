"""Loopback-only Quest input, live feedback and offline replay. No robot commands."""
import argparse
import json
import math
import os
import queue
from pathlib import Path
import secrets
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
TIMEOUT = .25
FEEDBACK_TIMEOUT = .5
SIDES = ('left', 'right')
CAMERA_TIMEOUT = .5


def parse_hand(value):
    if not isinstance(value, dict):
        return None
    p, g, t = value.get('pose'), value.get('grip'), value.get('trigger', 0)
    if not isinstance(p, list) or len(p) != 7:
        return None
    if any(type(x) not in (int, float) or not -math.inf < x < math.inf for x in p + [g, t]):
        return None
    if any(abs(x) > 100 for x in p[:3]) or any(abs(x) > 2 for x in p[3:]):
        return None
    if not .95 < sum(x*x for x in p[3:]) < 1.05:
        return None
    if not (0 <= g <= 1 and 0 <= t <= 1):
        return None
    return {'pose': p[:], 'grip': g, 'trigger': t}


class Recorder:
    """Bounded nonblocking log queue; timestamps describe acquisition, not disk writes."""
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        name = time.strftime('%Y%m%d-%H%M%S') + '-' + secrets.token_hex(4)
        self.folder = self.root / name
        self.folder.mkdir(mode=0o700)
        self.file = (self.folder / 'events.jsonl').open('a', encoding='utf8', buffering=1)
        os.chmod(self.folder / 'events.jsonl', 0o600)
        self.queue = queue.Queue(maxsize=512)
        self.dropped = 0
        self.error = None
        self.failed = 0
        self.closed = False
        self.worker = threading.Thread(target=self._worker, daemon=True)
        self.worker.start()

    def _enqueue(self, item):
        if self.closed: return
        try:
            self.queue.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    def write(self, kind, data, now=None):
        self._enqueue(('row', {'kind': kind, 'monotonic': time.monotonic() if now is None else now,
                                'wall_time': time.time(), 'data': data}))

    def frame(self, jpeg, now):
        self._enqueue(('frame', (bytes(jpeg), now, time.time())))

    def _worker(self):
        reported = 0
        reported_failures = 0
        while True:
            item = self.queue.get()
            try:
                if item is None: break
                if self.dropped != reported:
                    row = {'kind':'recording_loss', 'monotonic':time.monotonic(), 'wall_time':time.time(),
                           'data':{'queue_dropped_total':self.dropped}}
                    self.file.write(json.dumps(row, separators=(',', ':'))+'\n')
                    reported = self.dropped
                if self.failed != reported_failures:
                    row = {'kind':'recording_error', 'monotonic':time.monotonic(), 'wall_time':time.time(),
                           'data':{'write_failures_total':self.failed, 'last_error':self.error}}
                    self.file.write(json.dumps(row, ensure_ascii=False, separators=(',', ':'))+'\n')
                    reported_failures = self.failed
                kind, data = item
                if kind == 'frame':
                    jpeg, now, wall = data
                    name = 'frame-%d.jpg' % time.monotonic_ns()
                    (self.folder / name).write_bytes(jpeg)
                    row = {'kind':'camera', 'monotonic':now, 'wall_time':wall, 'data':{'file':name}}
                else:
                    row = data
                self.file.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(',', ':'))+'\n')
            except (OSError, ValueError, TypeError) as exc:
                self.error = str(exc)
                self.failed += 1
            finally:
                self.queue.task_done()
        try: self.file.close()
        except OSError as exc: self.error = str(exc)

    def status(self):
        return {'dropped':self.dropped, 'failed':self.failed, 'error':self.error, 'queued':self.queue.qsize()}

    def close(self):
        self.closed = True
        try:
            self.queue.put(None, timeout=2)
            self.worker.join(timeout=5)
        except queue.Full:
            self.error = 'recording queue did not drain'


class Hub:
    def __init__(self, recorder=None):
        self.lock = threading.RLock()
        self.recorder = recorder
        self.session = None
        self.seq = -1
        self.received = None
        self.hands = {s: None for s in SIDES}
        self.armed = False
        self.reason = '等待双手控制器'
        self.loss_epoch = 1
        self.clutch_epochs = [1, 1]
        self.client_clutch = [0, 0]
        self.held = [False, False]
        self.feedback = None
        self.feedback_at = None
        self.retired = set()

    def _invalidate(self, reason, now):
        if self.armed:
            self.loss_epoch += 1
            if self.recorder:
                self.recorder.write('event', {'reason': reason, 'loss_epoch': self.loss_epoch}, now)
        self.armed = False
        self.held = [False, False]
        self.reason = reason

    def _expire(self, now):
        if self.received is not None and now - self.received >= TIMEOUT:
            self._invalidate('输入超时，双松重新接管', now)

    def receive(self, payload, now=None):
        if not isinstance(payload, dict):
            return False
        uid, seq = payload.get('id'), payload.get('seq')
        if type(uid) is not int or type(seq) is not int or not 0 < uid < (1 << 53) or not 0 < seq < (1 << 53):
            return False
        with self.lock:
            now = time.monotonic() if now is None else now
            self._expire(now)
            if uid != self.session:
                if uid in self.retired or seq != 1 or (self.received is not None and now - self.received < TIMEOUT):
                    return False
                if self.session is not None:
                    self.retired.add(self.session)
                self.loss_epoch += 1
                self.session, self.seq, self.armed = uid, -1, False
                self.client_clutch = [0, 0]
            if seq <= self.seq:
                return False
            self.seq, self.received = seq, now
            self.hands = {s: parse_hand(payload.get(s)) for s in SIDES}
            counts = payload.get('clutch', self.client_clutch)
            valid_counts = (isinstance(counts, list) and len(counts) == 2 and
                            all(type(n) is int and old <= n < (1 << 31)
                                for old, n in zip(self.client_clutch, counts)))
            valid = payload.get('focused') is True and all(self.hands.values()) and valid_counts
            if not valid:
                self._invalidate('跟踪、焦点或画面丢失，双松重新接管', now)
            elif not self.armed:
                if all(self.hands[s]['grip'] < .4 for s in SIDES):
                    self.armed = True
                    self.reason = '就绪，侧握接管'
                else:
                    self.reason = '请先双松'
            else:
                self.reason = '就绪'
            if valid:
                for i, side in enumerate(SIDES):
                    grip = self.hands[side]['grip']
                    released = self.held[i] and grip < .4
                    if released or counts[i] != self.client_clutch[i]:
                        self.clutch_epochs[i] += 1
                    self.held[i] = not released and (self.held[i] or grip > .6)
                self.client_clutch = counts[:]
            snap = self._snapshot(now)
            if self.recorder:
                self.recorder.write('input', snap, now)
            return True

    def _snapshot(self, now):
        return {'session': self.session, 'seq': self.seq, 'received_monotonic': self.received,
                'received_monotonic_ns': round(self.received * 1e9) if self.received is not None else None,
                'hands': self.hands, 'armed': self.armed, 'reason': self.reason,
                'loss_epoch': self.loss_epoch, 'clutch_epochs': self.clutch_epochs[:]}

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            self._expire(now)
            # JSON round trip makes the returned nested data independent.
            return json.loads(json.dumps(self._snapshot(now), allow_nan=False))

    def update_feedback(self, value, now=None):
        now = time.monotonic() if now is None else now
        if not isinstance(value, dict):
            raise ValueError('feedback must be object')
        json.dumps(value, allow_nan=False)
        with self.lock:
            self.feedback, self.feedback_at = value, now
            if self.recorder:
                self.recorder.write('feedback', value, now)

    def feedback_snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            age = None if self.feedback_at is None else max(0., now - self.feedback_at)
            return {'data': self.feedback, 'age_s': age,
                    'fresh': age is not None and age < FEEDBACK_TIMEOUT}


class Camera:
    def __init__(self, source, recorder=None, record_interval=.1):
        self.source, self.recorder, self.record_interval = source, recorder, record_interval
        self.frame = b''
        self.at = None
        self.error = '未配置相机' if source is None else '等待相机'
        self.healthy = False
        self.loss_epoch = 0
        self.lock = threading.Lock()
        self.stop = threading.Event()
        if source is not None:
            threading.Thread(target=self._run, daemon=True).start()

    def _invalidate(self, reason):
        if self.healthy:
            self.loss_epoch += 1
        self.healthy = False
        self.error = reason

    def _run(self):
        try:
            import cv2
            source = int(self.source) if self.source.isdecimal() else self.source
            cap = cv2.VideoCapture(source)
            if not cap.isOpened():
                cap.release()
                raise RuntimeError('无法打开相机源')
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            last_record = 0.
            failed = False
            try:
                while not self.stop.is_set():
                    ok, image = cap.read()
                    if not ok:
                        if not failed and self.recorder: self.recorder.write('camera_error', {'reason':'capture_failed'})
                        failed = True
                        with self.lock: self._invalidate('相机读取失败')
                        self.stop.wait(.1)
                        continue
                    now = time.monotonic()
                    ok, encoded = cv2.imencode('.jpg', image)
                    if not ok:
                        with self.lock: self._invalidate('相机编码失败')
                        continue
                    frame = encoded.tobytes()
                    if failed and self.recorder: self.recorder.write('camera_recovered', {}, now)
                    failed = False
                    with self.lock:
                        if self.healthy and now-self.at >= CAMERA_TIMEOUT:
                            self._invalidate('相机画面过期')
                        self.frame, self.at, self.error = frame, now, None
                        self.healthy = True
                    if self.recorder and now - last_record >= self.record_interval:
                        self.recorder.frame(frame, now)
                        last_record = now
            finally:
                cap.release()
        except Exception as exc:
            if self.recorder: self.recorder.write('camera_error', {'reason':str(exc)})
            with self.lock: self._invalidate(str(exc))

    def latest(self):
        with self.lock:
            age = None if self.at is None else max(0., time.monotonic() - self.at)
            if self.healthy and age >= CAMERA_TIMEOUT:
                self._invalidate('相机画面过期')
            return self.frame, {'age_s': age, 'fresh': self.healthy, 'error': self.error,
                                'loss_epoch': self.loss_epoch}


class Server(ThreadingHTTPServer):
    daemon_threads = True
    def __init__(self, address, hub, camera, token, logs):
        super().__init__(address, Handler)
        self.hub, self.camera, self.token, self.logs = hub, camera, token, Path(logs)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args): pass
    def valid_host(self):
        return self.headers.get('Host') in ('127.0.0.1:%d' % self.server.server_port, 'localhost:%d' % self.server.server_port)
    def send(self, data, mime, code=200):
        self.send_response(code)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)
    def send_json(self, value, code=200):
        self.send(json.dumps(value, ensure_ascii=False, allow_nan=False).encode(), 'application/json; charset=utf-8', code)
    def do_GET(self):
        if not self.valid_host(): return self.send_error(403)
        path = urlparse(self.path).path
        if path in ('/', '/app.js'):
            file = HERE / ('index.html' if path == '/' else 'app.js')
            return self.send(file.read_bytes(), 'text/html; charset=utf-8' if path == '/' else 'text/javascript; charset=utf-8')
        if path == '/api/input': return self.send_json(self.server.hub.snapshot())
        if path == '/api/status':
            _, camera = self.server.camera.latest()
            return self.send_json({'input': self.server.hub.snapshot(), 'feedback': self.server.hub.feedback_snapshot(), 'camera': camera, 'recording': self.server.hub.recorder.status() if self.server.hub.recorder else None})
        if path == '/camera.jpg':
            frame, info = self.server.camera.latest()
            return self.send(frame if info['fresh'] else b'', 'image/jpeg', 200 if info['fresh'] else 503)
        if path == '/api/recordings':
            return self.send_json(sorted(p.name for p in self.server.logs.iterdir() if p.is_dir() and (p/'events.jsonl').is_file()))
        parts = path.strip('/').split('/')
        if len(parts) == 3 and parts[0] == 'replay' and all(p not in ('', '.', '..') for p in parts):
            base = (self.server.logs / parts[1]).resolve()
            f = (base / parts[2]).resolve()
            if base.parent == self.server.logs.resolve() and f.parent == base and (parts[2] == 'events.jsonl' or (parts[2].startswith('frame-') and parts[2].endswith('.jpg'))) and f.is_file():
                return self.send(f.read_bytes(), 'application/x-ndjson' if parts[2].endswith('.jsonl') else 'image/jpeg')
        self.send_error(404)
    def do_POST(self):
        if not self.valid_host(): return self.send_error(403)
        if self.path == '/api/input':
            if self.headers.get('Origin') != 'http://' + self.headers['Host']: return self.send_error(403)
        elif self.path == '/api/feedback':
            if not secrets.compare_digest(self.headers.get('X-Bridge-Token', ''), self.server.token): return self.send_error(403)
        else: return self.send_error(404)
        if self.headers.get_content_type() != 'application/json': return self.send_error(400)
        try:
            n = int(self.headers.get('Content-Length', '0'))
            if not 0 < n <= 65536: return self.send_error(413)
            value = json.loads(self.rfile.read(n), parse_constant=lambda _: (_ for _ in ()).throw(ValueError()))
            if self.path == '/api/input':
                accepted = self.server.hub.receive(value)
                return self.send_json({'accepted': accepted, 'input': self.server.hub.snapshot()}, 200 if accepted else 409)
            self.server.hub.update_feedback(value)
            return self.send_json({'ok': True})
        except (ValueError, TypeError, OverflowError, RecursionError):
            return self.send_error(400)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8730)
    parser.add_argument('--camera', help='OpenCV camera index, device path or local MJPEG URL')
    parser.add_argument('--logs', default=str(HERE / 'records'))
    args = parser.parse_args()
    token = os.environ.get('S5_BRIDGE_TOKEN', '')
    if len(token) < 16: parser.error('set S5_BRIDGE_TOKEN to a private random value of at least 16 characters')
    recorder = Recorder(args.logs)
    hub = Hub(recorder)
    camera = Camera(args.camera, recorder)
    def stop(_sig, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    try:
        with Server(('127.0.0.1', args.port), hub, camera, token, args.logs) as server:
            print('真实输入服务: http://127.0.0.1:%d/  记录: %s' % (server.server_port, recorder.folder), flush=True)
            server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        camera.stop.set()
        recorder.close()


if __name__ == '__main__': main()
