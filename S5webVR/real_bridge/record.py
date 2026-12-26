"""Bounded non-blocking command/feedback journal. Overflow latches a fault."""
import json
import os
import queue
import threading
import time
from pathlib import Path

class Journal:
    def __init__(self, directory):
        path = Path(directory); path.mkdir(mode=0o700, parents=True, exist_ok=True)
        fd = os.open(path / ('bridge-%d.jsonl' % time.time_ns()), os.O_WRONLY|os.O_CREAT|os.O_EXCL, 0o600)
        self.file = os.fdopen(fd, 'w', encoding='utf-8')
        self.queue = queue.Queue(maxsize=4096)
        self.fault = threading.Event()
        self.thread = threading.Thread(target=self._write, daemon=True); self.thread.start()

    def put(self, kind, data):
        if self.fault.is_set(): return False
        try:
            row = json.dumps({'kind':kind, 'monotonic':time.monotonic(), 'wall_time':time.time(), 'data':data}, allow_nan=False, separators=(',',':'))
            self.queue.put_nowait(row)
            return True
        except (queue.Full, TypeError, ValueError):
            self.fault.set(); return False

    def _write(self):
        try:
            while True:
                row = self.queue.get()
                if row is None: break
                self.file.write(row+'\n'); self.file.flush()
        except OSError:
            self.fault.set()
        finally:
            self.file.close()

    def close(self):
        try: self.queue.put(None, timeout=1)
        except queue.Full: self.fault.set()
        self.thread.join(timeout=3)
