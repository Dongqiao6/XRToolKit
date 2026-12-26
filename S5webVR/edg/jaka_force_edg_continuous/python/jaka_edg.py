"""Local admittance client. Only C++ owns the SDK and the 8 ms clock."""
import math
import os
import re
import selectors
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, Optional, Tuple

_ROOT = Path(__file__).resolve().parents[1]
_ENV = {"HOME": "/home/admin", "LC_ALL": "C", "PATH": "/usr/bin:/bin"}
_SIDES = ("left", "right")
_CHANNEL = socket.SOCK_SEQPACKET if sys.platform.startswith("linux") else socket.SOCK_STREAM
_CONTROL = struct.Struct("=qq")
_FEEDBACK = struct.Struct("=qq24dq")
_Vec = Tuple[float, ...]


def _now():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


class ProtocolError(RuntimeError):
    """A worker failed or the feedback stream could not be trusted."""


@dataclass(frozen=True)
class Tuning:
    mass_kg: float = 41.
    damping_Nsm: float = 1640.
    deadband_N: float = 2.
    speed_mm_s: float = 3.

    def __post_init__(self):
        for name, lo, hi in (("mass_kg", 41, 100), ("damping_Nsm", 1640, 4000),
                             ("deadband_N", 2, 6), ("speed_mm_s", .1, 3)):
            value = getattr(self, name)
            if type(value) not in (int, float) or not lo <= value <= hi:
                raise ValueError(f"{name} must be in [{lo}, {hi}]")

    def wire(self):
        return ",".join(format(v, ".17g") for v in
                        (self.mass_kg, self.damping_Nsm, self.deadband_N,
                         self.speed_mm_s))


@dataclass(frozen=True)
class Plan:
    arm: str
    axes: str = "xyz"
    left: Tuning = field(default_factory=Tuning)
    right: Tuning = field(default_factory=Tuning)

    def __post_init__(self):
        if self.arm not in ("left", "right", "both") or self.axes not in ("xyz", "z", "hold"):
            raise ValueError("expected left/right/both and xyz/z/hold")
        if type(self.left) is not Tuning or type(self.right) is not Tuning:
            raise TypeError("each arm requires Tuning")

    @property
    def sides(self):
        return _SIDES if self.arm == "both" else (self.arm,)


def plan(arm="both", *, axes="xyz", left=None, right=None):
    return Plan(arm, axes, Tuning() if left is None else left, Tuning() if right is None else right)


@dataclass(frozen=True)
class Feedback:
    side: str
    slot: int
    mono_ns: int
    q: _Vec
    ft: _Vec
    force_N: _Vec
    offset_mm: _Vec
    measured_mm: _Vec
    speed_mm_s: _Vec
    arrival_ns: int
    holding: bool

    @property
    def age_us(self):
        return (self.arrival_ns - self.mono_ns) / 1000


@dataclass
class Stream:
    frames: int = 0
    skipped: int = 0
    last: Optional[Feedback] = None

    def accept(self, side, packet):
        slot, stamp, *x, holding = _FEEDBACK.unpack(packet)
        arrival = _now()
        if slot < 0 or not 0 < stamp <= arrival or not all(map(math.isfinite, x)):
            raise ProtocolError("invalid feedback")
        if holding not in (0, 1) or (holding and any(x[21:])):
            raise ProtocolError("inconsistent hold status")
        if self.last and (slot <= self.last.slot or stamp <= self.last.mono_ns):
            raise ProtocolError("duplicate or reordered feedback")
        self.skipped += slot - (self.last.slot + 1 if self.last else 0)
        self.frames += 1
        self.last = Feedback(side, slot, stamp, tuple(x[:6]), tuple(x[6:12]), tuple(x[12:15]),
                             tuple(x[15:18]), tuple(x[18:21]), tuple(x[21:]), arrival, bool(holding))
        return self.last


@dataclass
class Result:
    mode: str
    ticket: Optional[str]
    streams: Dict[str, Stream]
    directory: Optional[Path]


@contextmanager
def _manual_interrupt():
    # A flag avoids reentrant locks in a signal handler. Restore application state.
    state = [False]
    main = threading.current_thread() is threading.main_thread()
    if main:
        previous = signal.getsignal(signal.SIGINT)
        def stop(signum, frame):
            state[0] = True
        signal.signal(signal.SIGINT, stop)
    try:
        yield state
    finally:
        if main:
            signal.signal(signal.SIGINT, previous)


def _command(p, mode, key, fds):
    if mode not in ("observe", "execute", "simulate"):
        raise ValueError("expected observe/execute/simulate")
    if not isinstance(key, str) or not re.fullmatch(r"[1-9][0-9]{5,18}", key):
        raise ValueError("invalid observation ID")
    return ["./build/" + mode, p.arm, p.axes, key,
            *(str(fds.get(s, -1)) for s in _SIDES),
            *(getattr(p, s).wire() if s in p.sides else "-" for s in _SIDES)]


def _control(sock, stop):
    msg = _CONTROL.pack(int(stop), _now())
    if sock.send(msg) != len(msg):
        raise ProtocolError("short control write")


def _pump(child, channels, streams, stopped, callback):
    buffers = {k: bytearray() for k in channels}
    with selectors.DefaultSelector() as selector:
        for side, sock in channels.items():
            sock.setblocking(False)
            selector.register(sock, selectors.EVENT_READ, side)
        next_beat = 0.
        stopping = False
        while selector.get_map():
            now = time.monotonic()
            request = stopped()
            if (request and not stopping) or now >= next_beat:
                stopping |= request
                for item in list(selector.get_map().values()):
                    try:
                        _control(item.fileobj, stopping)
                    except (BrokenPipeError, ConnectionResetError):
                        # Process status and the residual receive buffer are checked below.
                        pass
                next_beat = now + .1
            for item, _ in selector.select(.02):
                side, sock = item.data, item.fileobj
                try:
                    raw = sock.recv(_FEEDBACK.size)
                except BlockingIOError:
                    continue
                except ConnectionResetError:
                    raw = b""
                if not raw:
                    selector.unregister(sock)
                    if buffers[side]:
                        raise ProtocolError("truncated feedback")
                    continue
                buf = buffers[side]
                buf.extend(raw)
                if len(buf) >= _FEEDBACK.size:
                    feedback = streams[side].accept(side, buf[:_FEEDBACK.size])
                    del buf[:_FEEDBACK.size]
                    if callback is not None and not stopping:
                        callback(feedback)
            if child.poll() not in (None, 0):
                raise ProtocolError(f"C++ exited with status {child.returncode}")


def run(p: Plan, ticket: Optional[str] = None, *, mode: str = "observe",
        on_feedback: Optional[Callable[[Feedback], None]] = None,
        stop_event: Optional[threading.Event] = None) -> Result:
    """Run until Ctrl+C or stop_event.set(). Callbacks must return promptly.

    No timeout on total runtime. A blocked or disconnected supervisor causes
    a C++ fault. An observation ticket is consumed only by a matching execute.
    """
    if type(p) is not Plan:
        raise TypeError("expected plan(...)")
    if mode != "execute" and ticket is not None:
        raise ValueError("only execute takes a ticket")
    if on_feedback is not None and not callable(on_feedback):
        raise TypeError("expected a callable on_feedback")
    if stop_event is None:
        stop_event = threading.Event()
    if stop_event.is_set():
        raise ValueError("stop was already requested")
    key = ticket if mode == "execute" else str(time.time_ns())
    _command(p, mode, key, {})
    if mode == "execute" and not (os.isatty(0) and os.isatty(1)):
        raise RuntimeError("real servo requires a local interactive terminal")
    directory = None if mode == "simulate" else _ROOT / "data" / key
    if mode == "execute":
        directory = directory / "run"
    streams = {side: Stream() for side in p.sides}
    with _manual_interrupt() as flag, ExitStack() as stack:
        channels, peers = {}, {}
        for side in p.sides:
            parent, endpoint = socket.socketpair(socket.AF_UNIX, _CHANNEL)
            channels[side] = stack.enter_context(parent)
            peers[side] = stack.enter_context(endpoint)
            _control(parent, False)
        fds = {s: sock.fileno() for s, sock in peers.items()}
        child = subprocess.Popen(_command(p, mode, key, fds), cwd=_ROOT,
                                 env=_ENV, pass_fds=tuple(fds.values()))
        for endpoint in peers.values():
            endpoint.close()
        try:
            _pump(child, channels, streams, lambda: flag[0] or stop_event.is_set(), on_feedback)
            rc = child.wait()
            if rc:
                raise ProtocolError(f"C++ exited with status {rc}")
        finally:
            # Closing the local links faults the C++ workers if the app raised.
            for sock in channels.values():
                sock.close()
            if child.poll() is None:
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired as exc:
                    raise ProtocolError("C++ teardown unconfirmed, verify cabinet stop") from exc
    if mode == "observe" and not (directory / "review.txt").is_file():
        raise ProtocolError("incomplete observation")
    return Result(mode, None if mode == "simulate" else key, streams, directory)


def review(p: Plan, **kwargs) -> str:
    """Read-only EDG observation until manually stopped. Return the observation ID."""
    return run(p, mode="observe", **kwargs).ticket
