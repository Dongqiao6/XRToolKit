"""Own the shared site locks and coordinate separate left/right SDK processes."""

import argparse
from contextlib import ExitStack
import fcntl
import hashlib
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
SITE = Path('/home/admin/edg_gate_test')
LOCKS = (SITE / 'data',
         SITE / 'field_20261223/live/.power.lock',
         SITE / 'field_20261223/live/left.lock',
         SITE / 'field_20261223/live/right.lock',
         SITE / 'jaka_force_edg_continuous/data')
SDK = Path('/home/admin/edg_readonly_test/third_party/sdk_v232/SDK V2.3.2/SDK V2.3.2/Linux/x86_64-aarch64-linux-gnu/Linux/c&c++')
SDK_SHA = '2c470fa2f15ca92a7fc0d84d2f6fe51cc03fbf6e2be6d07696b1eb84d749c8ac'
ARMS = {'left': ('192.168.71.37', 10011), 'right': ('192.168.71.36', 10010)}
CLIENT = '192.168.71.51'
PACKET = struct.Struct('=cQ')
PERIOD_NS = 8_000_000
HEALTH_NS = 40_000_000
START_NS = 15_000_000_000


class PairState:
    """Two prechecks, two fresh EDG health streams, one latched session."""

    def __init__(self, now, motion):
        self.deadline = now + START_NS
        self.motion = motion
        self.qualified = set()
        self.started = False
        self.last = {}
        self.healthy = set()
        self.ready = set()

    def receive(self, side, packet, now):
        if side not in ARMS or len(packet) != PACKET.size:
            raise RuntimeError(f'{side}: missing or malformed supervisor packet')
        kind, stamp = PACKET.unpack(packet)
        if not 0 < stamp <= now or now - stamp >= HEALTH_NS or stamp <= self.last.get(side, 0):
            raise RuntimeError(f'{side}: stale or unordered supervisor packet')
        self.last[side] = stamp
        if kind == b'Q' and not self.started and side not in self.qualified:
            self.qualified.add(side)
        elif self.started and kind in (b'H', b'R'):
            self.healthy.add(side)
            if kind == b'H':
                self.ready.add(side)
            else:
                self.ready.discard(side)
        elif not (self.started and kind == b'W' and side not in self.healthy):
            raise RuntimeError(f'{side}: EDG health lost or invalid startup sequence')

    def next(self, now):
        if not self.started:
            if now >= self.deadline:
                raise RuntimeError('both arms did not qualify in time')
            if len(self.qualified) == 2:
                self.started = True
                self.deadline = now + START_NS
                return b'A'
            return None
        if any(now - self.last[side] >= HEALTH_NS for side in self.healthy):
            raise RuntimeError('an EDG arm worker stopped reporting health')
        if len(self.healthy) < 2:
            if now >= self.deadline:
                raise RuntimeError('both arms did not establish EDG feedback in time')
            return b'B'
        return b'P' if self.motion and len(self.ready) == 2 else b'B'


def acquire_locks(stack, paths=LOCKS):
    opened = []
    for path in paths:
        if path.resolve(strict=True) != path:
            raise RuntimeError(f'lock path must be the original file or directory: {path}')
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
        stack.callback(os.close, fd)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'another controller holds {path}') from exc
        opened.append(fd)
    return tuple(opened)


def sdk_library():
    root = Path(os.environ.get('JAKA_EDG_SDK_ROOT', SDK))
    library = root / 'lib/libjakaAPI.so'
    if not library.is_file():
        library = root / 'aarch64-linux-gnu/shared/libjakaAPI.so'
    library = library.resolve(strict=True)
    digest = hashlib.sha256()
    with library.open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            digest.update(block)
    if digest.hexdigest() != SDK_SHA:
        raise RuntimeError(f'vendor SDK checksum does not match the handover: {library}')
    return library


def supervise(channels, workers, motion, stopping):
    state = PairState(time.monotonic_ns(), motion)
    sides = {channel: side for side, channel in channels.items()}
    next_beat = time.monotonic_ns()
    while not stopping():
        now = time.monotonic_ns()
        readable, _, _ = select.select(list(sides), [], [], max(0, next_beat - now) / 1e9)
        for channel in readable:
            for _ in range(64):
                try:
                    packet = channel.recv(PACKET.size + 1)
                except BlockingIOError:
                    break
                state.receive(sides[channel], packet, time.monotonic_ns())
        for side, worker in workers.items():
            if worker.poll() is not None:
                raise RuntimeError(f'{side} arm worker exited with code {worker.returncode}')
        now = time.monotonic_ns()
        if now < next_beat:
            continue
        next_beat = now + PERIOD_NS
        kind = state.next(now)
        if kind is None:
            continue
        packet = PACKET.pack(kind, now)
        for channel in channels.values():
            try:
                if channel.send(packet) != len(packet):
                    raise RuntimeError('incomplete pair permit')
            except BlockingIOError:
                if kind == b'A' or state.healthy:
                    raise RuntimeError('pair supervisor socket queue stalled')


def stop_workers(channels, workers, operator_stop=False):
    # A closed channel revokes both permits, including if the parent dies.
    if operator_stop:
        packet = PACKET.pack(b'S', time.monotonic_ns())
        for channel in channels.values():
            try:
                channel.send(packet)
            except OSError:
                pass
    for channel in channels.values():
        channel.close()
    for worker in workers.values():
        if worker.poll() is None:
            worker.send_signal(signal.SIGINT)
    failed = False
    deadline = time.monotonic() + 8
    for side, worker in workers.items():
        try:
            code = worker.wait(timeout=max(0, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            worker.kill()
            worker.wait()
            print(f'{side}: EDG shutdown timed out, check cabinet state at the workstation', file=sys.stderr)
            failed = True
        else:
            if code:
                print(f'{side}: driver exit code {code}, check the shutdown report', file=sys.stderr)
                failed = True
    return failed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--hold-only', action='store_true')
    mode.add_argument('--motion', action='store_true')
    args = parser.parse_args()
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    workers, channels = {}, {}
    result = 0
    try:
        if socket.gethostname() != 'helios-desktop' or os.uname().machine != 'aarch64':
            raise RuntimeError('requires the authorized JAKA host and AArch64')
        sdk_library()
        binary = HERE / 'install/jaka_driver/lib/jaka_driver/rc_ctrl_edg_node'
        if not os.access(binary, os.X_OK):
            raise RuntimeError('build robot_ws with the site SDK first')
        if not sys.stdin.isatty():
            raise RuntimeError('run in an interactive terminal at the workstation')
        phrase = 'START-S5-WEBXR-MOTION' if args.motion else 'START-S5-WEBXR-HOLD'
        prompt = (f'Confirm REAL mode, workcell clearance, independent stops, and that other JAKA '
                  f'drivers have exited. Type {phrase}: ')
        if input(prompt) != phrase or stopping:
            raise RuntimeError('startup cancelled')
        with ExitStack() as locks:
            fds = acquire_locks(locks)
            try:
                for side, (ip, port) in ARMS.items():
                    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                    parent.setblocking(False)
                    channels[side] = parent
                    env = dict(os.environ, S5_PAIR_FD=str(child.fileno()),
                               S5_PAIR_LOCK_FDS=':'.join(map(str, fds)))
                    params = {'arm_name': side, 'robot_ip': ip, 'edg_client_ip': CLIENT, 'edg_port': port,
                              'servo_max_tran_step_mm': .02, 'rotation_max_step_rad': .00025}
                    command = [str(binary), '--ros-args', '-r', f'__node:=s5_{side}']
                    for key, value in params.items():
                        command.extend(('-p', f'{key}:={value}'))
                    with child:
                        workers[side] = subprocess.Popen(command, env=env, cwd=HERE,
                                                         pass_fds=(*fds, child.fileno()), start_new_session=True)
                supervise(channels, workers, args.motion, lambda: stopping)
            except (OSError, RuntimeError) as exc:
                print(f'S5 pair stopped: {exc}', file=sys.stderr)
                result = 1
            finally:
                if stop_workers(channels, workers, operator_stop=stopping and not result):
                    result = 1
    except (OSError, EOFError, RuntimeError) as exc:
        print(f'S5 pair refused startup: {exc}', file=sys.stderr)
        result = 1
    return result


if __name__ == '__main__':
    sys.exit(main())
