import socket
import tempfile
import threading
import time
import unittest
from contextlib import ExitStack
from pathlib import Path

from robot_ws.supervisor import (
    HEALTH_NS, PACKET, START_NS, PairState, acquire_locks, supervise,
)


class CoordinatorTest(unittest.TestCase):
    def test_qualification_and_loss(self):
        start = 1_000_000_000
        match = PairState(start, motion=True)

        def send(side, kind, delta):
            stamp = start + delta
            match.receive(side, PACKET.pack(kind, stamp), stamp)

        send('left', b'Q', 1)
        self.assertIsNone(match.next(start + 1))
        send('right', b'Q', 2)
        self.assertEqual(match.next(start + 2), b'A')
        send('left', b'H', 3)
        send('right', b'R', 3)
        self.assertEqual(match.next(start + 3), b'B')
        send('right', b'H', 4)
        self.assertEqual(match.next(start + 4), b'P')
        send('left', b'R', 5)
        self.assertEqual(match.next(start + 5), b'B')
        with self.assertRaisesRegex(RuntimeError, 'health lost'):
            send('right', b'W', 6)

    def test_hold_only_and_stale_arm(self):
        start = 1_000_000_000
        match = PairState(start, motion=False)
        for side in ('left', 'right'):
            match.receive(side, PACKET.pack(b'Q', start), start)
        self.assertEqual(match.next(start), b'A')
        for side in ('left', 'right'):
            match.receive(side, PACKET.pack(b'H', start + 1), start + 1)
        self.assertEqual(match.next(start + 1), b'B')
        with self.assertRaisesRegex(RuntimeError, 'stopped reporting'):
            match.next(start + 1 + HEALTH_NS)

    def test_stale_packets_never_grant_qualification(self):
        start = 1_000_000_000
        match = PairState(start, motion=True)
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            match.receive('left', PACKET.pack(b'Q', start), start + HEALTH_NS)
        with self.assertRaisesRegex(RuntimeError, 'qualify in time'):
            match.next(start + START_NS)

    def test_conflict_releases_previously_acquired_locks(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            first, second = directory / 'data', directory / 'active.lock'
            first.mkdir()
            second.touch()
            with ExitStack() as busy:
                acquire_locks(busy, (second,))
                with self.assertRaisesRegex(RuntimeError, 'another controller'):
                    with ExitStack() as attempted:
                        acquire_locks(attempted, (first, second))
                with ExitStack() as available:
                    acquire_locks(available, (first,))

    def test_socket_disconnect_revokes_pair(self):
        with ExitStack() as resources:
            server = {}
            worker = {}
            for side in ('left', 'right'):
                parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                server[side] = resources.enter_context(parent)
                worker[side] = resources.enter_context(child)
                parent.setblocking(False)
                child.settimeout(1)

            stopped = threading.Event()
            faults = []

            def run():
                try:
                    supervise(server, {}, True, stopped.is_set)
                except RuntimeError as exc:
                    faults.append(str(exc))
                finally:
                    for channel in server.values():
                        channel.close()

            thread = threading.Thread(target=run)
            thread.start()

            def report(side, kind):
                worker[side].send(PACKET.pack(kind, time.monotonic_ns()))

            def expect(channel, wanted):
                deadline = time.monotonic() + .5
                while time.monotonic() < deadline:
                    payload = channel.recv(PACKET.size)
                    if not payload or PACKET.unpack(payload)[0] == wanted:
                        return bool(payload)
                self.fail(f'pair supervisor did not issue {wanted!r}')

            try:
                for side in worker:
                    report(side, b'Q')
                for channel in worker.values():
                    self.assertTrue(expect(channel, b'A'))
                for side in worker:
                    report(side, b'H')
                for channel in worker.values():
                    self.assertTrue(expect(channel, b'P'))
                worker['right'].close()
                self.assertFalse(expect(worker['left'], b'S'))
                self.assertTrue(any('right:' in fault for fault in faults), faults)
            finally:
                stopped.set()
                thread.join(timeout=2)
                self.assertFalse(thread.is_alive())


if __name__ == '__main__':
    unittest.main()
