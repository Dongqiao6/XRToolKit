"""Use the real SDK-free C++ pair; never call observe or execute."""
from pathlib import Path
import socket
import sys
import subprocess
import threading
import signal
import os
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from python import jaka_edg as edg
if len(sys.argv) == 2:
    edg._ROOT=Path(sys.argv.pop()).resolve()


class TestClient(unittest.TestCase):
    def test_rejections(self):
        for kv in (dict(speed_mm_s=4),dict(speed_mm_s=float('nan')),dict(deadband_N=0),
                   dict(mass_kg=-1),dict(damping_Nsm=1),dict(mass_kg=True)):
            with self.assertRaises(ValueError):
                edg.Tuning(**kv)
        with self.assertRaises(ValueError):
            edg.plan('unknown')
        with self.assertRaises(ValueError):
            edg._command(edg.plan(), 'execute', '../123456', {})
        bad=edg._FEEDBACK.pack(0,1,*([0]*23+[float('nan')]),0)
        with self.assertRaises(edg.ProtocolError):
            edg.Stream().accept('right',bad)

        for tag in (-1,1,2):
            invalid=edg._FEEDBACK.pack(0,1,*([0]*23+[1.0]),tag)
            with self.assertRaises(edg.ProtocolError):
                edg.Stream().accept('left',invalid)
        with self.assertRaises(TypeError):
            edg.Tuning(radius_mm=4.5)

    def test_release_and_continue(self):
        done=threading.Event()
        by_side={"left": [], "right": []}
        def accept(f):
            by_side[f.side].append(f)
            if all(v and v[-1].slot>=650 for v in by_side.values()):
                done.set()
        edg.run(edg.plan(),mode="simulate",on_feedback=accept,stop_event=done)
        for trace in by_side.values():
            hold=[f for f in trace if 500<=f.slot<625]
            self.assertTrue(hold)
            self.assertGreater(abs(hold[0].offset_mm[0]),5)
            for f in hold:
                self.assertTrue(f.holding)
                self.assertEqual(f.speed_mm_s,(0.,0.,0.))
                self.assertEqual(f.offset_mm,hold[0].offset_mm)
            self.assertFalse(trace[-1].holding)
            self.assertLess(abs(trace[-1].offset_mm[0]),abs(hold[0].offset_mm[0]))

    def test_single_sides(self):
        for side in ('left','right'):
            done=threading.Event()
            def accept(f):
                if f.slot>=135:
                    done.set()
            result=edg.run(edg.plan(side),mode='simulate',on_feedback=accept,stop_event=done)
            self.assertEqual(set(result.streams),{side})
            last=result.streams[side].last
            self.assertEqual(last.side,side)
            self.assertFalse(last.holding)
            self.assertTrue(last.force_N[0]>0 if side=='left' else last.force_N[0]<0)
            self.assertTrue(last.offset_mm[2]<0)

    def test_both_stop(self):
        done=threading.Event()
        def accept(f):
            if f.side=='right' and f.slot>=155:
                done.set()
        p=edg.plan(right=edg.Tuning(speed_mm_s=.5))
        result=edg.run(p,mode='simulate',on_feedback=accept,stop_event=done)
        l,r=(result.streams[k].last for k in ('left','right'))
        self.assertEqual(l.slot,r.slot)
        self.assertTrue(l.offset_mm[0]>0>r.offset_mm[0])
        self.assertGreater(abs(l.offset_mm[0]),2*abs(r.offset_mm[0]))

    def test_callback_exception(self):
        def fail(f):
            raise ValueError('callback_failed')
        with self.assertRaisesRegex(ValueError,'callback_failed'):
            edg.run(edg.plan(),mode='simulate',on_feedback=fail)

    def test_manual_interrupt(self):
        def interrupt():
            os.kill(os.getpid(),signal.SIGINT)
        control=threading.Timer(.25,interrupt)
        control.start()
        try:
            r=edg.run(edg.plan(),mode='simulate')
            self.assertTrue(all(stream.frames>0 for stream in r.streams.values()))
        finally:
            control.cancel()
            control.join()

    def test_supervisor_and_peer(self):
        for fault in ('disconnect','timeout','bad_params'):
            a,b=socket.socketpair(socket.AF_UNIX,edg._CHANNEL)
            c,d=socket.socketpair(socket.AF_UNIX,edg._CHANNEL)
            with a,b,c,d:
                edg._control(a,False)
                edg._control(c,False)
                cmd=edg._command(edg.plan(), 'simulate', '123456',dict(left=b.fileno(),right=d.fileno()))
                if fault=='bad_params':
                    cmd[-1]='41,1640,2,30'
                with subprocess.Popen(cmd,pass_fds=(b.fileno(),d.fileno()),cwd=edg._ROOT,
                                      stderr=subprocess.PIPE) as child:
                    b.close();d.close()
                    if fault=='disconnect':
                        a.settimeout(1)
                        self.assertTrue(a.recv(edg._FEEDBACK.size))
                        a.close()
                    try:
                        _,err=child.communicate(timeout=3)
                    except subprocess.TimeoutExpired:
                        a.close();c.close()
                        child.kill()
                        child.wait(timeout=2)
                        raise
                    self.assertNotEqual(child.returncode,0)
                    if fault=='disconnect':
                        self.assertIn(b'peer_',err)
                    if fault=='timeout':
                        self.assertIn(b'heartbeat_timeout',err)
                    if fault=='bad_params':
                        self.assertIn(b'invalid_tuning',err)

if __name__=='__main__':
    unittest.main(verbosity=2)
