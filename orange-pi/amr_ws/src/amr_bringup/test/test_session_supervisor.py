"""Offline tests of process-group lifecycle (Linux, no ROS required)."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

spec = importlib.util.spec_from_file_location('supervisor', Path(__file__).parents[1] / 'scripts' / 'amr_session_supervisor.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
SessionSupervisor = module.SessionSupervisor


class TestSupervisor(unittest.TestCase):
    def wait_for(self, predicate, timeout=8):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if predicate():
                return
            time.sleep(.05)
        self.fail('timed out waiting for test process')

    def test_restart_after_clean_or_failed_exit(self):
        for code in (0, 7):
            with self.subTest(returncode=code), tempfile.TemporaryDirectory() as tmp:
                marker = Path(tmp) / 'runs'
                script = '''import pathlib,sys,time
p=pathlib.Path(sys.argv[1]); n=int(p.read_text())+1 if p.exists() else 1
p.write_text(str(n))
if n==1: sys.exit(int(sys.argv[2]))
while True: time.sleep(1)
'''
                sup = SessionSupervisor([sys.executable, '-c', script, str(marker), str(code)], .5)
                results = []
                t = threading.Thread(target=lambda: results.append(sup.run()), daemon=True)
                t.start()
                try:
                    self.wait_for(lambda: marker.exists() and marker.read_text() == '2')
                finally:
                    sup.request_stop()
                    t.join(15)
                self.assertFalse(t.is_alive())
                self.assertEqual(results, [0])
                self.assertEqual(marker.read_text(), '2')
                self.assertIsNone(sup.child)

    def test_stop_during_restart_delay(self):
        sup = SessionSupervisor([sys.executable, '-c', 'pass'], 3)
        results=[]
        t=threading.Thread(target=lambda: results.append(sup.run()),daemon=True)
        t.start()
        try:
            self.wait_for(lambda: sup.child is not None)
            self.wait_for(lambda: sup.child is None)
        finally:
            sup.request_stop()
            t.join(5)
        self.assertFalse(t.is_alive())
        self.assertEqual(results,[0])

    def test_cleanup_orphaned_group(self):
        import subprocess
        proc=subprocess.Popen([sys.executable, '-c',
            'import subprocess,sys; subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"]); sys.exit(9)'], start_new_session=True)
        proc.wait(timeout=5)
        sup=SessionSupervisor([], .5)
        self.assertTrue(sup.live_group(proc.pid))
        self.assertTrue(sup.cleanup(proc))
        self.assertFalse(sup.live_group(proc.pid))


if __name__ == '__main__':
    unittest.main()
