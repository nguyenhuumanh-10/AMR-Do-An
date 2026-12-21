#!/usr/bin/env python3
"""Supervise a complete ROS 2 AMR session on Linux; with one automatic mission START per invocation.

Only this session's process group is terminated. No global pkill, no reboot,
no device power-cycle, no reuse of the previous session's map or task state.
"""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time


class SessionSupervisor:
    def __init__(self, command, restart_delay=3.0):
        self.command = list(command)
        self.restart_delay = max(0.5, float(restart_delay))
        self.stop_requested = False
        self.child = None

    @staticmethod
    def log(message):
        print('[AMR_SUPERVISOR] ' + message, flush=True)

    def request_stop(self, *_args):
        self.stop_requested = True

    @staticmethod
    def live_group(pgid):
        # Linux /proc: ignore already-dead zombies; don't restart while a
        # previous ROS process in the owned group can still execute.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                stat = (entry / 'stat').read_text()
                fields = stat[stat.rfind(')') + 2:].split()
                if int(fields[2]) == pgid and fields[0] not in ('Z', 'X'):
                    return True
            except (OSError, ValueError, IndexError):
                continue
        return False

    @staticmethod
    def group_signal(pgid, sig):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            pass

    def wait_group(self, proc, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            proc.poll()
            if not self.live_group(proc.pid):
                return True
            time.sleep(.10)
        proc.poll()
        return not self.live_group(proc.pid)

    def cleanup(self, proc):
        # Let ROS launch stop its own children first, when it is still alive.
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                pass
        # Handle a killed/aborted launch leader and any remaining children.
        for sig, seconds in ((signal.SIGINT, 3.0), (signal.SIGTERM, 3.0),
                             (signal.SIGKILL, 2.0)):
            if not self.live_group(proc.pid):
                break
            self.group_signal(proc.pid, sig)
            if self.wait_group(proc, seconds):
                break
        if proc.poll() is None or self.live_group(proc.pid):
            self.log('SESSION_CLEANUP_FAILED: refusing to create duplicate nodes')
            return False
        self.log('SESSION_STOPPED: previous process group is gone')
        return True

    def run(self):
        attempt = 0
        try:
            while not self.stop_requested:
                attempt += 1
                self.log(f'SESSION_START #{attempt}: all eight launches')
                try:
                    self.child = subprocess.Popen(self.command, start_new_session=True)
                except OSError as exc:
                    self.log(f'SESSION_START_ERROR: {exc}')
                    self.child = None
                if self.child is not None:
                    while not self.stop_requested and self.child.poll() is None:
                        time.sleep(.20)
                    if not self.stop_requested:
                        self.log(f'SESSION_EXIT: returncode={self.child.poll()}')
                    if not self.cleanup(self.child):
                        return 2
                    self.child = None
                if self.stop_requested:
                    break
                self.log(f'FULL_RESTART in {self.restart_delay:.1f}s; automatic START is not repeated after a request')
                deadline = time.monotonic() + self.restart_delay
                while not self.stop_requested and time.monotonic() < deadline:
                    time.sleep(.10)
            self.log('MANUAL_STOP: automatic restart disabled')
            return 0
        finally:
            if self.child is not None:
                self.cleanup(self.child)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--restart-delay', type=float, default=3.0)
    parser.add_argument('--auto-start', choices=('true', 'false'), default='true')
    parser.add_argument('--app-supervision', choices=('true', 'false'), default='false')
    parser.add_argument('--app-wait-timeout', type=float, default=120.0)
    args = parser.parse_args()
    if args.app_supervision == 'true' and args.auto_start == 'false':
        parser.error('--app-supervision requires --auto-start true')
    if args.app_supervision == 'true' and not 0 < args.app_wait_timeout <= 600:
        parser.error('--app-wait-timeout must be in (0, 600] seconds')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    lock_dir = Path.home() / '.ros'
    lock_dir.mkdir(parents=True, exist_ok=True)
    with (lock_dir / 'amr_session_supervisor.lock').open('a') as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            SessionSupervisor.log('Already running: stop the existing supervisor first')
            return 2
        supervisor = SessionSupervisor(
            ['ros2', 'launch', 'amr_bringup', 'amr_system_ordered.launch.py'],
            args.restart_delay)
        signal.signal(signal.SIGINT, supervisor.request_stop)
        signal.signal(signal.SIGTERM, supervisor.request_stop)
        if args.app_supervision == 'true':
            from amr_app_control import AppControl

            return AppControl(supervisor, args.app_wait_timeout).run()
        # The private latch survives child launch restarts, not a new operator
        # invocation. Claim it BEFORE calling START so a lost service reply or
        # a mid-mission crash cannot trigger a second physical mission.
        os.environ.pop('AMR_AUTO_START_LATCH', None)
        with tempfile.TemporaryDirectory(prefix='amr-autostart-') as directory:
            if args.auto_start == 'true':
                os.environ['AMR_AUTO_START_LATCH'] = str(Path(directory) / 'start.claim')
            try:
                return supervisor.run()
            finally:
                os.environ.pop('AMR_AUTO_START_LATCH', None)


if __name__ == '__main__':
    raise SystemExit(main())
