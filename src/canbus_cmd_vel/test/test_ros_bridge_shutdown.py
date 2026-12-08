"""Signals must not interrupt the final neutral attempt; CAN stays fake."""
import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest


@pytest.mark.parametrize('first_signal', [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_repeated_signals_finish_neutral_cleanup(first_signal):
    program = r'''
from collections import deque
import os
import signal
import threading
import time
import can
from canbus_cmd_vel import canbus_cmd_vel_node as module
from canbus_cmd_vel.manual_control import encode, STATUS_ID

class FakeBus:
    def __init__(self):
        self.rx = deque()
        self.sent = []
    def send(self, frame, timeout):
        self.sent.append(bytes(frame.data))
        self.rx.append(can.Message(arbitration_id=STATUS_ID, is_extended_id=True,
            data=bytes(frame.data[:4]) + bytes((0, 0, 0, 1))))
    def recv(self, timeout):
        return self.rx.popleft() if self.rx else None
    def shutdown(self):
        assert len(self.sent) >= 2
        assert all(payload == encode() for payload in self.sent)
        print('FAKE_CAN_NEUTRAL_CLEANUP_COMPLETE', flush=True)

bus = FakeBus()
module.can.Bus = lambda **kwargs: bus
module.CanBusCmdVel.check_interface = lambda _: True
normal_close = module.CanBusCmdVel.close_can
def repeated_signal_during_cleanup(self):
    # Reproduce terminal SIGINT plus launch forwarding SIGINT to its child.
    os.kill(os.getpid(), signal.SIGINT)
    return normal_close(self)
module.CanBusCmdVel.close_can = repeated_signal_during_cleanup
normal_constructor = module.CanBusCmdVel
class ReadyBridge(normal_constructor):
    def __init__(self):
        super().__init__()
        threading.Timer(.2, lambda: os.kill(os.getpid(), FIRST_SIGNAL)).start()
module.CanBusCmdVel = ReadyBridge
module.main()
'''
    env = dict(os.environ, ROS_DOMAIN_ID='225', ROS_LOCALHOST_ONLY='1')
    # Include the source package when invoked without an installed overlay.
    source = str(Path(__file__).resolve().parents[1])
    env['PYTHONPATH'] = source + os.pathsep + env.get('PYTHONPATH', '')
    completed = subprocess.run(
        [sys.executable, '-c', 'FIRST_SIGNAL = %d\n' % first_signal + program],
        capture_output=True, text=True, env=env, timeout=12)
    assert completed.returncode == 0, completed.stdout + completed.stderr
    assert 'FAKE_CAN_NEUTRAL_CLEANUP_COMPLETE' in completed.stdout
    assert 'Traceback' not in completed.stderr
