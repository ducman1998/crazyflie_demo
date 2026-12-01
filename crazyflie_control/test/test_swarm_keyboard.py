"""Exercise real launch subprocess keyboard input using a private pseudo-terminal."""

import os
import pty
import select
import subprocess
import sys
import time

import pytest


@pytest.mark.parametrize('method,key', [
    ('wait_for_enter', b'\n'), ('wait_for_escape', b'\x1b'),
])
def test_launch_child_reads_keyboard_while_its_stdin_is_a_pipe(tmp_path, method, key):
    # No ROS node, DDS participant, service, or radio is started in this test.
    child = '''
import os
import time
from types import SimpleNamespace
from crazyflie_control.swarm_takeoff_land import SwarmTakeoffLand

class Preview:
    def __init__(self):
        self.started = time.monotonic()
        self.reported = False
        self.experiment = SimpleNamespace(directory='/tmp/keyboard-test')

    def monitor(self):
        pass

    def get_logger(self):
        return self

    def info(self, message):
        print(message, flush=True)

    def pump(self, monitor=False):
        time.sleep(0.01)
        if not self.reported and time.monotonic() - self.started > 0.15:
            print('PREVIEW_STILL_UPDATING', flush=True)
            self.reported = True

assert not os.isatty(0), 'The child should have the usual ROS launch stdin pipe'
SwarmTakeoffLand.WAIT_METHOD(Preview())
print('FLIGHT_LOGIC_STARTED', flush=True)
'''.replace('WAIT_METHOD', method)
    runner = '''
import fcntl
import sys
import termios
from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

# Give the launch process its own controlling terminal, just like a terminal
# running ros2 launch. Its child still receives the normal launch stdin pipe.
fcntl.ioctl(0, termios.TIOCSCTTY, 0)
service = LaunchService()
child = ExecuteProcess(cmd=[sys.executable, '-c', CHILD], emulate_tty=True, output='screen')
# Stand in for RViz: this peer would keep the launch open unless the mission's
# exit handler shuts down the launch after the keyboard gate finishes.
peer = ExecuteProcess(cmd=[sys.executable, '-c', 'import time; time.sleep(60)'])
service.include_launch_description(LaunchDescription([
    RegisterEventHandler(OnProcessExit(
        target_action=child, on_exit=[EmitEvent(event=Shutdown(reason='experiment closed'))])),
    peer, child,
]))
raise SystemExit(service.run())
'''.replace('CHILD', repr(child))
    script = tmp_path / 'keyboard_launch.py'
    script.write_text(runner)
    env = dict(os.environ, ROS_LOG_DIR=str(tmp_path / 'launch_logs'))
    master, slave = pty.openpty()
    process = None
    output = b''

    def read_until(token):
        nonlocal output
        deadline = time.monotonic() + 10.0
        while token not in output and time.monotonic() < deadline:
            if select.select([master], [], [], 0.1)[0]:
                try:
                    output += os.read(master, 65536)
                except OSError:
                    break
        assert token in output, output.decode(errors='replace')

    try:
        process = subprocess.Popen(
            [sys.executable, str(script)], stdin=slave, stdout=slave, stderr=slave,
            env=env, start_new_session=True)
        os.close(slave)
        slave = None
        read_until(b'PREVIEW_STILL_UPDATING')
        assert b'FLIGHT_LOGIC_STARTED' not in output
        os.write(master, key)
        read_until(b'FLIGHT_LOGIC_STARTED')
        assert process.wait(timeout=10.0) == 0
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait(timeout=5.0)
        os.close(master)
        if slave is not None:
            os.close(slave)
