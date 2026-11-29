"""Use child processes so a GIL deadlock fails with a timeout, not a hung suite."""
import subprocess
import sys
import textwrap

import pytest

PREAMBLE = '''
import threading
import time

import depthai as dai

override_entered = threading.Event()


class PyFrame(dai.ImgFrame):
    def getVisualizationMessage(self):
        override_entered.set()
        time.sleep(0.2)  # Gives the GIL to the main thread, so it drops the RemoteConnection while this override runs
        return super().getVisualizationMessage()


class Callback:
    def __call__(self, message):
        pass

    def __del__(self):
        sys.stdout.write("callback freed")


visualizer = dai.RemoteConnection()
queue = visualizer.addTopic("Test")
'''


def run_child(body):
    result = subprocess.run([sys.executable, "-c", "import sys\n" + PREAMBLE + textwrap.dedent(body)], capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout


def test_remote_connection_drops_topic_with_queued_message():
    run_child('''
    queue.send(dai.ImgFrame())
    visualizer = None
    queue = None
    ''')


def test_remote_connection_drops_topic_while_python_override_runs():
    run_child('''
    queue.send(PyFrame())
    assert override_entered.wait(5)
    visualizer = None
    queue = None
    ''')


def test_remote_connection_frees_python_queue_callback():
    stdout = run_child('''
    queue.addCallback(Callback())
    queue = None
    visualizer = None
    ''')
    assert "callback freed" in stdout
