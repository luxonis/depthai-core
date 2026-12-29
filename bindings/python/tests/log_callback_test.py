"""Use child processes so a GIL or exit regression fails with a timeout, not a hung suite."""
import os
import subprocess
import sys
import textwrap

import pytest

NODE = '''
import threading
import time
import depthai as dai

class Node(dai.node.ThreadedHostNode):
    def run(self):
        pass
'''


def run(body):
    return subprocess.run([sys.executable, "-c", NODE + textwrap.dedent(body)],
                          capture_output=True, text=True, timeout=20)


def test_host_node_log_reaches_python_callback_until_removed():
    result = run('''
    got = []
    probe = []
    done = threading.Event()
    def callback(msg):
        if "py_log_callback_test" in msg.payload:
            got.append((msg.level, msg.nodeIdName, msg.payload))
    def probeCallback(msg):
        if "py_log_callback_test" in msg.payload:
            probe.append(msg.payload)
            if msg.payload.endswith("after remove"):
                done.set()
    callbackId = dai.addLogCallback(callback)
    probeId = dai.addLogCallback(probeCallback)
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(Node)
        node.warn("py_log_callback_test warn")
        node.error("py_log_callback_test error")
        while len(got) < 2:
            time.sleep(0.01)
        assert dai.removeLogCallback(callbackId)
        assert not dai.removeLogCallback(callbackId)
        node.warn("py_log_callback_test after remove")
        assert done.wait(5)
    assert got == [(dai.LogLevel.WARN, "ThreadedNode", "py_log_callback_test warn"),
                   (dai.LogLevel.ERR, "ThreadedNode", "py_log_callback_test error")], got
    assert dai.removeLogCallback(probeId)
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout


def test_deprecation_warning_of_a_datatype_reaches_python_callback():
    result = run('''
    got = []
    done = threading.Event()
    def callback(msg):
        if "is deprecated" in msg.payload:
            got.append((msg.level, msg.nodeIdName))
            done.set()
    dai.addLogCallback(callback)
    dai.PointCloudConfig().setTargetCoordinateSystem(dai.CameraBoardSocket.CAM_A, True)
    assert done.wait(5)
    assert got == [(dai.LogLevel.WARN, "depthai")], got
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout


def test_message_logged_just_before_exit_reaches_python_callback():
    result = run('''
    def callback(msg):
        if "is deprecated" in msg.payload:
            print("delivered before exit", flush=True)
    dai.addLogCallback(callback)
    dai.PointCloudConfig().setTargetCoordinateSystem(dai.CameraBoardSocket.CAM_A, True)
    ''')
    assert result.returncode == 0, result.stderr
    assert "delivered before exit" in result.stdout


def test_python_callback_exception_is_reported_and_logging_continues():
    result = run('''
    got = []
    def callback(msg):
        if "py_log_callback_test" not in msg.payload:
            return
        got.append(msg.payload)
        if len(got) == 1:
            raise ValueError("py_log_callback_test raised")
    dai.addLogCallback(callback)
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(Node)
        node.warn("py_log_callback_test 1")
        node.warn("py_log_callback_test 2")
        deadline = time.monotonic() + 5
        while len(got) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
    assert got == ["py_log_callback_test 1", "py_log_callback_test 2"], got
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout
    assert "ValueError: py_log_callback_test raised" in result.stderr


def test_exit_while_a_callback_runs_and_library_threads_log():
    result = run('''
    started = threading.Event()
    def callback(msg):
        started.set()
        time.sleep(0.2)
    dai.addLogCallback(callback)
    pipeline = dai.Pipeline(False)
    node = pipeline.create(Node)
    for i in range(100):
        node.warn(f"py_log_callback_test exit {i}")
    assert started.wait(5)
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout
    assert "terminate" not in result.stderr


def test_host_node_logs_faster_than_the_python_callback():
    result = run('''
    count = 0
    def callback(msg):
        global count
        count += 1
    dai.addLogCallback(callback)
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(Node)
        for i in range(20000):
            node.warn(f"py_log_callback_test burst {i}")
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout


def test_python_callback_can_remove_itself():
    result = run('''
    calls = []
    done = threading.Event()
    def callback(msg):
        if "py_log_callback_test" in msg.payload:
            calls.append(msg.payload)
            assert dai.removeLogCallback(callbackId)
    def probe(msg):
        if msg.payload == "py_log_callback_test 3":
            done.set()
    callbackId = dai.addLogCallback(callback)
    dai.addLogCallback(probe)
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(Node)
        for i in range(1, 4):
            node.warn(f"py_log_callback_test {i}")
        assert done.wait(5)
    assert calls == ["py_log_callback_test 1"], calls
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout


def test_remove_waits_for_a_running_python_call():
    result = run('''
    entered = threading.Event()
    finished = []
    def callback(msg):
        if msg.payload == "py_log_callback_test slow":
            entered.set()
            time.sleep(0.3)
            finished.append(True)
    callbackId = dai.addLogCallback(callback)
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(Node)
        node.warn("py_log_callback_test slow")
        assert entered.wait(5)
        assert dai.removeLogCallback(callbackId)
        assert finished == [True], finished
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout


@pytest.mark.skipif(not hasattr(os, "fork"), reason="needs os.fork")
def test_forked_child_gets_callbacks_and_exits():
    result = run('''
    import os, sys
    got = threading.Event()
    dai.addLogCallback(lambda msg: got.set())
    dai.PointCloudConfig().setTargetCoordinateSystem(dai.CameraBoardSocket.CAM_A, True)
    assert got.wait(5)
    pid = os.fork()
    if pid == 0:
        got.clear()
        dai.PointCloudConfig().setTargetCoordinateSystem(dai.CameraBoardSocket.CAM_A, True)
        sys.exit(0 if got.wait(5) else 3)
    _, status = os.waitpid(pid, 0)
    assert os.waitstatus_to_exitcode(status) == 0, status
    print("ok")
    ''')
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout
