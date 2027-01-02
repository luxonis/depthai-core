import subprocess
import sys

import pytest

PIPELINE = """
import sys
import threading
import depthai as dai

seen = []

def hook(frame, event, arg):
    if event == "call" and frame.f_code.co_name in ("run", "process"):
        ident = threading.get_ident()
        registered = any(t.ident == ident for t in threading.enumerate())
        seen.append((frame.f_code.co_name, ident != threading.main_thread().ident, registered))
    return None

install = getattr(threading, sys.argv[1])
if sys.argv[2] != "late":
    install(hook)

class Source(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.out = self.createOutput()

    def run(self):
        for _ in range(3):
            self.out.send(dai.Buffer())

class Sink(dai.node.HostNode):
    def __init__(self):
        super().__init__()
        self.count = 0

    def build(self, out):
        self.link_args(out)
        return self

    def process(self, buffer):
        self.count += 1
        if self.count == 1 and sys.argv[2] == "late":
            install(hook)
        if self.count == 3:
            self.stopPipeline()

with dai.Pipeline(False) as pipeline:
    source = pipeline.create(Source)
    sink = pipeline.create(Sink).build(source.out)
    if sys.argv[2] == "tasks":
        sink.sendProcessingToPipeline(True)
        pipeline.run()
    else:
        pipeline.start()
        pipeline.wait()

print(sorted(seen))
"""


RUNNING_PIPELINE_FREED = """
import sys
import threading
import time
import depthai as dai

if sys.argv[1] == "settrace":
    threading.settrace(lambda frame, event, arg: None)

flowing = threading.Event()

class Source(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.out = self.createOutput()

    def run(self):
        while self.isRunning():
            self.out.send(dai.Buffer())
            time.sleep(0.001)

class Sink(dai.node.HostNode):
    def build(self, out):
        self.link_args(out)
        return self

    def process(self, buffer):
        flowing.set()

pipeline = dai.Pipeline(False)
source = pipeline.create(Source)
sink = pipeline.create(Sink).build(source.out)
pipeline.start()
assert flowing.wait(10)
if sys.argv[2] == "del":
    del pipeline
elif sys.argv[2] == "waiter":
    threading.Thread(target=pipeline.wait, daemon=True).start()
    time.sleep(0.2)
print("done")
"""


def run_pipeline(install, processing):
    result = subprocess.run([sys.executable, "-c", PIPELINE, install, processing],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    return result.stdout.strip().splitlines()[-1]


@pytest.mark.parametrize("install", ["settrace", "setprofile"])
def test_host_node_threads_get_threading_hooks(install):
    assert run_pipeline(install, "node") == str([("process", True, True)] * 3 + [("run", True, True)])


def test_host_node_thread_gets_hooks_set_after_the_first_message():
    assert run_pipeline("settrace", "late") == str([("process", True, True)] * 2)


def test_pipeline_task_thread_gets_no_hooks_installed():
    assert run_pipeline("settrace", "tasks") == str([("run", True, True)])


@pytest.mark.parametrize("install", ["none", "settrace"])
@pytest.mark.parametrize("end", ["del", "exit", "waiter"])
def test_running_pipeline_freed_without_stop_ends_cleanly(install, end):
    result = subprocess.run([sys.executable, "-c", RUNNING_PIPELINE_FREED, install, end],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip().splitlines()[-1] == "done"


RESTART_WITHOUT_WAIT = """
import time
import depthai as dai

class Source(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.out = self.createOutput()

    def run(self):
        while self.isRunning():
            try:
                self.out.send(dai.Buffer())
            except Exception:
                break
            time.sleep(0.001)

class Sink(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.inp = self.createInput()
        self.inp.setBlocking(True)

    def run(self):
        while self.isRunning():
            try:
                self.inp.get()
            except Exception:
                break
            time.sleep(0.3)

pipeline = dai.Pipeline(False)
source = pipeline.create(Source)
sink = pipeline.create(Sink)
source.out.link(sink.inp)
pipeline.start()
time.sleep(0.5)
pipeline.stop()
pipeline.start()  # No wait() before: start() joins the threads of the first run, and they need the GIL to end
pipeline.stop()
pipeline.wait()
print("done")
"""


def test_restart_without_wait_joins_python_node_threads():
    result = subprocess.run([sys.executable, "-c", RESTART_WITHOUT_WAIT], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip().splitlines()[-1] == "done"
