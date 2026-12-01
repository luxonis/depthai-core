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
