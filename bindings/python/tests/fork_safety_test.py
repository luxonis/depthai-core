"""A child process started from a process that imported depthai must run a pipeline and exit cleanly.

fork() copies only the calling thread, so the child gets none of the threads depthai started in the parent. Each start
method leaves the child differently: multiprocessing workers exit through os._exit(), while a plain os.fork() child
that calls sys.exit() runs the C++ static destructors.
"""

import multiprocessing
import os
import subprocess
import sys

import pytest

CHILD_TIMEOUT_S = 20

SCRIPT = f"""
import multiprocessing
import os
import signal
import sys

import depthai as dai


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
        if self.count == 3:
            self.stopPipeline()


def run_pipeline():
    with dai.Pipeline(False) as pipeline:
        source = pipeline.create(Source)
        sink = pipeline.create(Sink).build(source.out)
        pipeline.start()
        pipeline.wait()
    assert sink.count == 3


def main(method, parent):
    if parent == "parent-runs-first":
        run_pipeline()
    if method.startswith("os.fork"):
        pid = os.fork()
        if pid == 0:
            signal.alarm({CHILD_TIMEOUT_S})
            run_pipeline()
            if method == "os.fork+sys.exit":
                sys.exit(0)
            os._exit(0)
        _, status = os.waitpid(pid, 0)
        return os.waitstatus_to_exitcode(status)
    process = multiprocessing.get_context(method).Process(target=run_pipeline)
    process.start()
    process.join({CHILD_TIMEOUT_S})
    if process.is_alive():
        process.kill()
        process.join()
        print("child hung")
        return 1
    return process.exitcode


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
"""

METHODS = ["spawn", "fork", "forkserver", "os.fork+sys.exit", "os.fork+os._exit"]


def available(method):
    if method.startswith("os.fork"):
        return hasattr(os, "fork")
    return method in multiprocessing.get_all_start_methods()


@pytest.mark.parametrize("parent", ["parent-idle", "parent-runs-first"])
@pytest.mark.parametrize("method", METHODS)
def test_child_runs_a_pipeline_and_exits(tmp_path, method, parent):
    if not available(method):
        pytest.skip(f"{method} is not available on this platform")
    script = tmp_path / "fork_parent.py"  # spawn and forkserver children import __main__ by path
    script.write_text(SCRIPT)
    result = subprocess.run(
        [sys.executable, str(script), method, parent],
        capture_output=True,
        text=True,
        timeout=CHILD_TIMEOUT_S * 3,
    )
    assert result.returncode == 0, result.stdout + result.stderr
