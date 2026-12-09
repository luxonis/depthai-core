import ctypes
import os
import platform
import socket

import depthai as dai
import humanize
import msgpack
import numpy as np

APP_DIR = os.path.dirname(os.path.abspath(__file__))
LABEL = "v1"


def localAddress():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def extraPackages():
    found = {}
    for name in ("tabulate",):
        try:
            found[name] = __import__(name).__version__
        except ImportError:
            pass
    return found


def packed(obj, seq):
    msg = dai.Buffer()
    msg.setData(np.frombuffer(msgpack.packb(obj), dtype=np.uint8))
    msg.setSequenceNum(seq)
    return msg


class CppFrameStats(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.input = self.createInput()
        self.input.setBlocking(False)
        self.input.setMaxSize(4)
        self.out = self.createOutput()

    def build(self, frames):
        frames.link(self.input)
        return self

    def run(self):
        lib = ctypes.CDLL(os.path.join(APP_DIR, "lib", platform.machine(), "libframestats.so"))
        lib.dai2dai_frame_stats.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t,
                                            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_uint32)]
        lib.dai2dai_stats_version.restype = ctypes.c_int
        version = lib.dai2dai_stats_version()
        where = localAddress()
        while self.isRunning():
            try:
                frame = self.input.get()
            except Exception:
                break
            luma = np.ascontiguousarray(np.asarray(frame.getData())[: frame.getWidth() * frame.getHeight()])
            mean = ctypes.c_double()
            histogram = (ctypes.c_uint32 * 16)()
            lib.dai2dai_frame_stats(luma.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)), luma.size, ctypes.byref(mean), histogram)
            self.out.send(packed({"mean": round(mean.value, 1), "hist": list(histogram)[:4], "where": where,
                                  "cpp": version, "seq": frame.getSequenceNum()}, frame.getSequenceNum()))


class LibStats(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.input = self.createInput()
        self.input.setBlocking(False)
        self.input.setMaxSize(4)
        self.out = self.createOutput()

    def build(self, frames):
        frames.link(self.input)
        return self

    def run(self):
        where = localAddress()
        total = 0
        while self.isRunning():
            try:
                frame = self.input.get()
            except Exception:
                break
            total += len(frame.getData())
            self.out.send(packed({"label": LABEL, "where": where, "seen": humanize.naturalsize(total),
                                  "msgpack": ".".join(map(str, msgpack.version)), "extra": extraPackages(),
                                  "humanizeFrom": os.path.dirname(os.path.dirname(humanize.__file__))}, frame.getSequenceNum()))
