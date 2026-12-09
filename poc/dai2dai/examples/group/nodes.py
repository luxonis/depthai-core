import os
import socket
import struct
import time

import depthai as dai
import numpy as np


def localAddress():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


class Source(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.out = self.createOutput()
        self.fps = 20

    def run(self):
        i = 0
        while self.isRunning():
            img = np.full((400, 640), i % 256, dtype=np.uint8)
            frame = dai.ImgFrame()
            frame.setCvFrame(img, dai.ImgFrame.Type.GRAY8)
            frame.setSequenceNum(i)
            self.out.send(frame)
            i += 1
            time.sleep(1.0 / self.fps)


class FrameStats(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.input = self.createInput()
        self.out = self.createOutput()

    def build(self, frames):
        frames.link(self.input)
        return self

    def run(self):
        where = localAddress().encode().ljust(16, b" ")
        while self.isRunning():
            try:
                frame = self.input.get()
            except Exception:
                break
            data = np.asarray(frame.getData())
            mean = float(data[: frame.getWidth() * frame.getHeight()].mean())
            msg = dai.Buffer()
            msg.setData(np.frombuffer(struct.pack("!dqi16s", mean, frame.getSequenceNum(), os.getpid(), where), dtype=np.uint8))
            msg.setSequenceNum(frame.getSequenceNum())
            msg.setTimestamp(frame.getTimestamp())
            self.out.send(msg)


def unpackStats(msg):
    mean, seq, pid, where = struct.unpack("!dqi16s", bytes(msg.getData()))
    return mean, seq, pid, where.decode().strip()


class PairFrames(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.ins = []
        self.out = self.createOutput()

    def build(self, *outputs):
        for output in outputs:
            inp = self.createInput()
            inp.setBlocking(False)
            inp.setMaxSize(2)
            output.link(inp)
            self.ins.append(inp)
        return self

    def run(self):
        while self.isRunning():
            try:
                frames = [inp.get() for inp in self.ins]
            except Exception:
                break
            means = [float(np.asarray(f.getData())[: f.getWidth() * f.getHeight()].mean()) for f in frames]
            seqs = [f.getSequenceNum() for f in frames]
            msg = dai.Buffer()
            msg.setData(np.frombuffer(struct.pack("!%dd%dq" % (len(means), len(seqs)), *means, *seqs), dtype=np.uint8))
            self.out.send(msg)
