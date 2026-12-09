import os
import sys
import time

import depthai as dai

import dai2dai
from nodes import FrameStats, unpackStats

ids = sys.argv[1:] if len(sys.argv) > 2 else os.environ["DAI2DAI_DEVICES"].split(",")
seconds = float(os.environ.get("APP_SECONDS", "15"))
waitForSecond = os.environ.get("APP_WAIT_SECOND") == "1"

with dai2dai.Pipeline(False) as p:
    a = p.addDevice(ids[0])
    b = p.addDevice(ids[1], wait=waitForSecond)
    cam = p.create(dai.node.Camera, a).build(dai.CameraBoardSocket.CAM_A)
    frames = cam.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=15)
    stats = p.create(FrameStats, b).build(frames)
    qStats = stats.out.createOutputQueue()
    qFrames = frames.createOutputQueue(4, False)
    t0 = time.time()
    p.start()
    print("STARTED in %.2f s" % (time.time() - t0), flush=True)
    n = frames_ = 0
    last = None
    t1 = tick = time.time()
    try:
        while p.isRunning() and time.time() - t1 < seconds:
            last = unpackStats(qStats.get())
            if n == 0:
                print("first result %.2f s after start() was called" % (time.time() - t0), flush=True)
            n += 1
            while qFrames.has():
                f = qFrames.get()
                frames_ += 1
            if time.time() - tick >= 3:
                tick = time.time()
                print("t=%4.1fs stats %d, frames %d, last mean %.1f seq %d computed on %s"
                      % (tick - t1, n, frames_, last[0], last[1], last[3]), flush=True)
    except Exception as e:
        print("queue ended: %s" % e, flush=True)
    elapsed = max(time.time() - t1, 1e-3)
    print("RESULT stats=%d (%.1f/s) frames=%d (%.1f/s) frame=%dx%d last=%s running=%s reason=%s"
          % (n, n / elapsed, frames_, frames_ / elapsed, f.getWidth() if frames_ else 0, f.getHeight() if frames_ else 0,
             last, p.isRunning(), p.stopReason()), flush=True)
