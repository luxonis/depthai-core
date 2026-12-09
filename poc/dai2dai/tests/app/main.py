import os
import time

import dai2dai
from nodes import FrameStats, Source, unpackStats

mode = os.environ.get("APP_MODE", "launched")
seconds = float(os.environ.get("APP_SECONDS", "4"))
ids = os.environ["APP_DEVICES"].split(",")

if mode == "group":
    p = dai2dai.Pipeline(devices=ids)
    a, b = p.getDevices()[:2]
else:
    p = dai2dai.Pipeline(False)
    a = p.addDevice(ids[0])
    b = p.addDevice(ids[1], wait=(mode == "wait"))

with p:
    src = p.create(Source, a)
    src.fps = 30
    stats = p.create(FrameStats, b).build(src.out)
    qStats = stats.out.createOutputQueue()
    qFrames = src.out.createOutputQueue(4, False)
    t0 = time.time()
    p.start()
    if p.isMaster():
        print("STARTED in %.2f s" % (time.time() - t0), flush=True)
        n = frames = 0
        last = None
        t1 = time.time()
        try:
            while p.isRunning() and time.time() - t1 < seconds:
                last = unpackStats(qStats.get())
                n += 1
                while qFrames.has():
                    qFrames.get()
                    frames += 1
        except Exception as e:
            print("queue ended: %s" % e, flush=True)
        print("RESULT stats=%d (%.1f/s) frames=%d last=%s running=%s reason=%s"
              % (n, n / max(time.time() - t1, 1e-3), frames, last, p.isRunning(), p.stopReason()), flush=True)
