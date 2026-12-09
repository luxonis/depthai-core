import os
import sys
import time

import depthai as dai

import dai2dai
from nodes import FrameStats, unpackStats

ids = sys.argv[1:]
waitFrom = int(os.environ.get("APP_WAIT_FROM", str(len(ids))))
seconds = float(os.environ.get("APP_SECONDS", "15"))

with dai2dai.Pipeline(False) as p:
    devices = [p.addDevice(ip, wait=(i >= waitFrom)) for i, ip in enumerate(ids)]
    queues = []
    for i, device in enumerate(devices):
        cam = p.create(dai.node.Camera, device).build(dai.CameraBoardSocket.CAM_A)
        frames = cam.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=10)
        stats = p.create(FrameStats, devices[(i + 1) % len(devices)]).build(frames)
        queues.append(stats.out.createOutputQueue(4, False))
    t0 = time.time()
    p.start()
    print("STARTED %d devices in %.2f s" % (len(devices), time.time() - t0), flush=True)
    counts = [0] * len(devices)
    last = [None] * len(devices)
    t1 = time.time()
    try:
        while p.isRunning() and time.time() - t1 < seconds:
            for i, q in enumerate(queues):
                while q.has():
                    last[i] = unpackStats(q.get())
                    counts[i] += 1
            time.sleep(0.02)
    except Exception as e:
        print("queue ended: %s" % e, flush=True)
    elapsed = max(time.time() - t1, 1e-3)
    for i in range(len(devices)):
        print("RESULT camera %s -> node on %s: %d results (%.1f/s), last mean %s"
              % (ids[i], last[i][3] if last[i] else "?", counts[i], counts[i] / elapsed,
                 "%.1f" % last[i][0] if last[i] else "-"), flush=True)
    print("RESULT running=%s reason=%s" % (p.isRunning(), p.stopReason()), flush=True)
