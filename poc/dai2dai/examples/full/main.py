import os
import sys
import time

import depthai as dai
import msgpack

import dai2dai
from nodes import CppFrameStats, LibStats

ids = sys.argv[1:3] if len(sys.argv) > 2 else os.environ["DAI2DAI_DEVICES"].split(",")
seconds = float(os.environ.get("APP_SECONDS", "8"))
t0 = time.time()

with dai2dai.Pipeline(False) as p:
    a = p.addDevice(ids[0])
    b = p.addDevice(ids[1])
    cam = p.create(dai.node.Camera, a).build(dai.CameraBoardSocket.CAM_A)
    frames = cam.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=15)
    cpp = p.create(CppFrameStats, b).build(frames)
    lib = p.create(LibStats, a).build(frames)
    qCpp = cpp.out.createOutputQueue(8, False)
    qLib = lib.out.createOutputQueue(8, False)
    tStart = time.time()
    p.start()
    tStarted = time.time()
    first = None
    counts = {"cpp": 0, "lib": 0}
    last = {}
    try:
        while p.isRunning() and time.time() - tStarted < seconds:
            for key, queue in (("cpp", qCpp), ("lib", qLib)):
                while queue.has():
                    last[key] = msgpack.unpackb(bytes(queue.get().getData()))
                    counts[key] += 1
                    if first is None:
                        first = time.time()
            time.sleep(0.01)
    except Exception as e:
        print("queue ended: %s" % e, flush=True)
    print("TIMING script start to start() %.2f s, start() took %.2f s, first result %.2f s after start() was called"
          % (tStart - t0, tStarted - tStart, (first or time.time()) - tStart), flush=True)
    print("RESULT cpp=%d lib=%d" % (counts["cpp"], counts["lib"]), flush=True)
    print("RESULT last cpp %s" % last.get("cpp"), flush=True)
    print("RESULT last lib %s" % last.get("lib"), flush=True)
    print("RESULT running=%s reason=%s" % (p.isRunning(), p.stopReason()), flush=True)
