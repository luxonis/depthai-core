import os
import struct
import time

import depthai as dai

import dai2dai
from nodes import PairFrames

ids = os.environ["DAI2DAI_DEVICES"].split(",")
seconds = float(os.environ.get("APP_SECONDS", "15"))

with dai2dai.Pipeline(devices=ids) as p:
    outputs = []
    for device in p.getDevices():
        cam = p.create(dai.node.Camera, device).build(dai.CameraBoardSocket.CAM_A)
        outputs.append(cam.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=10))
    pairs = p.create(PairFrames).build(*outputs)
    q = pairs.out.createOutputQueue()
    t0 = time.time()
    p.start()
    if p.isMaster():
        print("STARTED in %.2f s on the master %s" % (time.time() - t0, ids[0]), flush=True)
        n = 0
        t1 = time.time()
        try:
            while p.isRunning() and time.time() - t1 < seconds:
                data = bytes(q.get().getData())
                count = len(data) // 16
                values = struct.unpack("!%dd%dq" % (count, count), data)
                n += 1
                if n % 30 == 0:
                    print("pairs %d: means %s seqs %s" % (n, ["%.1f" % v for v in values[:count]], values[count:]), flush=True)
        except Exception as e:
            print("queue ended: %s" % e, flush=True)
        print("RESULT pairs=%d (%.1f/s) running=%s reason=%s" % (n, n / max(time.time() - t1, 1e-3), p.isRunning(), p.stopReason()), flush=True)
    else:
        print("member %s done: the master ended the session" % os.environ.get("DAI2DAI_SELF", "?"), flush=True)
