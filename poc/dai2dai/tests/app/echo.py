import os
import time

import depthai as dai
import numpy as np

import dai2dai
from nodes import Echo

ids = os.environ["APP_DEVICES"].split(",")

with dai2dai.Pipeline(False) as p:
    device = p.addDevice(ids[0])
    echo = p.create(Echo, device)
    qIn = echo.input.createInputQueue()
    qOut = echo.out.createOutputQueue()
    p.start()
    ok = 0
    t0 = time.time()
    for i in range(50):
        msg = dai.Buffer()
        msg.setData(np.frombuffer(b"hello %03d" % i, dtype=np.uint8))
        msg.setSequenceNum(i)
        qIn.send(msg)
        reply = qOut.get()
        if bytes(reply.getData()) == (b"hello %03d" % i)[::-1] and reply.getSequenceNum() == i:
            ok += 1
    print("RESULT echo ok=%d/50 round trip %.1f ms" % (ok, (time.time() - t0) / 50 * 1000), flush=True)
