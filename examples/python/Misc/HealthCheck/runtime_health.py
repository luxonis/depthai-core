#!/usr/bin/env python3

import time

import depthai as dai


def printChange(health: dai.PartHealth):
    print(f"{health.deviceId} {health.part.name} {health.socket.name}: {health.status.name} {health.message}")


with dai.Pipeline() as pipeline:
    camera = pipeline.create(dai.node.Camera).build()
    queue = camera.requestOutput((640, 400)).createOutputQueue(maxSize=1, blocking=False)
    pipeline.setHealthCallback(printChange)  # Called when a problem starts and when it is gone

    pipeline.start()
    print("Cover the lens for 20 seconds to see a warning")
    startTime = time.monotonic()
    while pipeline.isRunning() and time.monotonic() - startTime < 60:
        queue.get()

    for health in pipeline.getHealth():
        printChange(health)
