#!/usr/bin/env python3
"""Change the sync threshold of a Sync node while the pipeline runs.

Every few seconds the example sends a SyncConfig with the next threshold to sync.inputConfig,
and prints how many groups the node sent and how far apart their messages were.
"""
import time
from datetime import timedelta

import depthai as dai

THRESHOLDS = [timedelta(milliseconds=10), timedelta(milliseconds=1), timedelta(milliseconds=33)]
SWITCH_PERIOD_S = 3.0
# Nothing acknowledges a config: the groups that come out right after it is sent can still be synchronized with the
# previous threshold (they were already in the queues, or the config had not reached the node yet). The statistics
# skip the groups of this time, so they describe the groups after a threshold request, and a late one can remain.
SETTLE_TIME_S = 0.5


def toMs(value: timedelta) -> float:
    return value / timedelta(milliseconds=1)


with dai.Pipeline() as pipeline:
    left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
    right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)

    sync = pipeline.create(dai.node.Sync)  # Runs on the device; sync.setRunOnHost(True) runs it on the host
    sync.setSyncThreshold(THRESHOLDS[0])  # Value at the start
    left.requestOutput((640, 400)).link(sync.inputs["left"])
    right.requestOutput((640, 400)).link(sync.inputs["right"])

    configQueue = sync.inputConfig.createInputQueue()
    outQueue = sync.out.createOutputQueue(maxSize=4, blocking=False)
    pipeline.start()

    thresholdIndex = 0
    periodStart = time.monotonic()  # When the current threshold was set
    groups = 0
    largestSpread = timedelta(0)
    while pipeline.isRunning():
        # A timeout, so that the example also switches the threshold when no group comes out
        messageGroup = outQueue.get(timeout=timedelta(milliseconds=100))
        now = time.monotonic()
        if messageGroup is not None and now - periodStart >= SETTLE_TIME_S:
            spread = abs(messageGroup["left"].getTimestamp() - messageGroup["right"].getTimestamp())
            largestSpread = max(largestSpread, spread)
            groups += 1

        if now - periodStart < SWITCH_PERIOD_S:
            continue
        print(
            f"After requesting threshold {toMs(THRESHOLDS[thresholdIndex]):.0f} ms: {groups / (now - periodStart - SETTLE_TIME_S):.1f} groups/s, "
            f"largest spread in a group {toMs(largestSpread):.3f} ms"
        )

        thresholdIndex = (thresholdIndex + 1) % len(THRESHOLDS)
        config = dai.SyncConfig()
        config.setSyncThreshold(THRESHOLDS[thresholdIndex])  # The sync attempts are not set: the node keeps its value
        configQueue.send(config)

        periodStart = now
        groups = 0
        largestSpread = timedelta(0)
