#!/usr/bin/env python3
"""Rectify a live stereo pair on the device or host. Press q to quit."""

import argparse
import time

import cv2
import depthai as dai

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--device", help="Device IP address or ID; auto-discover by default")
parser.add_argument("--backend", choices=["auto", "cpu", "gpu", "hw", "host"], default="auto")
parser.add_argument("--alpha", type=float, help="0 crops toward valid pixels; 1 retains source pixels with borders; omitted keeps input intrinsics")
args = parser.parse_args()

with (dai.Device(args.device) if args.device else dai.Device()) as device, dai.Pipeline(device) as pipeline:
    pairs = device.getAvailableStereoPairs()
    if not pairs:
        raise RuntimeError("This example requires a calibrated stereo pair")
    pair = pairs[0]
    left = pipeline.create(dai.node.Camera).build(pair.left)
    right = pipeline.create(dai.node.Camera).build(pair.right)

    rectification = pipeline.create(dai.node.Rectification)
    rectification.setRunOnHost(args.backend == "host")
    Backend = dai.node.Rectification.Backend
    rectification.setBackend(Backend.CPU if args.backend == "host" else getattr(Backend, args.backend.upper()))
    if args.alpha is not None:
        rectification.setAlphaScaling(args.alpha)
    left.requestOutput((640, 400), dai.ImgFrame.Type.GRAY8, dai.ImgResizeMode.CROP, 30, False).link(rectification.input1)
    right.requestOutput((640, 400), dai.ImgFrame.Type.GRAY8, dai.ImgResizeMode.CROP, 30, False).link(rectification.input2)
    leftQueue = rectification.output1.createOutputQueue(1, False)
    rightQueue = rectification.output2.createOutputQueue(1, False)

    pipeline.start()
    time.sleep(3)
    while pipeline.isRunning():
        leftFrame = leftQueue.get().getCvFrame()
        rightFrame = rightQueue.get().getCvFrame()
        view = cv2.cvtColor(cv2.hconcat([leftFrame, rightFrame]), cv2.COLOR_GRAY2BGR)
        for row in range(40, view.shape[0], 40):
            cv2.line(view, (0, row), (view.shape[1] - 1, row), (0, 255, 0), 1)
        cv2.imshow("Rectified stereo", view)
        if cv2.waitKey(1) == ord("q"):
            break

cv2.destroyAllWindows()
