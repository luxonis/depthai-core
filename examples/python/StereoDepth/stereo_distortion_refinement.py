#!/usr/bin/env python3

import argparse

import cv2
import depthai as dai

parser = argparse.ArgumentParser()
parser.add_argument("calibration", nargs="?", help="Calibration JSON with distortion refinements of CAM_B and CAM_C; default: the device calibration")
args = parser.parse_args()

pipeline = dai.Pipeline()
if args.calibration:
    pipeline.setCalibrationData(dai.CalibrationHandler(args.calibration))
# Every node that uses a camera's lens model applies its distortion refinement; a camera without one keeps its OpenCV model
pipeline.enableDistortionRefinement()

monoLeft = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
monoRight = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
stereo = pipeline.create(dai.node.StereoDepth)
monoLeft.requestFullResolutionOutput().link(stereo.left)
monoRight.requestFullResolutionOutput().link(stereo.right)

depthQueue = stereo.depth.createOutputQueue()

with pipeline:
    pipeline.start()
    while pipeline.isRunning():
        depth = depthQueue.tryGet()
        if depth is not None:
            cv2.imshow("depth", dai.utility.colorizeDepthFrame(depth).getCvFrame())
        if cv2.waitKey(1) == ord('q'):
            break
