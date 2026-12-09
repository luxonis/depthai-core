#!/usr/bin/env python3
import cv2
import depthai as dai
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("calibJsonFile", help="Path to calibration file in json")
args = parser.parse_args()

calibData = dai.CalibrationHandler(args.calibJsonFile)

with dai.Pipeline() as pipeline:
    pipeline.setCalibrationData(calibData)
    # The loaded calibration is only for this run. AutoCalibration is ON_START by default and can write a
    # calibration to the device EEPROM, so turn it off to keep the calibration in the EEPROM unchanged.
    pipeline.setAutoCalibrationMode(dai.Pipeline.AutoCalibrationMode.OFF)
    # Define sources and output
    resolution = (640, 480)
    depth = pipeline.create(dai.node.Depth).build(
        dai.node.Depth.Algorithm.STEREO, size=resolution
    )
    depthQueue = depth.depth.createOutputQueue()
    pipeline.start()
    while True:
        # blocking call, will wait until a new data has arrived
        inDepth = depthQueue.get()
        frame = inDepth.getFrame()
        # frame is ready to be shown
        cv2.imshow("depth", frame)
        if cv2.waitKey(1) == ord("q"):
            break
