#!/usr/bin/env python3

"""
Aligns a depth frame and the image it was computed on to the RGB camera in one step.

StereoDepth gives the depth and the rectified left image on the same pixel grid. Sync puts them in one
MessageGroup, and Align warps the whole group to the RGB camera: each image pixel moves with its depth
pixel, so the two stay registered after the alignment.
"""

from datetime import timedelta

import cv2
import depthai as dai

FPS = 15.0

RGB_SOCKET = dai.CameraBoardSocket.CAM_A
LEFT_SOCKET = dai.CameraBoardSocket.CAM_B
RIGHT_SOCKET = dai.CameraBoardSocket.CAM_C


def toBgr(frame):
    if len(frame.shape) == 2:
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    return frame


pipeline = dai.Pipeline()

camRgb = pipeline.create(dai.node.Camera).build(RGB_SOCKET)
left = pipeline.create(dai.node.Camera).build(LEFT_SOCKET)
right = pipeline.create(dai.node.Camera).build(RIGHT_SOCKET)
stereo = pipeline.create(dai.node.StereoDepth)
sync = pipeline.create(dai.node.Sync)
align = pipeline.create(dai.node.Align)

rgbOut = camRgb.requestOutput(size=(640, 480), type=dai.ImgFrame.Type.NV12, fps=FPS, enableUndistortion=True)
leftOut = left.requestOutput(size=(640, 400), fps=FPS)
rightOut = right.requestOutput(size=(640, 400), fps=FPS)

# The depth and the rectified left image must share one pixel grid
stereo.setDepthAlign(dai.StereoDepthConfig.AlgorithmControl.DepthAlign.RECTIFIED_LEFT)
leftOut.link(stereo.left)
rightOut.link(stereo.right)

# One group per frame pair. Align needs the entry with the depth to have the name "depth"
sync.setSyncThreshold(timedelta(seconds=1 / (2 * FPS)))
stereo.depth.link(sync.inputs["depth"])
stereo.rectifiedLeft.link(sync.inputs["left"])

# MessageGroup inputs are supported only on the host
align.setRunOnHost(True)
sync.out.link(align.input)
rgbOut.link(align.inputAlignTo)

alignedQueue = align.outputAligned.createOutputQueue()
rgbQueue = rgbOut.createOutputQueue(maxSize=1, blocking=False)

with pipeline:
    pipeline.start()

    rgb = None
    while pipeline.isRunning():
        aligned = alignedQueue.get()
        assert isinstance(aligned, dai.MessageGroup)
        depth = aligned["depth"]
        leftAligned = aligned["left"]
        assert isinstance(depth, dai.ImgFrame)
        assert isinstance(leftAligned, dai.ImgFrame)
        rgbFrame = rgbQueue.tryGet()
        if rgbFrame is not None:
            rgb = rgbFrame.getCvFrame()

        if rgb is None:
            continue

        # Both entries now have the size and the view of the RGB camera
        leftBgr = toBgr(leftAligned.getCvFrame())
        depthColorized = dai.utility.colorizeDepthFrame(depth).getCvFrame()
        depthOnRgb = cv2.addWeighted(rgb, 0.5, depthColorized, 0.5, 0)

        panels = [(leftBgr, "Aligned left image"), (rgb.copy(), "RGB"), (depthOnRgb, "Aligned depth + RGB")]
        for panel, label in panels:
            cv2.putText(panel, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.imshow("Aligned left image | RGB | aligned depth + RGB", cv2.hconcat([panel for panel, _ in panels]))

        if cv2.waitKey(1) == ord("q"):
            break
