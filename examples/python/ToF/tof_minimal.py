#!/usr/bin/env python3
"""Minimal ToF script showing the main output stream.

Displays depth. The slider sets the confidence threshold of the depth
(on RVC2 the confidence is the amplitude and the default is 0: no filtering).
For more streams, see tof_all_queues.py.

Press 'q' to quit.
"""

import cv2
import depthai as dai

FPS = 30.0


def main():
    pipeline = dai.Pipeline()

    minDepth = 100.0
    maxDepth = 7000.0

    profile = dai.ToFConfig.Profile.MID_RANGE

    tof = pipeline.create(dai.node.ToF).build(
        boardSocket=dai.CameraBoardSocket.AUTO,
        profile=profile,
        fps=FPS,
    )

    depthOutputQueue = tof.depth.createOutputQueue()
    configInputQueue = tof.inputConfig.createInputQueue()

    def setConfidenceThreshold(value):
        config = dai.ToFConfig()
        config.setProfilePreset(profile)
        config.confidenceThreshold = value
        configInputQueue.send(config)

    with pipeline as p:
        # The slider starts at the default of the platform
        isRVC2 = p.getDefaultDevice().getPlatform() == dai.Platform.RVC2
        defaultThreshold = dai.ToFConfig.DEFAULT_CONFIDENCE_THRESHOLD_RVC2 if isRVC2 else dai.ToFConfig.DEFAULT_CONFIDENCE_THRESHOLD_RVC4
        p.start()
        cv2.namedWindow("depth")
        cv2.createTrackbar("Confidence", "depth", defaultThreshold, 255, setConfidenceThreshold)
        while p.isRunning():
            depth = depthOutputQueue.get()
            cv2.imshow("depth", dai.utility.colorizeDepthFrame(depth, minDepth, maxDepth, useLog=True).getCvFrame())

            if cv2.waitKey(1) == ord("q"):
                break


if __name__ == "__main__":
    main()
