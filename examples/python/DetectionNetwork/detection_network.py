#!/usr/bin/env python3

from pathlib import Path

import cv2
import depthai as dai
import numpy as np
import time

# Create pipeline
with dai.Pipeline() as pipeline:
    cameraNode = pipeline.create(dai.node.Camera).build()
    if pipeline.getDefaultDevice().getPlatform() == dai.Platform.RVC2NG:
        # install_requirements.py downloads this archive alongside the other example models.
        model = dai.NNArchive(str(Path(__file__).resolve().parents[1] / "models" / "yolov6n.rvc2ng.tar.xz"))
    else:
        model = dai.NNModelDescription("yolov6-nano")
    detectionNetwork = pipeline.create(dai.node.DetectionNetwork).build(cameraNode, model)
    labelMap = detectionNetwork.getClasses()

    qRgb = detectionNetwork.passthrough.createOutputQueue()
    qDet = detectionNetwork.out.createOutputQueue()
    # Start with the thresholds loaded from the model and update them while running.
    configQueue = detectionNetwork.detectionParser.inputConfig.createInputQueue()
    config = detectionNetwork.detectionParser.initialConfig

    pipeline.start()
    print("Controls: w/s confidence +/- 0.05, e/d IoU +/- 0.05, q quit.")

    frame = None
    detections = []
    startTime = time.monotonic()
    counter = 0
    color2 = (255, 255, 255)

    # nn data, being the bounding box locations, are in <0..1> range - they need to be normalized with frame width/height
    def frameNorm(frame, bbox):
        normVals = np.full(len(bbox), frame.shape[0])
        normVals[::2] = frame.shape[1]
        return (np.clip(np.array(bbox), 0, 1) * normVals).astype(int)

    def displayFrame(name, frame):
        color = (255, 0, 0)
        for detection in detections:
            bbox = frameNorm(
                frame,
                (detection.xmin, detection.ymin, detection.xmax, detection.ymax),
            )
            cv2.putText(
                frame,
                labelMap[detection.label],
                (bbox[0] + 10, bbox[1] + 20),
                cv2.FONT_HERSHEY_TRIPLEX,
                0.5,
                255,
            )
            cv2.putText(
                frame,
                f"{int(detection.confidence * 100)}%",
                (bbox[0] + 10, bbox[1] + 40),
                cv2.FONT_HERSHEY_TRIPLEX,
                0.5,
                255,
            )
            cv2.rectangle(frame, (bbox[0], bbox[1]), (bbox[2], bbox[3]), color, 2)
        # Show the frame
        cv2.imshow(name, frame)

    lastPrintTime = 0.0
    while pipeline.isRunning():
        inRgb: dai.ImgFrame = qRgb.get()
        inDet: dai.ImgDetections = qDet.get()
        if inRgb is not None:
            frame = inRgb.getCvFrame()
            cv2.putText(
                frame,
                "NN fps: {:.2f}".format(counter / (time.monotonic() - startTime)),
                (2, frame.shape[0] - 4),
                cv2.FONT_HERSHEY_TRIPLEX,
                0.4,
                color2,
            )

        if inDet is not None:
            detections = inDet.detections
            counter += 1

        if frame is not None:
            displayFrame("rgb", frame)
            now = time.monotonic()
            if now - lastPrintTime >= 1.0:
                print("FPS: {:.2f}".format(counter / (now - startTime)))
                lastPrintTime = now
        key = cv2.waitKey(1)
        if key in (ord("w"), ord("s"), ord("e"), ord("d")):
            if key in (ord("w"), ord("s")):
                delta = 0.05 if key == ord("w") else -0.05
                config.confidenceThreshold = round(max(0.0, min(1.0, config.confidenceThreshold + delta)), 2)
            else:
                delta = 0.05 if key == ord("e") else -0.05
                config.iouThreshold = round(max(0.0, min(1.0, config.iouThreshold + delta)), 2)
            configQueue.send(config)
            print(f"Confidence: {config.confidenceThreshold:.2f}, IoU: {config.iouThreshold:.2f}")
        if key == ord("q"):
            pipeline.stop()
            break
