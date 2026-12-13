#!/usr/bin/env python3

from pathlib import Path

import cv2
import depthai as dai

fps = 20


class SpatialVisualizer:
    def displayResults(self, rgb, depth, detections):
        rgbFrame = rgb.getCvFrame()
        depthFrameColor = dai.utility.colorizeDepthFrame(depth, colormap=cv2.COLORMAP_HOT).getCvFrame()
        height, width, _ = rgbFrame.shape
        for detection in detections:
            self.drawBoundingBoxes(depthFrameColor, detection)
            self.drawDetections(rgbFrame, detection, width, height)

        cv2.imshow("Depth frame", depthFrameColor)
        cv2.imshow("Color frame", rgbFrame)

    def drawBoundingBoxes(self, depthFrameColor, detection):
        roiData = detection.boundingBoxMapping
        roi = roiData.roi
        roi = roi.denormalize(depthFrameColor.shape[1], depthFrameColor.shape[0])
        topLeft = roi.topLeft()
        bottomRight = roi.bottomRight()
        cv2.rectangle(depthFrameColor, (int(topLeft.x), int(topLeft.y)), (int(bottomRight.x), int(bottomRight.y)), (255, 255, 255), 1)

    def drawDetections(self, frame, detection, frameWidth, frameHeight):
        x1 = int(detection.xmin * frameWidth)
        x2 = int(detection.xmax * frameWidth)
        y1 = int(detection.ymin * frameHeight)
        y2 = int(detection.ymax * frameHeight)
        label = detection.labelName
        color = (255, 255, 255)
        cv2.putText(frame, str(label), (x1 + 10, y1 + 20), cv2.FONT_HERSHEY_TRIPLEX, 0.5, color)
        cv2.putText(frame, "{:.2f}".format(detection.confidence * 100), (x1 + 10, y1 + 35), cv2.FONT_HERSHEY_TRIPLEX, 0.5, color)
        cv2.putText(frame, f"X: {int(detection.spatialCoordinates.x)} mm", (x1 + 10, y1 + 50), cv2.FONT_HERSHEY_TRIPLEX, 0.5, color)
        cv2.putText(frame, f"Y: {int(detection.spatialCoordinates.y)} mm", (x1 + 10, y1 + 65), cv2.FONT_HERSHEY_TRIPLEX, 0.5, color)
        cv2.putText(frame, f"Z: {int(detection.spatialCoordinates.z)} mm", (x1 + 10, y1 + 80), cv2.FONT_HERSHEY_TRIPLEX, 0.5, color)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 1)

# Creates the pipeline and a default device implicitly
with dai.Pipeline() as p:
    # Define sources and outputs
    colorSockets = p.getDefaultDevice().getConnectedCameras(dai.CameraSensorType.COLOR)
    colorSocket = colorSockets[0] if colorSockets else dai.CameraBoardSocket.CAM_A
    camRgb = p.create(dai.node.Camera).build(colorSocket, sensorFps=fps)
    depth = p.create(dai.node.Depth).build(dai.node.Depth.Algorithm.AUTO, fps, (640, 400))

    platform = p.getDefaultDevice().getPlatform()
    if platform == dai.Platform.RVC2NG:
        # install_requirements.py downloads this archive alongside the other example models.
        model = dai.NNArchive(str(Path(__file__).resolve().parents[1] / "models" / "yolov6n.rvc2ng.tar.xz"))
    else:
        model = dai.NNModelDescription("yolov6-nano")
    spatialDetectionNetwork = p.create(dai.node.SpatialDetectionNetwork).build(camRgb, depth, model)

    spatialDetectionNetwork.spatialLocationCalculator.initialConfig.setSegmentationPassthrough(False)
    spatialDetectionNetwork.input.setBlocking(False)
    if platform == dai.Platform.RVC2NG:
        # Keep the latest RGB and depth inputs when inference falls behind the cameras.
        spatialDetectionNetwork.input.setMaxSize(1)
        spatialDetectionNetwork.inputDepth.setMaxSize(1)
    spatialDetectionNetwork.setDepthLowerThreshold(100)
    spatialDetectionNetwork.setDepthUpperThreshold(5000)

    # RGB and detections share a sequence number. Each result has one depth
    # passthrough with the stereo camera's own sequence number.
    rgbQueue = spatialDetectionNetwork.passthrough.createOutputQueue(maxSize=4, blocking=True)
    depthQueue = spatialDetectionNetwork.passthroughDepth.createOutputQueue(maxSize=4, blocking=True)
    detectionsQueue = spatialDetectionNetwork.out.createOutputQueue(maxSize=4, blocking=True)
    visualizer = SpatialVisualizer()
    p.start()
    while p.isRunning():
        try:
            detections = detectionsQueue.get()
            rgb = rgbQueue.get()
            depthFrame = depthQueue.get()
            while rgb.getSequenceNum() != detections.getSequenceNum():
                if rgb.getSequenceNum() < detections.getSequenceNum():
                    rgb = rgbQueue.get()
                else:
                    detections = detectionsQueue.get()
                    depthFrame = depthQueue.get()
        except dai.MessageQueue.QueueException:
            break
        visualizer.displayResults(rgb, depthFrame, detections.detections)
        if cv2.waitKey(1) == ord('q'):
            break
