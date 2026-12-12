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
    neuralNetwork = pipeline.create(dai.node.NeuralNetwork).build(cameraNode, model)

    qNNData = neuralNetwork.out.createOutputQueue()

    pipeline.start()

    lastPrintTime = 0.0
    while pipeline.isRunning():
        inNNData: dai.NNData = qNNData.get()
        tensor = inNNData.getFirstTensor()
        assert(isinstance(tensor, np.ndarray))
        now = time.monotonic()
        if now - lastPrintTime >= 1.0:
            print(f"Received NN data: {tensor.shape}")
            lastPrintTime = now
