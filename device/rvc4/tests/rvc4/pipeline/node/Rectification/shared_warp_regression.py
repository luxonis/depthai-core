#!/usr/bin/env python3
"""Check shared hardware warp meshes and reconfiguration against CPU Rectification.

Set DEPTHAI_DEVICE_RVC4_FWP to the firmware under test and pass --device IP.
"""

import argparse
from datetime import timedelta
import time

import depthai as dai
import numpy as np


def receive(queue):
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        frame = queue.tryGet()
        if frame is not None:
            return frame
        time.sleep(0.005)
    raise TimeoutError("Rectification did not produce a frame within 15 seconds")


def make_frame(width, height, side, calibration, nv12, sequence, device_id):
    yy, xx = np.mgrid[:height, :width]
    pixels = np.rint(128 + 48 * np.sin((xx + side * 8) / 37) + 35 * np.cos(yy / 23)).astype(np.uint8)
    focal = width * (0.8 + 0.015 * calibration * (side + 1))
    intrinsic = [[focal, 0, width / 2 + 4 * side + calibration * (side + 1)], [0, focal, height / 2], [0, 0, 1]]
    transform = dai.ImgTransformation(width, height, intrinsic)
    pose = dai.Extrinsics([[1, 0, 0], [0, 1, 0], [0, 0, 1]], dai.Point3f(7.5 * side, 0, 0), dai.CameraBoardSocket.CAM_A)
    pose.toDeviceId = device_id
    transform.setExtrinsics(pose)
    frame = dai.ImgFrame()
    frame.setType(dai.ImgFrame.Type.NV12 if nv12 else dai.ImgFrame.Type.GRAY8)
    frame.setSize(width, height)
    frame.setSourceSize(width, height)
    frame.setInstanceNum(int(dai.CameraBoardSocket.CAM_C if side else dai.CameraBoardSocket.CAM_B))
    frame.setTransformation(transform)
    frame.setSequenceNum(sequence)
    frame.setTimestamp(timedelta(seconds=1 + sequence / 10))
    frame.setTimestampDevice(timedelta(seconds=1 + sequence / 10))
    data = pixels.ravel()
    if nv12:
        data = np.concatenate((data, np.full(width * height // 2, 128, dtype=np.uint8)))
    frame.setData(data)
    return frame


def run(device_name):
    captures = {}
    # NV12 exercises CPU fallback without changing the transformation or geometry.
    cases = [
        ((640, 400), (640, 400), 0, (False, False)),
        ((640, 400), (640, 400), 1, (False, False)),
        ((640, 400), (640, 400), 1, (True, False)),
        ((640, 400), (640, 400), 1, (False, True)),
        ((640, 400), (640, 400), 1, (False, False)),
        ((640, 384), (640, 384), 1, (False, False)),
        ((1280, 800), (1280, 800), 1, (False, False)),
        ((640, 400), (1280, 800), 2, (False, False)),
        ((640, 400), (640, 400), 0, (False, False)),
    ]
    with dai.Device(dai.DeviceInfo(device_name)) as device, dai.Pipeline(device) as pipeline:
        if device.getPlatform() != dai.Platform.RVC4:
            raise RuntimeError("This regression test requires RVC4")
        source = pipeline.create(dai.node.Script)
        inputs = [source.inputs[name].createInputQueue(2, True) for name in ("left", "right")]
        source.setScript('while True:\n    left = node.io["left"].get()\n    right = node.io["right"].get()\n'
                         '    node.io["leftOut"].send(left)\n    node.io["rightOut"].send(right)\n')
        queues = []
        for backend in (dai.node.Rectification.Backend.HW, dai.node.Rectification.Backend.CPU):
            node = pipeline.create(dai.node.Rectification)
            node.setBackend(backend)
            source.outputs["leftOut"].link(node.input1)
            source.outputs["rightOut"].link(node.input2)
            queues.append([node.output1.createOutputQueue(), node.output2.createOutputQueue()])
        pipeline.start()
        sequence = 0
        for index, (left_size, right_size, calibration, nv12) in enumerate(cases):
            for repeat in range(2):
                for side, size in enumerate((left_size, right_size)):
                    inputs[side].send(make_frame(*size, side, calibration, nv12[side], sequence, device.getDeviceInfo().deviceId))
                hardware = [receive(queue) for queue in queues[0]]
                reference = [receive(queue) for queue in queues[1]]
                for side, (actual, expected) in enumerate(zip(hardware, reference)):
                    assert actual.getSequenceNum() == expected.getSequenceNum() == sequence
                    assert actual.validateTransformations() and expected.validateTransformations()
                    assert (actual.getWidth(), actual.getHeight()) == (expected.getWidth(), expected.getHeight())
                    pixels = actual.getFrame().copy()
                    cpu = expected.getFrame()
                    # The hardware warp and OpenCV use different interpolation precision; exclude border blending.
                    error = np.abs(pixels[16:-16, 16:-16].astype(np.int16) - cpu[16:-16, 16:-16].astype(np.int16))
                    valid = cpu[16:-16, 16:-16] > 8
                    assert np.count_nonzero(valid) > 1000, (index, side)
                    assert np.mean(error[valid]) <= 1.0, (index, side, float(np.mean(error[valid])))
                    assert np.percentile(error[valid], 99) <= 3, (index, side, float(np.percentile(error[valid], 99)))
                    captures[f"case{index}_repeat{repeat}_side{side}"] = pixels
                sequence += 1
            print(f"PASS case {index}: {left_size}/{right_size}, calibration={calibration}, NV12={nv12}", flush=True)
    return captures


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, help="RVC4 IP or device ID")
    run(parser.parse_args().device)
    print("PASS: shared-warp regression and shutdown")
