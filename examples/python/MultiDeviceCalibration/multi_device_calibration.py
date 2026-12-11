#!/usr/bin/env python3

import argparse
import time
from datetime import timedelta
from pathlib import Path

import depthai as dai

parser = argparse.ArgumentParser(description="Estimate cross-device calibration between two or more devices.")
parser.add_argument(
    "-d",
    "--devices",
    nargs="+",
    default=[],
    help="Device IDs or IPs to calibrate (at least two). Defaults to the first two available devices.",
)
parser.add_argument("-n", "--sample-count", type=int, default=10, help="Synchronized image groups to collect before solving")
parser.add_argument(
    "-o",
    "--output",
    type=Path,
    default=Path(__file__).with_name("multi_device_calibration.json"),
    help="Where to save the calibration JSON",
)
parser.add_argument(
    "--stereo-registration",
    action="store_true",
    help="Use the STEREO_REGISTRATION method: each device's stereo pair gives metric depth (for devices far apart)",
)
args = parser.parse_args()

if args.devices:
    if len(args.devices) < 2:
        parser.error("at least two devices are required")
    deviceInfos = [dai.DeviceInfo(d) for d in args.devices]
else:
    deviceInfos = dai.Device.getAllAvailableDevices()[:2]
    if len(deviceInfos) < 2:
        print("At least two devices are required for this example.")
        raise SystemExit(0)

stereoSockets = (dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C)

with dai.Pipeline(createImplicitDevice=False) as pipeline:
    calibration = pipeline.create(dai.beta.node.MultiDeviceCalibration)
    calibration.setSampleCount(args.sample_count)
    if args.stereo_registration:
        calibration.setMethod(dai.beta.node.MultiDeviceCalibration.Method.STEREO_REGISTRATION)
    calibration.sync.setSyncThreshold(timedelta(seconds=5))

    for info in deviceInfos:
        device = pipeline.addDevice(info)
        deviceId = device.getDeviceId()
        connectedSockets = device.getConnectedCameras()
        if all(socket in connectedSockets for socket in stereoSockets):
            sockets = stereoSockets
            if args.stereo_registration:
                calibration.setStereoPair(deviceId, *stereoSockets)
        elif dai.CameraBoardSocket.CAM_A in connectedSockets:
            sockets = (dai.CameraBoardSocket.CAM_A,)
        else:
            raise RuntimeError(f"Device {deviceId} needs CAM_A or CAM_B/CAM_C; connected sockets: {connectedSockets}")
        print(f"Using device {deviceId}: {', '.join(socket.name for socket in sockets)}")

        for socket in sockets:
            # OAK 4 D mono cameras deliver black frames at 5 fps
            camera = pipeline.create(dai.node.Camera, device).build(socket, sensorFps=10)
            calibration.addCamera(camera.requestFullResolutionOutput(fps=10))


    controlQueue = calibration.inputControl.createInputQueue()
    resultQueue = calibration.calibrationOutput.createOutputQueue()

    print("Point all devices at the same textured scene and keep them still.")
    pipeline.start()
    # Let auto-exposure settle: frames from the first second are too dark to match
    time.sleep(2)
    controlQueue.send(dai.beta.MultiDeviceCalibrationControl.start())
    result = resultQueue.get(timedelta(minutes=3))

    if result is None or not result.passed or result.graph is None:
        raise RuntimeError(result.info if result is not None else "Calibration timed out")
    if not result.getHandler().toJsonFile(args.output):
        raise RuntimeError(f"Failed to save calibration to {args.output}")

    print(f"Calibration saved to {args.output}")
    print(f"Confidence: {result.dataConfidence:.3f}")
    print(f"Sampson error: {result.sampsonError:.6g}")
