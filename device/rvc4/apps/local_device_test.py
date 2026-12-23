#!/usr/bin/env python3
import os
import subprocess
import sys
import time
import zlib
from datetime import timedelta

import depthai as dai
import numpy as np

TIMEOUT_SECONDS = 90
SKIPPED = 77
CAMERA_FRAMES = 10  # CameraPool::maxFrames: the buffers of a camera output
NODE_FRAMES = 6  # MIN_OUTPUT_FRAMES: the buffers of an output of the other device nodes
XLINK = os.environ.get("DAI_TEST_XLINK") == "1"  # The tests against the firmware package of a running gate session, over XLink


class Skip(Exception):
    pass


class Passthrough(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.input = self.createInput()
        self.output = self.createOutput()
        self.frames = 0

    def run(self):
        while self.mainLoop():
            frame = self.input.get()
            self.frames += 1
            self.output.send(frame)


def new_device():
    return dai.Device(dai.DeviceInfo.local()) if XLINK else dai.Device()


def new_pipeline():
    return dai.Pipeline(new_device()) if XLINK else dai.Pipeline()


def require_in_process():
    if XLINK:
        raise Skip("checks the app that is the device")


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def require_sockets(device, *sockets):
    connected = {features.socket for features in device.getConnectedCameraFeatures()}
    missing = [socket for socket in sockets if socket not in connected]
    if missing:
        raise Skip(f"no camera on {missing}")


def camera_outputs(pipeline, *sizes):
    camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
    return [camera.requestOutput(size, dai.ImgFrame.Type.NV12, dai.ImgResizeMode.CROP, 30) for size in sizes]


def camera_output(pipeline, size):
    return camera_outputs(pipeline, size)[0]


def stereo_pair_outputs(pipeline):
    sockets = (dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C)
    require_sockets(pipeline.getDefaultDevice(), *sockets)
    return [pipeline.create(dai.node.Camera).build(socket).requestOutput((640, 400), dai.ImgFrame.Type.GRAY8) for socket in sockets]


def stereo_depth_output(pipeline):
    left, right = stereo_pair_outputs(pipeline)
    stereo = pipeline.create(dai.node.StereoDepth)
    left.link(stereo.left)
    right.link(stereo.right)
    stereo.setRectification(True)
    return stereo.depth


def rectification_output(pipeline):
    left, right = stereo_pair_outputs(pipeline)
    rectification = pipeline.create(dai.node.Rectification)
    left.link(rectification.input1)
    right.link(rectification.input2)
    return rectification.output1


def image_manip_output(pipeline, frames):
    manip = pipeline.create(dai.node.ImageManip)
    manip.initialConfig.setOutputSize(320, 240, dai.ImageManipConfig.ResizeMode.STRETCH)
    frames.link(manip.inputImage)
    return manip.out


def messages(queue, count):  # One by one: a node waits when the app holds all of its frames
    for _ in range(count):
        yield queue.get()


def shares_device_memory(message):
    address = message.getData().__array_interface__["data"][0]
    with open("/proc/self/maps") as maps:
        for line in maps:
            start, end = (int(limit, 16) for limit in line.split()[0].split("-"))
            if start <= address < end:
                return "dmabuf" in line
    return False


def test_device_calls():
    device = new_device()
    check(device.isLocal() != XLINK, "Device() in an app on the device opens this process as the device")
    check(device.getPlatform() == dai.Platform.RVC4, f"platform {device.getPlatform()}")
    check(device.getDeviceId() != "", "empty device id")
    check(len(device.getConnectedCameraFeatures()) > 0, "no connected cameras")
    device.readCalibration()
    check(len(device.getCameraSensorNames()) > 0, "no camera sensor names")
    device.getConnectedIMU()
    check(not device.isPipelineRunning(), "a pipeline runs before any start")


def test_implicit_device():
    require_in_process()
    pipeline = dai.Pipeline()
    check(pipeline.getDefaultDevice().isLocal(), "the implicit device of a pipeline is not this process")


def test_camera_frames():
    with new_pipeline() as pipeline:
        queue = camera_output(pipeline, (640, 480)).createOutputQueue()
        pipeline.start()
        sequences = []
        for frame in messages(queue, 30):
            check((frame.getWidth(), frame.getHeight(), frame.getType()) == (640, 480, dai.ImgFrame.Type.NV12), f"frame {frame.getWidth()}x{frame.getHeight()} {frame.getType()}")
            check(len(frame.getData()) >= frame.getStride() * 480 * 3 // 2, f"frame data of {len(frame.getData())} bytes")
            sequences.append(frame.getSequenceNum())
        latency = dai.Clock.now() - frame.getTimestamp()
    check(sequences == sorted(set(sequences)), f"sequence numbers {sequences}")
    check(latency.total_seconds() < 0.5, f"latency {latency.total_seconds():.3f} s")


def hold_until_stall(queue):  # Views of the pixels, as an app keeps them without the frame objects
    views, message = [], queue.get()
    while message is not None:
        check(shares_device_memory(message), "a frame arrived as a copy")
        views.append(message.getData())
        message = queue.get(timedelta(seconds=1))
    return views


def check_stop(pipeline):
    begin = time.monotonic()
    pipeline.stop()
    pipeline.wait()
    check(time.monotonic() - begin < 5, f"the pipeline stopped after {time.monotonic() - begin:.1f} s")


def check_held_frames(make_output, buffers):
    require_in_process()
    with new_pipeline() as pipeline:
        queue = make_output(pipeline).createOutputQueue()
        pipeline.start()
        held = hold_until_stall(queue)
        checksums = [zlib.crc32(view) for view in held]
        check(len(held) == buffers, f"the device stopped after {len(held)} held frames, not {buffers}")
        del held[:2]
        newer = hold_until_stall(queue)
        check(len(newer) == 2, f"{len(newer)} frames for 2 released ones")
        check([zlib.crc32(view) for view in held] == checksums[2:], "the pixels of a held frame changed")
        held.clear()
        newer.clear()
        for _ in messages(queue, 60):
            pass
        held = hold_until_stall(queue)
        checksums = [zlib.crc32(view) for view in held]
        check_stop(pipeline)
    check([zlib.crc32(view) for view in held] == checksums, "the pixels of a held frame changed after its pipeline closed")


def test_app_holds_camera_frames():
    check_held_frames(lambda pipeline: camera_output(pipeline, (640, 480)), CAMERA_FRAMES)


def test_app_holds_resized_camera_frames():
    check_held_frames(lambda pipeline: camera_output(pipeline, (300, 300)), NODE_FRAMES)


def test_app_holds_depth_frames():
    check_held_frames(stereo_depth_output, NODE_FRAMES)


def test_app_holds_rectified_frames():
    check_held_frames(rectification_output, NODE_FRAMES)


def test_stop_with_full_queues():
    with new_pipeline() as pipeline:
        camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        outputs = [camera.requestOutput((300, 300), dai.ImgFrame.Type.NV12, dai.ImgResizeMode.CROP, fps) for fps in (30, 10)]
        queues = [output.createOutputQueue(maxSize=1, blocking=True) for output in outputs]
        pipeline.start()
        for queue in queues:
            queue.get()
        time.sleep(1)  # The queues are full and the camera waits to send
        check_stop(pipeline)


def test_app_writes_into_frames():
    require_in_process()
    marker = np.tile(np.array([0x5A, 0xC3], dtype=np.uint8), 32)
    with new_pipeline() as pipeline:
        frames, manip_input = camera_outputs(pipeline, (640, 480), (1280, 720))
        outputs = {"Camera": frames, "ImageManip": image_manip_output(pipeline, manip_input), "StereoDepth": stereo_depth_output(pipeline)}
        queues = {name: output.createOutputQueue() for name, output in outputs.items()}
        found = dict.fromkeys(outputs, 0)
        pipeline.start()
        for _ in range(200):
            for name, queue in queues.items():
                frame = queue.get()
                lines_per_row = frame.getWidth() * (2 if frame.getType() == dai.ImgFrame.Type.RAW16 else 1) // len(marker)
                rows = frame.getData()[: frame.getStride() * frame.getHeight()].reshape(frame.getHeight(), -1)[:, : lines_per_row * len(marker)]
                found[name] += int((rows.reshape(-1, lines_per_row, len(marker)) == marker).all(axis=2).sum())
                rows[:] = np.tile(marker, lines_per_row)
    check(not any(found.values()), f"cache lines that the app wrote are in later frames: {found}")


def test_python_node_between_device_nodes():
    with new_pipeline() as pipeline:
        passthrough = pipeline.create(Passthrough)
        camera_output(pipeline, (1280, 720)).link(passthrough.input)
        manip = pipeline.create(dai.node.ImageManip)
        manip.initialConfig.setOutputSize(320, 240, dai.ImageManipConfig.ResizeMode.STRETCH)
        passthrough.output.link(manip.inputImage)
        queue = manip.out.createOutputQueue()
        pipeline.start()
        check(all((frame.getWidth(), frame.getHeight()) == (320, 240) for frame in messages(queue, 20)), "ImageManip output size")
    check(passthrough.frames >= 20, f"the Python node saw {passthrough.frames} frames")


def test_input_queue_to_device_node():
    with new_pipeline() as pipeline:
        manip = pipeline.create(dai.node.ImageManip)
        manip.initialConfig.setOutputSize(100, 50, dai.ImageManipConfig.ResizeMode.STRETCH)
        inputQueue = manip.inputImage.createInputQueue()
        outputQueue = manip.out.createOutputQueue()
        pipeline.start()
        frame = dai.ImgFrame()
        frame.setWidth(640)
        frame.setHeight(480)
        frame.setType(dai.ImgFrame.Type.GRAY8)
        frame.setData([128] * (640 * 480))
        inputQueue.send(frame)
        result = outputQueue.get()
    check((result.getWidth(), result.getHeight()) == (100, 50), f"output {result.getWidth()}x{result.getHeight()}")
    data, stride = result.getData(), result.getStride()
    pixels = {int(data[row * stride + column]) for row in range(50) for column in range(100)}
    check(pixels == {128}, f"output pixels {sorted(pixels)[:8]}")


def test_image_manip():
    with new_pipeline() as pipeline:
        manip = pipeline.create(dai.node.ImageManip)
        manip.initialConfig.setOutputSize(300, 300, dai.ImageManipConfig.ResizeMode.STRETCH)
        manip.initialConfig.setFrameType(dai.ImgFrame.Type.BGR888p)
        camera_output(pipeline, (1280, 720)).link(manip.inputImage)
        queue = manip.out.createOutputQueue()
        pipeline.start()
        for frame in messages(queue, 20):
            check((frame.getWidth(), frame.getHeight(), frame.getType()) == (300, 300, dai.ImgFrame.Type.BGR888p), f"frame {frame.getWidth()}x{frame.getHeight()} {frame.getType()}")


def test_video_encoder():
    with new_pipeline() as pipeline:
        encoder = pipeline.create(dai.node.VideoEncoder).build(camera_output(pipeline, (1280, 720)), frameRate=30, profile=dai.VideoEncoderProperties.Profile.H264_MAIN)
        queue = encoder.out.createOutputQueue()
        pipeline.start()
        packets = list(messages(queue, 30))
    check(all(isinstance(packet, dai.EncodedFrame) for packet in packets), "not an EncodedFrame")
    check(any(packet.getFrameType() == dai.EncodedFrame.FrameType.I for packet in packets), "no I frame")
    check(all(len(packet.getData()) > 0 for packet in packets), "empty packet")


def test_stereo_depth():
    with new_pipeline() as pipeline:
        queue = stereo_depth_output(pipeline).createOutputQueue()
        pipeline.start()
        for last in messages(queue, 20):
            pass
    check((last.getWidth(), last.getHeight(), last.getType()) == (640, 400, dai.ImgFrame.Type.RAW16), f"depth {last.getWidth()}x{last.getHeight()} {last.getType()}")
    data = last.getData()
    valid = sum(1 for index in range(0, len(data), 2) if data[index] or data[index + 1])
    check(valid > len(data) // 200, f"only {valid} depth pixels")


def test_neural_depth():
    with new_pipeline() as pipeline:
        require_sockets(pipeline.getDefaultDevice(), dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C)
        left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        neural_depth = pipeline.create(dai.node.NeuralDepth).build(left.requestFullResolutionOutput(), right.requestFullResolutionOutput(),
                                                                   dai.DeviceModelZoo.NEURAL_DEPTH_480X300)
        queue = neural_depth.depth.createOutputQueue()
        pipeline.start()
        for last in messages(queue, 10):
            pass
    check((last.getWidth(), last.getHeight(), last.getType()) == (480, 300, dai.ImgFrame.Type.RAW16), f"depth {last.getWidth()}x{last.getHeight()} {last.getType()}")
    data = last.getData()
    valid = sum(1 for index in range(0, len(data), 2) if data[index] or data[index + 1])
    check(valid > len(data) // 200, f"only {valid} depth pixels")


def test_point_cloud():
    with new_pipeline() as pipeline:
        point_cloud = pipeline.create(dai.node.PointCloud)
        stereo_depth_output(pipeline).link(point_cloud.inputDepth)
        queue = point_cloud.outputPointCloud.createOutputQueue()
        pipeline.start()
        clouds = list(messages(queue, 5))
    check(all(isinstance(cloud, dai.PointCloudData) for cloud in clouds), "not a PointCloudData")
    points = clouds[-1].getPoints()
    check(len(points) > 1000, f"only {len(points)} points")


def test_detection_network():
    archive = os.environ.get("DAI_TEST_NN_ARCHIVE")
    model = dai.NNArchive(archive) if archive else dai.NNModelDescription("yolov6-nano")
    with new_pipeline() as pipeline:
        camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        network = pipeline.create(dai.node.DetectionNetwork).build(camera, model)
        detections = network.out.createOutputQueue()
        passthrough = network.passthrough.createOutputQueue()
        configQueue = network.detectionParser.inputConfig.createInputQueue()
        pipeline.start()
        results = list(messages(detections, 10))
        config = network.detectionParser.initialConfig
        config.setConfidenceThreshold(0.99)
        configQueue.send(config)
        results += messages(detections, 10)
        frame = passthrough.get()
    check(all(isinstance(result, dai.ImgDetections) for result in results), "not ImgDetections")
    check(frame.getWidth() > 0 and frame.getHeight() > 0, "empty passthrough frame")


def test_script_is_rejected():
    require_in_process()
    with dai.Pipeline() as pipeline:
        try:
            pipeline.create(dai.node.Script)
        except RuntimeError as error:
            check("host node" in str(error), f"unexpected error: {error}")
            return
    raise AssertionError("creating a Script node did not fail")


def run_test(name):
    try:
        globals()[name]()
    except Skip as skip:
        print(f"skipped: {skip}")
        sys.exit(SKIPPED)


def run_all(names):
    failed = []
    for name in names:
        start = time.monotonic()
        try:
            result = subprocess.run([os.path.realpath("/proc/self/exe"), os.path.abspath(__file__), "--single", name],
                                    timeout=TIMEOUT_SECONDS,
                                    capture_output=True,
                                    text=True)
            status = {0: "PASS", SKIPPED: "SKIP"}.get(result.returncode, "FAIL")
            output = result.stdout + result.stderr
        except subprocess.TimeoutExpired:
            status, output = "FAIL", f"timed out after {TIMEOUT_SECONDS} s"
        print(f"{status} {name} ({time.monotonic() - start:.1f} s)", flush=True)
        if status == "SKIP":
            print(output.strip().splitlines()[-1])
        if status == "FAIL":
            failed.append(name)
            print(output[-4000:], flush=True)
    print(f"{len(names) - len(failed)}/{len(names)} without failure")
    return 1 if failed else 0


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--single":
        run_test(sys.argv[2])
        return 0
    names = [name for name in globals() if name.startswith("test_")]
    unknown = [name for name in sys.argv[1:] if name not in names]
    if unknown:
        print(f"unknown tests {unknown}, available: {names}")
        return 2
    return run_all(sys.argv[1:] or names)


if __name__ == "__main__":
    sys.exit(main())
