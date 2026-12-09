"""Black-box cases P-1 to P-6 from img_detections_filter_test_spec.md."""

import time
from datetime import timedelta

import depthai as dai
import numpy as np
import pytest


def transformation(width=512, height=512):
    intrinsics = [[width / 2, 0, width / 2], [0, width / 2, height / 2], [0, 0, 1]]
    extrinsics = dai.Extrinsics(
        [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
        dai.CameraBoardSocket.CAM_A,
    )
    return dai.ImgTransformation(width, height, intrinsics, dai.CameraModel.Perspective, [], extrinsics)


def message(t, detections):
    """Rows are (label, confidence, center x/y, width/height), all in pixels."""
    width, height = t.getSize()
    result = dai.ImgDetections()
    result.setTransformation(t)
    result.setSequenceNum(42)
    result.setTimestamp(timedelta(seconds=10))
    data = []
    for label, confidence, x, y, w, h in detections:
        detection = dai.ImgDetection()
        detection.label = label
        detection.confidence = confidence
        detection.setBoundingBox(
            dai.RotatedRect(dai.Point2f(x / width, y / height, True), dai.Size2f(w / width, h / height, True), 0)
        )
        data.append(detection)
    result.detections = data
    return result


def set_mask(msg, rows):
    mask = np.asarray(rows, dtype=np.uint8)
    if hasattr(msg, "setCvSegmentationMask"):
        msg.setCvSegmentationMask(mask)
    else:
        frame = dai.ImgFrame()
        frame.setType(dai.ImgFrame.Type.GRAY8)
        frame.setWidth(mask.shape[1])
        frame.setHeight(mask.shape[0])
        frame.setData(mask.ravel())
        msg.setSegmentationMask(frame)


def wait_for_masks(mask_inputs, timeout=1.0):
    """Masks travel on their own queue thread; the node drops rounds whose masks have not arrived yet."""
    deadline = time.monotonic() + timeout
    while any(mask_input.getSize() == 0 for mask_input in mask_inputs):
        assert time.monotonic() < deadline, "source masks did not reach the node"
        time.sleep(0.001)


def require_output(out, t, expected, mask=None, tolerance=1e-4):
    assert out is not None
    assert out.getTransformation() is not None
    assert out.getTransformation().isEqualTransformation(t)
    assert len(out.detections) == len(expected)
    width, height = t.getSize()
    for actual, (label, confidence, x, y, w, h) in zip(out.detections, expected):
        assert actual.label == label
        assert actual.confidence == pytest.approx(confidence, abs=1e-6, rel=0)
        box = actual.getBoundingBox().denormalize(width, height)
        assert (box.center.x, box.center.y, box.size.width, box.size.height, box.angle) == pytest.approx(
            (x, y, w, h, 0), abs=tolerance, rel=0
        )
    if mask is not None:
        expected_mask = np.asarray(mask, dtype=np.uint8)
        assert out.getSegmentationMaskWidth() == expected_mask.shape[1]
        assert out.getSegmentationMaskHeight() == expected_mask.shape[0]
        if hasattr(out, "getCvSegmentationMask"):
            actual_mask = out.getCvSegmentationMask()
        else:
            actual_mask = np.asarray(out.getMaskData(), dtype=np.uint8).reshape(expected_mask.shape)
        np.testing.assert_array_equal(actual_mask, expected_mask)


@pytest.mark.parametrize("_case", ["P-1[IN-1]"])
def test_p1_public_api(_case):
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        config = dai.ImgDetectionsFilterConfig()
        assert config is not None
        for name in ("inputs", "inputSourceMasks", "inputReference", "inputConfig", "out", "initialConfig"):
            assert hasattr(node, name)
        # Exercise the public node as well as inspecting its shape.
        queue = node.inputs["cam"].createInputQueue()
        output = node.out.createOutputQueue()
        pipeline.start()
        t = transformation()
        data = [(1, 0.9, 100, 100, 64, 64)]
        queue.send(message(t, data))
        require_output(output.get(timeout=timedelta(seconds=1)), t, data)


@pytest.mark.parametrize("_case", ["P-2[control]"])
def test_p2_beta_names_are_deprecated_aliases(_case):
    if not hasattr(dai, "beta"):
        pytest.skip("depthai is built without the beta API")
    with pytest.warns(FutureWarning, match=r"use depthai\.node\.ImgDetectionsFilter"):
        assert dai.beta.node.ImgDetectionsFilter is dai.node.ImgDetectionsFilter
    with pytest.warns(FutureWarning, match=r"use depthai\.ImgDetectionsFilterConfig"):
        assert dai.beta.ImgDetectionsFilterConfig is dai.ImgDetectionsFilterConfig
    with pytest.warns(FutureWarning, match=r"use depthai\.ImgDetectionsFilterProperties"):
        assert dai.beta.ImgDetectionsFilterProperties is dai.ImgDetectionsFilterProperties


@pytest.mark.parametrize("_case", ["P-3[CF-1]"])
def test_p3_default_filter(_case):
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        queue = node.inputs["cam"].createInputQueue()
        output = node.out.createOutputQueue()
        pipeline.start()
        t = transformation()
        data = [(7, 0.75, 100, 100, 64, 64)]
        queue.send(message(t, data))
        out = output.get(timeout=timedelta(seconds=1))
        require_output(out, t, data)
        assert out.getSequenceNum() == 42


@pytest.mark.parametrize("_case", ["P-4[MK-1]"])
def test_p4_mask_reindexing(_case):
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        node.initialConfig.setConfidenceRange(0.5)
        queue = node.inputs["cam"].createInputQueue()
        output = node.out.createOutputQueue()
        t = transformation(8, 4)
        data = [(1, 0.9, 1, 2, 2, 4), (2, 0.25, 4, 2, 2, 4), (1, 0.75, 7, 2, 2, 4)]
        msg = message(t, data)
        set_mask(msg, [[0, 0, 255, 1, 1, 255, 2, 2]] * 3 + [[255, 255, 255, 1, 1, 255, 255, 255]])
        pipeline.start()
        queue.send(msg)
        require_output(
            output.get(timeout=timedelta(seconds=1)), t, [data[0], data[2]],
            [[0, 0, 255, 255, 255, 255, 1, 1]] * 3 + [[255] * 8],
        )


@pytest.mark.parametrize("_case", ["P-5[RT-1]"])
def test_p5_runtime_config_replacement(_case):
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        node.initialConfig.setConfidenceRange(0.5)
        queue = node.inputs["cam"].createInputQueue()
        output = node.out.createOutputQueue()
        t = transformation()
        data = [(1, 0.9, 100, 100, 64, 64), (2, 0.3, 300, 300, 64, 64)]
        pipeline.start()
        queue.send(message(t, data))
        require_output(output.get(timeout=timedelta(seconds=1)), t, [data[0]])
        config = dai.ImgDetectionsFilterConfig()
        config.labelsToReject = [1]
        node.inputConfig.send(config)
        queue.send(message(t, data))
        require_output(output.get(timeout=timedelta(seconds=1)), t, [data[1]])


@pytest.mark.parametrize("_case", ["P-6[OV-7][MK-15]"])
def test_p6_average_mask_union(_case):
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        t = transformation(8, 4)
        node.initialConfig.reference = t
        node.initialConfig.overlapMode = dai.ImgDetectionsFilterConfig.OverlapMode.AVERAGE
        in_a = node.inputs["a"].createInputQueue()
        in_b = node.inputs["b"].createInputQueue()
        output = node.out.createOutputQueue()
        a = message(t, [(0, 0.75, 3, 2, 4, 4)])
        b = message(t, [(0, 0.25, 4, 2, 4, 4)])
        set_mask(a, [
            [255, 255, 0, 0, 255, 255, 255, 255],
            [255, 0, 0, 0, 0, 255, 255, 255],
            [255, 0, 0, 0, 0, 255, 255, 255],
            [255, 0, 255, 255, 0, 255, 255, 255],
        ])
        set_mask(b, [
            [255, 255, 255, 0, 0, 255, 255, 255],
            [255, 255, 0, 0, 0, 0, 255, 255],
            [255, 255, 0, 0, 0, 0, 255, 255],
            [255, 255, 0, 255, 255, 0, 255, 255],
        ])
        pipeline.start()
        in_a.send(a)
        in_b.send(b)
        require_output(output.get(timeout=timedelta(seconds=1)), t, [(0, 0.75, 3.25, 2, 4, 4)], [
            [255, 255, 0, 0, 0, 255, 255, 255],
            [255, 0, 0, 0, 0, 0, 255, 255],
            [255, 0, 0, 0, 0, 0, 255, 255],
            [255, 0, 0, 255, 0, 0, 255, 255],
        ], tolerance=1e-3)


@pytest.mark.parametrize("mode", list(dai.ImgDetectionsFilterConfig.OverlapMode.__members__.values()))
def test_within_input_duplicate_suppression(mode):
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        assert node.initialConfig.suppressWithinInputs is False
        node.initialConfig.suppressWithinInputs = True
        node.initialConfig.overlapMode = mode
        queue = node.inputs["merged_tiles"].createInputQueue()
        output = node.out.createOutputQueue()
        t = transformation(8, 4)
        data = [
            (1, 0.5, 2, 2, 2, 2), (1, 0.75, 6, 2, 2, 2), (1, 0.875, 2, 2, 2, 2),
            (1, 0.625, 2, 2, 2, 2), (2, 0.6875, 2, 2, 2, 2),
        ]
        msg = message(t, data)
        set_mask(msg, [[0, 1, 2, 3, 4, 255, 255, 255]])
        expected = [data[1], data[2], data[4]]
        mask = [[255, 0, 1, 255, 2, 255, 255, 255]]
        if mode == dai.ImgDetectionsFilterConfig.OverlapMode.OFF:
            expected, mask = data, [[0, 1, 2, 3, 4, 255, 255, 255]]
        elif mode == dai.ImgDetectionsFilterConfig.OverlapMode.AVERAGE:
            mask = [[1, 0, 1, 1, 2, 255, 255, 255]]
        pipeline.start()
        queue.send(msg)
        require_output(output.get(timeout=timedelta(seconds=1)), t, expected, mask)
        assert msg.getCvSegmentationMask().tolist() == [[0, 1, 2, 3, 4, 255, 255, 255]]


def test_source_mask_rejects_hidden_detection_before_nms():
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        t = transformation(8, 4)
        node.initialConfig.reference = t
        in_a = node.inputs["a"].createInputQueue()
        in_b = node.inputs["b"].createInputQueue()
        masks = node.inputSourceMasks["a"].createInputQueue()
        output = node.out.createOutputQueue()
        mask = dai.ImgFrame()
        mask.setType(dai.ImgFrame.Type.GRAY8)
        mask.setWidth(8)
        mask.setHeight(4)
        mask.setData(np.zeros(32, dtype=np.uint8))
        mask.setTransformation(t)
        pipeline.start()
        masks.send(mask)
        wait_for_masks([node.inputSourceMasks["a"]])
        for _ in range(2):
            in_a.send(message(t, [(1, 0.9, 3, 2, 4, 4)]))
            in_b.send(message(t, [(1, 0.8, 4, 2, 4, 4)]))
            require_output(output.get(timeout=timedelta(seconds=1)), t, [(1, 0.8, 4, 2, 4, 4)])


@pytest.mark.parametrize("mode", list(dai.ImgDetectionsFilterConfig.OverlapMode.__members__.values()))
def test_seam_crossing_person_survives_hidden_box_centers(mode):
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(dai.node.ImgDetectionsFilter)
        t = transformation(128, 128)
        node.initialConfig.reference = t
        node.initialConfig.overlapMode = mode
        inputs = [node.inputs[key].createInputQueue() for key in ("a", "b")]
        masks = [node.inputSourceMasks[key].createInputQueue() for key in ("a", "b")]
        output = node.out.createOutputQueue()
        pipeline.start()
        data = [(0, 0.93, 70, 64, 40, 110), (0, 0.95, 58, 64, 40, 110)]
        for index, center in enumerate((70, 58)):
            pixels = np.zeros((128, 128), dtype=np.uint8)
            pixels[:, :64] = 255 if index == 0 else 0
            pixels[:, 64:] = 255 if index == 1 else 0
            assert pixels[64, center] == 0
            mask = dai.ImgFrame()
            mask.setType(dai.ImgFrame.Type.GRAY8)
            mask.setWidth(128)
            mask.setHeight(128)
            mask.setData(pixels.ravel())
            mask.setTransformation(t)
            masks[index].send(mask)
        wait_for_masks([node.inputSourceMasks[key] for key in ("a", "b")])
        expected = [data[1]]
        if mode == dai.ImgDetectionsFilterConfig.OverlapMode.OFF:
            expected = data
        elif mode == dai.ImgDetectionsFilterConfig.OverlapMode.AVERAGE:
            expected = [(0, 0.95, (70 * 0.93 + 58 * 0.95) / 1.88, 64, 40, 110)]
        for _ in range(2):
            for queue, detection in zip(inputs, data):
                queue.send(message(t, [detection]))
            require_output(output.get(timeout=timedelta(seconds=1)), t, expected, tolerance=1e-3)
