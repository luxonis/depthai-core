from datetime import timedelta

import depthai as dai
import numpy as np


def test_invalid_synchronous_config_preserves_the_next_image():
    with dai.Pipeline(False) as pipeline:
        manip = pipeline.create(dai.node.ImageManip)
        manip.setRunOnHost(True)
        manip.inputConfig.setWaitForMessage(True)
        configs = manip.inputConfig.createInputQueue()
        images = manip.inputImage.createInputQueue()
        outputs = manip.out.createOutputQueue()
        pipeline.start()

        pixels = np.arange(64 * 48, dtype=np.uint8).reshape(48, 64)
        frame = dai.ImgFrame()
        frame.setType(dai.ImgFrame.Type.GRAY8)
        frame.setWidth(64)
        frame.setHeight(48)
        frame.setStride(64)
        frame.setData(pixels.ravel())
        images.send(frame)
        configs.send(dai.Buffer())
        crop = dai.ImageManipConfig()
        crop.addCrop(8, 8, 32, 16)
        configs.send(crop)

        result = outputs.get(timedelta(seconds=5))
        assert result is not None
        np.testing.assert_array_equal(result.getFrame(), pixels[8:24, 8:40])
