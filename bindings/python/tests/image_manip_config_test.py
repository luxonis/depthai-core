import depthai as dai


def test_getters_return_defaults():
    config = dai.ImageManipConfig()
    assert config.getOutputSize() == (0, 0)
    assert config.getResizeMode() == dai.ImageManipConfig.ResizeMode.NONE
    assert config.getOutputCenter()
    assert config.getColormap() == dai.Colormap.NONE
    assert config.getBackgroundColor() == [0, 0, 0]
    assert config.getFrameType() == dai.ImgFrame.Type.NONE
    assert not config.getUndistort()
    assert not config.getReusePreviousImage()
    assert not config.getSkipCurrentImage()


def test_getters_return_setter_values():
    config = dai.ImageManipConfig()
    config.setOutputSize(300, 200, dai.ImageManipConfig.ResizeMode.LETTERBOX)
    config.setColormap(dai.Colormap.JET)
    config.setBackgroundColor(10, 20, 30)
    config.setFrameType(dai.ImgFrame.Type.RGB888p)
    config.setUndistort(True)
    config.setReusePreviousImage(True)
    config.setSkipCurrentImage(True)

    assert config.getOutputSize() == (300, 200)
    assert config.getResizeMode() == dai.ImageManipConfig.ResizeMode.LETTERBOX
    assert config.getOutputCenter()
    assert config.getColormap() == dai.Colormap.JET
    assert config.getBackgroundColor() == [10, 20, 30]
    assert config.getFrameType() == dai.ImgFrame.Type.RGB888p
    assert config.getUndistort()
    assert config.getReusePreviousImage()
    assert config.getSkipCurrentImage()

    config.setBackgroundColor(7)
    assert config.getBackgroundColor() == [7, 7, 7]

    config.setOutputCenter(False)
    assert config.getOutputSize() == (0, 0)
    assert config.getResizeMode() == dai.ImageManipConfig.ResizeMode.NONE
    assert not config.getOutputCenter()
