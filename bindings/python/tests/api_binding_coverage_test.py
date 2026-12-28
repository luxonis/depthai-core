"""Exercise Python access to the public C++ APIs covered by the binding audit."""
import inspect
from datetime import timedelta

import depthai as dai
import numpy as np
import pytest


def test_cpp_default_arguments():
    frame = dai.ImgFrame()
    frame.setType(dai.ImgFrame.Type.GRAY8)
    frame.setSize(8, 6)
    assert frame.getPlaneStride() == frame.getPlaneStride(0)
    control = dai.CameraControl()
    control.setStrobeSensor()
    control.setStrobeExternal(1)
    control.setCommand(dai.CameraControl.Command.START_STREAM)
    assert control.getCommand(dai.CameraControl.Command.START_STREAM)
    config = dai.ImageManipConfig()
    config.addCrop(dai.Rect(0, 0, 8, 6))
    config.addCropRotatedRect(dai.RotatedRect(dai.Point2f(4, 3), dai.Size2f(8, 6), 0))
    points = [dai.Point2f(0, 0), dai.Point2f(8, 0), dai.Point2f(8, 6), dai.Point2f(0, 6)]
    config.addTransformFourPoints(points, points)
    assert config.setOutputCenter() is config
    spatial = dai.SpatialLocationCalculatorConfig()
    spatial.setDepthThresholds()
    assert spatial.globalLowerThreshold == 100
    assert spatial.globalUpperThreshold == 65535
    bootloader = dai.DeviceBootloader.Config()
    bootloader.setDnsIPv4("1.1.1.1")
    assert bootloader.getDnsIPv4() == "1.1.1.1"
    assert len(dai.DeviceBootloader.getEmbeddedBootloaderBinary()) > 0


def test_pipeline_and_state_json():
    with dai.Pipeline(False) as pipeline:
        first = pipeline.create(dai.node.ImageManip)
        second = pipeline.create(dai.node.ImageManip)
        first.setRunOnHost()
        second.setRunOnHost()
        first.out.link(second.inputImage)
        assert isinstance(pipeline.serializeToJson(), dict)
    assert dai.PipelineState().toJson() == {"nodeStates": []}


def test_json_keeps_uint64_values_above_int64_max():
    timing = dai.NodeState.Timing()
    timing.durationStats.maxMicros = 1 << 63
    node_state = dai.NodeState()
    node_state.mainLoopTiming = timing
    state = dai.PipelineState()
    state.nodeStates = {7: node_state}

    [[node_id, node_json]] = state.toJson()["nodeStates"]
    stats = node_json["mainLoopTiming"]["durationStats"]
    assert node_id == 7
    assert stats["maxMicros"] == 1 << 63
    assert stats["minMicros"] == 2**64 - 1


def test_json_argument_with_circular_reference_is_rejected():
    config = {}
    config["self"] = config
    with pytest.raises(TypeError):
        dai.DeviceBootloader.Config.fromJson(config)


def test_device_properties_copy():
    source = dai.DeviceProperties()
    source.xlinkChunkSize = 2048
    source.eepromId = 17
    source.calibData = dai.EepromData()
    target = dai.DeviceProperties()
    assert target.setFrom(source) is target
    assert target.xlinkChunkSize == 2048
    assert target.eepromId == 17
    target.setFrom(dai.DeviceProperties())
    assert target.xlinkChunkSize == -1
    assert target.eepromId == 17
    assert target.calibData is not None


@pytest.mark.parametrize("tracklet", [False, True])
def test_spatial_transform_defaults_to_millimeters(tracklet):
    source = dai.ImgTransformation(640, 480)
    target = dai.ImgTransformation(640, 480)
    target.addScale(0.5, 0.5)
    box = dai.RotatedRect(dai.Point2f(160, 120), dai.Size2f(80, 60), 0)
    if tracklet:
        detection = dai.Tracklet()
        detection.roi = dai.Rect(120, 90, 80, 60)
        detection.srcImgDetection = dai.ImgDetection(box, 0.8, 1)
    else:
        detection = dai.SpatialImgDetection(box, dai.Point3f(0, 0, 0), 0.8, 1)
    detection.transform(source, target)
    result = detection.srcImgDetection.getBoundingBox() if tracklet else detection.getBoundingBox()
    assert (result.center.x, result.center.y) == pytest.approx((80, 60))


def test_object_tracker_config_is_registered_and_mutable():
    config = dai.ObjectTrackerConfig()
    assert config.forceRemoveID(3) is config
    assert config.forceRemoveIDs([7, 11]) is config
    assert list(config.trackletIdsToRemove) == [3, 7, 11]
    assert config.getDatatype() == dai.DatatypeEnum.ObjectTrackerConfig
    queue = dai.MessageQueue()
    queue.send(config)
    assert list(queue.get().trackletIdsToRemove) == [3, 7, 11]


@pytest.mark.parametrize("factory, datatype", [
    (dai.Buffer, dai.DatatypeEnum.Buffer),
    (dai.ImgFrame, dai.DatatypeEnum.ImgFrame),
    (dai.EncodedFrame, dai.DatatypeEnum.EncodedFrame),
    (dai.GateControl, dai.DatatypeEnum.GateControl),
    (dai.RecordControl, dai.DatatypeEnum.RecordControl),
    (dai.RecordStatus, dai.DatatypeEnum.RecordStatus),
])
def test_virtual_datatype_dispatch(factory, datatype):
    assert factory().getDatatype() == datatype


@pytest.mark.parametrize("field, value", [
    ("blending", 0.25), ("distanceGamma", 0.75), ("maxPatchSize", 7),
    ("uniformPatch", False), ("maxNumThreads", 4), ("maxFPS", 25),
    ("patchColoringType", dai.VppConfig.PatchColoringType.MAXDIST),
])
def test_vpp_setters_update_fields(field, value):
    config = dai.VppConfig()
    suffix = field[0].upper() + field[1:]
    getattr(config, "set" + suffix)(value)
    assert getattr(config, field) == value
    assert getattr(config, "get" + suffix)() == value


@pytest.mark.parametrize("field, value, getter", [
    ("useInjection", False, "getUseInjection"), ("kernelSize", 7, "getKernelSize"),
    ("textureThreshold", 0.25, "getTextureThreshold"),
    ("confidenceThreshold", 0.75, "getConfidenceThreshold"),
    ("morphologyIterations", 2, "getMorphologyIterations"),
    ("useMorphology", False, "isUseMorphology"),
])
def test_vpp_injection_config(field, value, getter):
    params = dai.VppConfig.InjectionParameters()
    getattr(params, "set" + field[0].upper() + field[1:])(value)
    config = dai.VppConfig()
    config.setInjectionParameters(params)
    assert getattr(config.getInjectionParameters(), getter)() == value
    assert getattr(config.injectionParameters, field) == value


def test_neural_depth_algorithm_control():
    config = dai.NeuralDepthConfig()
    config.algorithmControl.depthUnit = dai.DepthUnit.CUSTOM
    config.algorithmControl.customDepthUnitMultiplier = 250.0
    assert config.getDepthUnit() == dai.DepthUnit.CUSTOM
    assert config.getCustomDepthUnitMultiplier() == 250.0
    config.setDepthUnit(dai.DepthUnit.METER)
    assert config.algorithmControl.depthUnit == dai.DepthUnit.METER


def test_encoded_frame_metadata():
    frame = dai.EncodedFrame()
    assert frame.setInstanceNum(instance=7) is frame
    frame.setSize(4, 3)
    frame.cam.exposureTimeUs = 1234
    frame.cam.sensitivityIso = 400
    frame.cam.fsync = dai.ImgFrame.Fsync.INPUT
    frame.frameOffset = 9
    frame.frameSize = 12
    assert frame.getInstanceNum() == 7
    assert frame.getExposureTime() == timedelta(microseconds=1234)
    assert frame.getSensitivity() == 400
    assert frame.getFsync() == dai.ImgFrame.Fsync.INPUT
    metadata = frame.getImgFrameMeta()
    assert metadata.getInstanceNum() == 7
    assert (metadata.getWidth(), metadata.getHeight()) == (4, 3)
    assert metadata.cam.sensitivityIso == 400


def test_imgframe_clone_and_metadata_copy():
    source = dai.ImgFrame()
    source.setSize(4, 3)
    source.setType(dai.ImgFrame.Type.GRAY8)
    source.setSequenceNum(42)
    source.setData(np.arange(12, dtype=np.uint8))
    clone = source.clone()
    assert clone.getSequenceNum() == 42
    np.testing.assert_array_equal(clone.getData(), source.getData())
    target = dai.ImgFrame()
    assert target.setMetadata(sourceFrame=source) is target
    assert (target.getWidth(), target.getHeight()) == (4, 3)
    assert target.copyDataFrom(sourceFrame=source) is target
    np.testing.assert_array_equal(target.getData(), source.getData())
    target.setSourceSize((8, 6))
    assert (target.sourceFb.width, target.sourceFb.height) == (8, 6)
    target.setSourceSize(16, 12)
    assert (target.sourceFb.width, target.sourceFb.height) == (16, 12)


def test_image_type_helpers():
    interleaved, planar = dai.ImgFrame.Type.RGB888i, dai.ImgFrame.Type.RGB888p
    assert dai.ImgFrame.isInterleaved(interleaved)
    assert not dai.ImgFrame.isInterleaved(planar)
    assert dai.ImgFrame.toPlanar(interleaved) == planar
    assert dai.ImgFrame.toInterleaved(planar) == interleaved
    assert dai.ImgFrame.typeToBpp(interleaved) == 3


def test_prepare_segmentation_mask_returns_writable_storage():
    mask = dai.SegmentationMask()
    data = mask.prepareMask(width=3, height=2)
    data[:] = [1, 1, 2, 2, 3, 3]
    np.testing.assert_array_equal(mask.getMaskData(), [[1, 1, 2], [2, 3, 3]])
    mask.setSize(width=2, height=3)
    assert (mask.getWidth(), mask.getHeight()) == (2, 3)


def test_board_camera_and_imu_configuration():
    config = dai.BoardConfig()
    camera = dai.BoardConfig.Camera()
    camera.name = "color"
    camera.sensorType = dai.CameraSensorType.AUTO
    camera.orientation = dai.CameraImageOrientation.ROTATE_180_DEG
    config.camera = {dai.CameraBoardSocket.CAM_I: camera}
    config.imu = dai.BoardConfig.IMU()
    config.imu.bus = 2
    config.nonExclusiveMode = True
    assert config.camera[dai.CameraBoardSocket.CAM_I].name == "color"
    config.camera[dai.CameraBoardSocket.CAM_A] = camera
    assert config.camera[dai.CameraBoardSocket.CAM_A].name == "color"
    camera.name = "left"
    config.camera[dai.CameraBoardSocket.CAM_A] = camera
    assert config.camera[dai.CameraBoardSocket.CAM_A].name == "left"
    config.camera[dai.CameraBoardSocket.CAM_A].name = "updated"
    assert config.camera[dai.CameraBoardSocket.CAM_A].name == "updated"
    del config.camera[dai.CameraBoardSocket.CAM_A]
    assert dai.CameraBoardSocket.CAM_A not in config.camera
    assert config.imu.bus == 2
    assert config.nonExclusiveMode
    config.imu = None
    assert config.imu is None


@pytest.mark.parametrize("factory, field, value", [
    (dai.CameraSensorConfig, "hdr", True), (dai.CameraSensorConfig, "hfr", True),
    (dai.CameraFeatures, "additionalNames", ["color", "left"]),
    (dai.CameraInfo, "lensPosition", 80),
    (dai.VideoEncoderProperties, "frameRate", 25.0),
    (dai.VideoEncoderProperties, "lossless", True),
    (dai.RectificationProperties, "enableRectification", False),
    (dai.ToFProperties, "fps", 15.0),
    (dai.ToFProperties, "cameraName", "tof"),
    (dai.StereoDepthProperties, "enableFrameSync", False),
    (dai.ObjectTrackerProperties, "trackingPerClass", True),
    (dai.ObjectTrackerProperties, "trackletMaxLifespan", 15),
    (dai.ObjectTrackerProperties, "trackletBirthThreshold", 4),
    (dai.ObjectTrackerProperties, "occlusionRatioThreshold", 0.25),
    (dai.SpatialLocationCalculatorConfigData, "stepSize", 3),
    (dai.WarpProperties, "outputWidth", 320),
    (dai.WarpProperties, "outputHeight", 240),
    (dai.WarpProperties, "interpolation", dai.Interpolation.AUTO),
])
def test_configuration_field_roundtrip(factory, field, value):
    config = factory()
    setattr(config, field, value)
    result = getattr(config, field)
    assert list(result) == value if isinstance(value, list) else result == value


def test_detection_option_aliases():
    options = dai.DetectionParserOptions()
    options.nKeypoints = 17
    assert options.numKeypoints == 17
    options.outputNamesToUse = ["output"]
    assert list(options.outputNames) == ["output"]
    options.classNames = ["person", "car"]
    assert list(options.classNames) == ["person", "car"]


def test_transform_constructors():
    matrix = np.eye(4)
    matrix[:3, 3] = [1, 2, 3]
    transform = dai.Transform()
    transform.matrix = matrix.tolist()
    for message in (dai.TransformData(transform), dai.TransformData(matrix.tolist()),
                    dai.TransformData(1, 2, 3, 0, 0, 0, 1), dai.TransformData(1, 2, 3, 0, 0, 0)):
        translation = message.getTranslation()
        assert (translation.x, translation.y, translation.z) == (1, 2, 3)


def test_node_io_access_and_aliases():
    class Host(dai.node.ThreadedHostNode):
        def __init__(self):
            super().__init__()
            self.input = self.createInput("in")
            self.output = self.createOutput("out")

        def run(self):
            pass

    with dai.Pipeline(False) as pipeline:
        source = pipeline.create(Host)
        sink = pipeline.create(Host)
        source.setAlias("source")
        assert source.getAlias() == "source"
        output = source.output
        input_ = sink.input
        assert not input_.isConnected()
        output.link(input_)
        assert input_.isConnected()
        assert output.getType() == dai.Node.Output.Type.MSender
        assert source.getOutputRef("out").getName() == "out"
        assert sink.getInputRef("in").getName() == "in"
        assert len(pipeline.getConnections()) == 1
        output.unlink(input_)
        assert not input_.isConnected()


def test_lazy_assets(tmp_path):
    path = tmp_path / "asset.bin"
    path.write_bytes(b"depthai")
    manager = dai.AssetManager()
    manager.setRootPath("assets")
    asset = manager.setLazy(key="model", path=path)
    assert asset.getSize() == 7
    assert bytes(asset.getData()) == b"depthai"
    assert manager.getSerializedSize() >= 7
    assert manager.getRootPath() == "assets"
    asset.setData([1, 2, 3])
    assert bytes(asset.getData()) == b"\x01\x02\x03"


def test_get_layer_datatype_output_parameter():
    message = dai.NNData()
    message.addTensor("tensor", np.array([1, 2], dtype=np.int32))
    assert message.getLayerDatatype("tensor") == dai.TensorInfo.DataType.INT
    assert message.getLayerDatatype("missing") is None


def test_zero_timeout_queue_operations():
    queue = dai.MessageQueue(maxSize=1, blocking=True)
    message = dai.Buffer()
    message.setSequenceNum(42)
    zero = timedelta(0)
    assert queue.send(message, zero)
    assert not queue.send(dai.Buffer(), zero)
    assert dai.MessageQueue.waitAny([queue], zero)
    assert dai.MessageQueue.getAny({"queue": queue}, zero)["queue"].getSequenceNum() == 42
    assert not dai.MessageQueue.waitAny([queue], zero)
    assert dai.MessageQueue.getAny({"queue": queue}, zero) == {}
    assert queue.get(zero) is None
    queue.send(message)
    assert queue.get(zero).getSequenceNum() == 42


def test_asset_data_copy_survives_replacement():
    asset = dai.Asset("data")
    original = np.arange(64, dtype=np.uint8)
    asset.data = original
    asset.data[0] = 9
    original[0] = 9
    assert asset.data[0] == 9
    snapshot = asset.getData()
    asset.data = np.full(4096, 7, dtype=np.uint8)
    np.testing.assert_array_equal(snapshot, original)
    assert asset.data.shape == (4096,)


def test_image_coordinate_remapping():
    source = dai.ImgFrame()
    source.setSize(640, 480)
    source.setSourceSize(640, 480)
    target = dai.ImgFrame()
    target.setSize(320, 240)
    target.setSourceSize(640, 480)
    transform = dai.ImgTransformation(640, 480)
    transform.addScale(0.5, 0.5)
    target.setTransformation(transform)
    point = dai.Point2f(160, 120, False)
    remapped = target.remapPointFromSource(point)
    assert (remapped.x, remapped.y) == pytest.approx((80, 60))
    restored = target.remapPointToSource(remapped)
    assert (restored.x, restored.y) == pytest.approx((160, 120))
    between = dai.ImgFrame.remapPointBetweenFrames(point, source, target)
    assert (between.x, between.y) == pytest.approx((80, 60))


@pytest.mark.skipif(not hasattr(dai.node, "HostCamera"), reason="OpenCV support is disabled")
def test_host_camera_and_display_connections():
    with dai.Pipeline(False) as pipeline:
        camera = pipeline.create(dai.node.HostCamera)
        display = pipeline.create(dai.node.Display)
        display.setWindowName("binding test")
        camera.out.link(display.input)
        assert display.input.isConnected()
        assert len(pipeline.getConnections()) == 1
        camera.out.unlink(display.input)
        assert not display.input.isConnected()


def test_prepare_mask_preserves_previous_allocation():
    mask = dai.SegmentationMask()
    previous = mask.prepareMask(2, 2)
    previous[:] = [1, 2, 3, 4]
    current = mask.prepareMask(1024, 1024)
    current[:] = 7
    np.testing.assert_array_equal(previous, [1, 2, 3, 4])
    assert mask.getMaskData()[0, 0] == 7

def test_record_configuration_enums():
    config = dai.RecordConfig()
    assert config.state == dai.RecordConfig.RecordReplayState.NONE
    assert config.compressionLevel == dai.RecordConfig.CompressionLevel.DEFAULT
    assert config.replayOnEnd is None
    config.state = dai.RecordConfig.RecordReplayState.RECORD
    config.compressionLevel = dai.RecordConfig.CompressionLevel.FASTEST
    config.replayOnEnd = dai.HolisticReplayOnEnd.STOP
    assert config.state == dai.RecordConfig.RecordReplayState.RECORD
    assert config.compressionLevel == dai.RecordConfig.CompressionLevel.FASTEST
    assert config.replayOnEnd == dai.HolisticReplayOnEnd.STOP
    assert dai.holisticReplayOnEndName(dai.HolisticReplayOnEnd.LOOP) == "loop"
    assert dai.holisticReplayOnEndName(dai.HolisticReplayOnEnd.STOP) == "stop"
    assert dai.holisticReplayOnEndName(dai.HolisticReplayOnEnd.NOTHING) == "nothing"
    assert dai.holisticReplayOnEndFromString(" STOP ") == dai.HolisticReplayOnEnd.STOP
    with pytest.raises(ValueError, match="loop, stop, or nothing"):
        dai.holisticReplayOnEndFromString("sideways")


def test_binary_asset_overloads():
    manager = dai.AssetManager()
    for value in ([1, 2, 3], b"\x01\x02\x03", bytearray([1, 2, 3])):
        # The data keyword distinguishes bytes from existing byte-string paths.
        asset = manager.set("binary", data=value)
        assert bytes(asset.getData()) == b"\x01\x02\x03"
        asset.setData(value)
        assert bytes(asset.data) == b"\x01\x02\x03"


def test_version_construction_and_comparison():
    prerelease = dai.Version(1, 2, 3, dai.Version.PreReleaseType.RC, 2, "build")
    release = dai.Version(1, 2, 3)
    assert prerelease.toStringSemver() == "1.2.3-rc.2"
    assert prerelease.getBuildInfo() == "build"
    assert prerelease < release
    assert prerelease <= release
    assert release >= prerelease
    assert release <= release
    assert release >= release
    assert release.toString() == str(release)
    assert dai.Version(1, 2, 3, "build").getBuildInfo() == "build"


def test_thermal_orientation():
    config = dai.ThermalConfig()
    assert config.imageParams.orientation is None
    config.imageParams.orientation = dai.ThermalImageOrientation.MirrorFlip
    assert config.imageParams.orientation == dai.ThermalImageOrientation.MirrorFlip


def test_camera_control_parameters():
    control = dai.CameraControl()
    control.setManualExposure(1000, 200)
    assert control.expManual.exposureTimeUs == 1000
    assert control.expManual.sensitivityIso == 200
    control.setAutoFocusRegion(1, 2, 30, 40)
    assert (control.afRegion.x, control.afRegion.y, control.afRegion.width, control.afRegion.height) == (1, 2, 30, 40)
    control.setAutoExposureRegion(5, 6, 70, 80)
    assert (control.aeRegion.x, control.aeRegion.y, control.aeRegion.width, control.aeRegion.height) == (5, 6, 70, 80)
    binned = dai.ImgTransformation(8000, 6000)
    binned.addScale(0.5, 0.5)
    control.setAutoFocusRegion(dai.Rect(2179, 2096, 126, 226), binned)
    assert (control.afRegion.x, control.afRegion.y, control.afRegion.width, control.afRegion.height) == (4358, 4192, 252, 452)
    control.setAutoExposureRegion(dai.Rect(0.5, 0.5, 0.25, 0.25), binned)
    assert (control.aeRegion.x, control.aeRegion.y, control.aeRegion.width, control.aeRegion.height) == (4000, 3000, 2000, 1500)
    control.setStrobeExternal(3, 1)


def test_external_frame_sync_role_isolated():
    assert dai.ExternalFrameSyncRole.ISOLATED.value == 2
    assert dai.ExternalFrameSyncRole(2).name == "ISOLATED"


def test_host_node_link_args_is_documented_on_host_node():
    link_args = dai.node.HostNode.__dict__["link_args"]
    assert "process" in link_args.__doc__
    assert list(inspect.signature(link_args).parameters) == ["self", "args"]


def test_host_node_link_args_links_and_checks_types():
    class FrameSink(dai.node.HostNode):
        def build(self, frames):
            return self.link_args(frames)

        def process(self, frame: dai.ImgFrame):
            pass

    class NNDataSink(dai.node.HostNode):
        def build(self, frames):
            return self.link_args(frames)

        def process(self, data: dai.NNData):
            pass

    with dai.Pipeline(False) as pipeline:
        manip = pipeline.create(dai.node.ImageManip)
        manip.setRunOnHost()
        sink = pipeline.create(FrameSink)
        assert sink.build(manip.out) is sink
        assert sink.inputs["frame"].isConnected()
        with pytest.raises(AssertionError, match="Number of arguments"):
            sink.link_args(manip.out, manip.out)
        with pytest.raises(TypeError, match="Input 'data' cannot be linked"):
            pipeline.create(NNDataSink).build(manip.out)


def test_host_node_link_args_supports_all_bound_datatype_enum_classes():
    class TypedSource(dai.node.ThreadedHostNode):
        def __init__(self, dtype_enum):
            super().__init__()
            self.out = self.createOutput(possibleDatatypes=[dai.Node.DatatypeHierarchy(dtype_enum, True)])

        def run(self):
            pass

    checked = []
    beta_ns = getattr(dai, "beta", None)
    for member_name, dtype_enum in dai.DatatypeEnum.__members__.items():
        if dtype_enum == dai.DatatypeEnum.COUNT:
            continue
        msg_cls = getattr(dai, member_name, None)
        if msg_cls is None and beta_ns is not None:
            msg_cls = getattr(beta_ns, member_name, None)
        if not isinstance(msg_cls, type) or not issubclass(msg_cls, dai.ADatatype):
            continue
        checked.append(member_name)

        class Sink(dai.node.HostNode):
            def build(self, src):
                return self.link_args(src)

            def process(self, msg: msg_cls):
                pass

        with dai.Pipeline(False) as pipeline:
            source = pipeline.create(TypedSource, dtype_enum)
            sink = pipeline.create(Sink)
            assert sink.build(source.out) is sink
            assert sink.inputs["msg"].isConnected()

            incompatible_enum = (
                dai.DatatypeEnum.NNData
                if dtype_enum != dai.DatatypeEnum.NNData and not dai.isDatatypeSubclassOf(dtype_enum, dai.DatatypeEnum.NNData)
                else dai.DatatypeEnum.ImgFrame
            )
            if not dai.isDatatypeSubclassOf(dtype_enum, incompatible_enum):
                bad_source = pipeline.create(TypedSource, incompatible_enum)
                with pytest.raises(TypeError, match="Input 'msg' cannot be linked"):
                    pipeline.create(Sink).build(bad_source.out)

    assert "SystemInformationRVC4" in checked
    if beta_ns is not None and hasattr(beta_ns, "Map2D"):
        assert "Map2D" in checked
    assert len(checked) >= 20


def test_host_node_link_args_rejects_invalid_annotations_and_empty_possible_datatypes():
    class EmptySource(dai.node.ThreadedHostNode):
        def __init__(self):
            super().__init__()
            self.out = self.createOutput(possibleDatatypes=[])

        def run(self):
            pass

    class FrameSink(dai.node.HostNode):
        def build(self, src):
            return self.link_args(src)

        def process(self, frame: dai.ImgFrame):
            pass

    AttrCollision = type("name", (), {})
    CountSentinel = type("COUNT", (), {})

    for bad_annotation in (int, AttrCollision, CountSentinel, "ImgFrame", 42):
        class BadSink(dai.node.HostNode):
            def build(self, src):
                return self.link_args(src)

            def process(self, msg: bad_annotation):
                pass

        with dai.Pipeline(False) as pipeline:
            manip = pipeline.create(dai.node.ImageManip)
            manip.setRunOnHost()
            with pytest.raises(TypeError, match="unsupported message type annotation"):
                pipeline.create(BadSink).build(manip.out)

    with dai.Pipeline(False) as pipeline:
        empty_source = pipeline.create(EmptySource)
        with pytest.raises(TypeError, match="Input 'frame' cannot be linked"):
            pipeline.create(FrameSink).build(empty_source.out)


def test_auto_calibration_config_field_names_and_defaults():
    cfg = dai.AutoCalibrationConfig()
    assert cfg.mode == dai.AutoCalibrationConfig.Mode.ON_START
    assert cfg.maxImagesPerRecalibration == 10
    assert not hasattr(cfg, "maxImagesPerReacalibration")
    cfg.mode = dai.AutoCalibrationConfig.Mode.CONTINUOUS
    cfg.maxImagesPerRecalibration = 7
    assert cfg.mode == dai.AutoCalibrationConfig.Mode.CONTINUOUS
    assert cfg.maxImagesPerRecalibration == 7
