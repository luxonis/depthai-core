import depthai as dai

transformable_message_types = [
    dai.AprilTags,
    dai.ImgDetections,
    dai.PointCloudData,
    dai.SegmentationMask,
    dai.SpatialImgDetections,
    dai.Tracklets,
]


def test_transformable_messages_are_instances_of_both_bases():
    for message_type in transformable_message_types:
        message = message_type()
        assert isinstance(message, dai.Buffer)
        assert isinstance(message, dai.Transformable)


def test_buffer_methods_are_inherited_by_derived_messages():
    timestamp = dai.Buffer().getTimestamp()
    device_timestamp = dai.Buffer().getTimestampDevice()
    system_timestamp = dai.Buffer().getTimestampSystem()

    for message_type in [
        dai.AprilTags,
        dai.EncodedFrame,
        dai.ImgAnnotations,
        dai.ImgDetections,
        dai.MessageGroup,
        dai.NNData,
        dai.PipelineEvent,
        dai.PipelineState,
        dai.PointCloudData,
        dai.SegmentationMask,
        dai.SpatialImgDetections,
        dai.SpatialLocationCalculatorData,
        dai.TrackedFeatures,
        dai.Tracklets,
    ]:
        message = message_type()
        message.setTimestamp(timestamp)
        message.setTimestampDevice(device_timestamp)
        message.setTimestampSystem(system_timestamp)
        message.setSequenceNum(42)

        assert message.getTimestamp() == timestamp
        assert message.getTimestampDevice() == device_timestamp
        assert message.getTimestampSystem() == system_timestamp
        assert message.getSequenceNum() == 42

def test_imgframe_keeps_timestamp_overloads():
    frame = dai.ImgFrame()

    assert frame.getTimestamp(dai.CameraExposureOffset.END) == frame.getTimestamp()
    assert frame.getTimestampDevice(dai.CameraExposureOffset.END) == frame.getTimestampDevice()
    assert frame.getTimestampSystem(dai.CameraExposureOffset.END) == frame.getTimestampSystem()


def test_with_host_nodes():
    import time
    class MyCustomMessage(dai.Buffer):
        def __init__(self, num):
            super().__init__()
            self.test_field = num


    class TestSource(dai.node.ThreadedHostNode):
        def __init__(self):
            super().__init__()
            self.output = self.createOutput()

        def run(self):
            for i in range(10):
                buffer = MyCustomMessage(i)
                self.output.send(buffer)
                time.sleep(0.01)
    class TestSink(dai.node.HostNode):
        def __init__(self, input):
            dai.node.HostNode.__init__(self)
            self.received = []
            self.link_args(input)

        def process(self, buffer):
            # An exception here only stops the pipeline, so the test asserts after wait().
            self.received.append(buffer.test_field)
            if len(self.received) == 10:
                self.stopPipeline()


    with dai.Pipeline(False) as p:
        source = p.create(TestSource)
        sink = p.create(TestSink, source.output)
        one_is_correct = False
        for n in p.getAllNodes():
            if isinstance(n, TestSink):
                one_is_correct = True
        assert one_is_correct
        p.start()
        p.wait()
        assert sink.received == list(range(10))
        

test_with_host_nodes()
