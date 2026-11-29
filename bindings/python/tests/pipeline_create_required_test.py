import pytest

import depthai as dai


class DummyThreadedHostNode(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.out = self.createOutput()

    def run(self):
        while self.mainLoop():
            pass


class DummyHostNode(dai.node.HostNode):
    def __init__(self):
        super().__init__()

    def process(self):
        pass


class ParentWithChildFromCreate(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.child = self.getParentPipeline().create(DummyThreadedHostNode)

    def run(self):
        pass


class ParentWithDirectChild(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.child = DummyThreadedHostNode()

    def run(self):
        pass


class NodeWithArgument(dai.node.ThreadedHostNode):
    def __init__(self, value):
        super().__init__()
        self.value = value

    def run(self):
        pass


@pytest.mark.parametrize("node_class", [DummyThreadedHostNode, DummyHostNode])
def test_direct_host_node_construction_raises(node_class):
    with dai.Pipeline(False) as pipeline:
        with pytest.raises(TypeError, match=r"pipeline\.create"):
            node_class()
        assert len(pipeline.getAllNodes()) == 0


def test_direct_host_node_construction_without_pipeline_raises():
    with pytest.raises(TypeError, match=r"pipeline\.create"):
        DummyThreadedHostNode()


def test_direct_device_node_construction_raises():
    with dai.Pipeline(False) as pipeline:
        with pytest.raises(TypeError, match=r"pipeline\.create\(depthai\.node\.ColorCamera\)"):
            dai.node.ColorCamera()
        with pytest.raises(TypeError, match=r"pipeline\.create\(depthai\.node\.StereoDepth\)"):
            dai.node.StereoDepth(True)
        with pytest.raises(TypeError, match=r"pipeline\.create\(depthai\.node\.Camera\)"):
            dai.node.Camera()
        assert len(pipeline.getAllNodes()) == 0


@pytest.mark.skipif(not hasattr(dai.node, "Display"), reason="OpenCV support is disabled")
def test_display_window_name_is_set_after_pipeline_create():
    with dai.Pipeline(False) as pipeline:
        with pytest.raises(TypeError, match=r"pipeline\.create\(depthai\.node\.Display\)"):
            dai.node.Display("window")
        display = pipeline.create(dai.node.Display)
        assert display.getWindowName() == "Display"
        display.setWindowName("window")
        assert display.getWindowName() == "window"
        assert len(pipeline.getAllNodes()) == 1


@pytest.mark.skipif(not hasattr(dai.node, "Display"), reason="OpenCV support is disabled")
def test_display_window_name_can_not_change_while_running():
    with dai.Pipeline(False) as pipeline:
        display = pipeline.create(dai.node.Display)
        pipeline.start()
        with pytest.raises(RuntimeError, match="before the pipeline starts"):
            display.setWindowName("window")
        assert display.getWindowName() == "Display"


def test_pipeline_create_host_node_in_context_manager():
    with dai.Pipeline(False) as pipeline:
        node = pipeline.create(DummyThreadedHostNode)
        assert node.getParentPipeline() is not None
        assert len(pipeline.getAllNodes()) == 1


def test_pipeline_create_passes_arguments_to_host_node():
    pipeline = dai.Pipeline(False)
    node = pipeline.create(NodeWithArgument, 42)
    assert node.value == 42


def test_pipeline_create_host_node_that_creates_child_with_pipeline_create():
    pipeline = dai.Pipeline(False)
    parent = pipeline.create(ParentWithChildFromCreate)
    assert isinstance(parent.child, DummyThreadedHostNode)
    assert len(pipeline.getAllNodes()) == 2


def test_direct_child_construction_inside_pipeline_create_raises():
    pipeline = dai.Pipeline(False)
    with pytest.raises(TypeError, match=r"pipeline\.create"):
        pipeline.create(ParentWithDirectChild)
