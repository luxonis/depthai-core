"""Performance benchmarks of the NeuralDepth node."""

from dataclasses import dataclass

import depthai as dai

from base import PerformanceBenchmark


@dataclass
class NeuralDepthBenchmark(PerformanceBenchmark):
    """NeuralDepth fed by the cameras CAM_B and CAM_C; measures the ``depth`` output."""

    node = "NeuralDepth"
    platforms = ("RVC4",)

    model: dai.DeviceModelZoo = dai.DeviceModelZoo.NEURAL_DEPTH_SMALL
    fps: float = 30.0

    def create_output(self, pipeline: dai.Pipeline) -> dai.Node.Output:
        left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B, sensorFps=self.fps)
        right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C, sensorFps=self.fps)
        neural_depth = pipeline.create(dai.node.NeuralDepth).build(
            left.requestFullResolutionOutput(),
            right.requestFullResolutionOutput(),
            self.model,
        )
        return neural_depth.depth


BENCHMARKS = {
    "neural_depth_nano": NeuralDepthBenchmark(model=dai.DeviceModelZoo.NEURAL_DEPTH_NANO),
    "neural_depth_small": NeuralDepthBenchmark(model=dai.DeviceModelZoo.NEURAL_DEPTH_SMALL),
    "neural_depth_medium": NeuralDepthBenchmark(model=dai.DeviceModelZoo.NEURAL_DEPTH_MEDIUM),
    "neural_depth_large": NeuralDepthBenchmark(model=dai.DeviceModelZoo.NEURAL_DEPTH_LARGE),
}
