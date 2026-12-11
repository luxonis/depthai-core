"""Performance benchmarks of the StereoDepth node."""

from dataclasses import dataclass
from typing import Tuple

import depthai as dai

from base import PerformanceBenchmark


@dataclass
class StereoDepthBenchmark(PerformanceBenchmark):
    """StereoDepth fed by the cameras CAM_B and CAM_C; measures the ``depth`` output."""

    node = "StereoDepth"

    resolution: Tuple[int, int] = (640, 400)
    fps: float = 30.0
    preset: dai.node.StereoDepth.PresetMode = dai.node.StereoDepth.PresetMode.DEFAULT
    subpixel: bool = False
    left_right_check: bool = True
    extended_disparity: bool = False

    def create_output(self, pipeline: dai.Pipeline) -> dai.Node.Output:
        left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        stereo = pipeline.create(dai.node.StereoDepth).build(
            left.requestOutput(self.resolution, fps=self.fps),
            right.requestOutput(self.resolution, fps=self.fps),
            presetMode=self.preset,
        )
        stereo.setSubpixel(self.subpixel)
        stereo.setLeftRightCheck(self.left_right_check)
        stereo.setExtendedDisparity(self.extended_disparity)
        return stereo.depth


BENCHMARKS = {
    "stereo_400p": StereoDepthBenchmark(resolution=(640, 400)),
    "stereo_800p": StereoDepthBenchmark(resolution=(1280, 800)),
    "stereo_800p_subpixel": StereoDepthBenchmark(resolution=(1280, 800), subpixel=True),
}
