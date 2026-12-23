import depthai as dai
import sys

from pathlib import Path
installExamplesStr = Path(__file__).absolute().parents[1] / 'install_requirements.py --install_rerun'
try:
    import rerun as rr
except ImportError:
    sys.exit("Critical dependency missing: Rerun. Please install it using the command: '{} {}' and then rerun the script.".format(sys.executable, installExamplesStr))

import cv2

class RerunNode(dai.node.ThreadedHostNode):
    def __init__(self):
        dai.node.ThreadedHostNode.__init__(self)
        self.inputPose = dai.Node.Input(self)
        self.inputImg = dai.Node.Input(self)
        self.inputObstaclePCL = dai.Node.Input(self)
        self.inputGroundPCL = dai.Node.Input(self)
        self.inputGrid = dai.Node.Input(self)
        self.positions = []
        self.fx = 400.0
        self.fy = 400.0
        self.intrinsicsSet = False
        self.matchFrames = False

    def matchFrameTimestamps(self):
        self.matchFrames = True
        self.inputPose.setBlocking(False)
        self.inputImg.setBlocking(False)
        self.inputPose.setMaxSize(8)
        self.inputImg.setMaxSize(8)

    def getFocalLengthFromImage(self, imgFrame):
        p = self.getParentPipeline()
        calibHandler = p.getDefaultDevice().getCalibration()
        intrinsics = calibHandler.getCameraIntrinsics(dai.CameraBoardSocket(imgFrame.getInstanceNum()), imgFrame.getWidth(), imgFrame.getHeight())
        self.fx = intrinsics[0][0]
        self.fy = intrinsics[1][1]
        self.intrinsicsSet = True


    def run(self):
        rr.init("", spawn=True)
        rr.log("world", rr.ViewCoordinates.FLU)
        rr.log("world/ground", rr.Boxes3D(half_sizes=[3.0, 3.0, 0.00001])) 
        poseData = imgFrame = None
        while self.mainLoop():
            if poseData is None:
                poseData = self.inputPose.get()
            if imgFrame is None:
                imgFrame = self.inputImg.get()
            if poseData is None or imgFrame is None:
                break
            if self.matchFrames:
                poseKey = (poseData.getTimestamp(), poseData.getSequenceNum())
                imageKey = (imgFrame.getTimestamp(dai.CameraExposureOffset.MIDDLE), imgFrame.getSequenceNum())
                if poseKey < imageKey:
                    poseData = None
                    continue
                if imageKey < poseKey:
                    imgFrame = None
                    continue
            if not self.intrinsicsSet:
                self.getFocalLengthFromImage(imgFrame)
            pclObstData = self.inputObstaclePCL.tryGet()
            pclGrndData = self.inputGroundPCL.tryGet()
            mapData = self.inputGrid.tryGet()
            if poseData is not None:
                trans = poseData.getTranslation()
                quat = poseData.getQuaternion()
                position = rr.datatypes.Vec3D([trans.x, trans.y, trans.z])
                rr.log("world/camera", rr.Transform3D(translation=position, rotation=rr.datatypes.Quaternion(xyzw=[quat.qx, quat.qy, quat.qz, quat.qw])))
                self.positions.append(position)
                lineStrip = rr.components.LineStrip3D(self.positions)
                rr.log("world/trajectory", rr.LineStrips3D(lineStrip))
                rr.log("world/camera/image", rr.Pinhole(resolution=[imgFrame.getWidth(), imgFrame.getHeight()], focal_length=[self.fx, self.fy], camera_xyz=rr.ViewCoordinates.FLU))
                img = imgFrame.getCvFrame()
                img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                rr.log("world/camera/image/rgb", rr.Image(img))
                if pclObstData is not None:
                    points, colors = pclObstData.getPointsRGB()
                    rr.log("world/obstacle_pcl", rr.Points3D(points, colors=colors, radii=[0.01]))
                if pclGrndData is not None:
                    points, colors = pclGrndData.getPointsRGB()
                    rr.log("world/ground_pcl", rr.Points3D(points, colors=colors, radii=[0.01]))
                if mapData is not None:
                    rr.log("map", rr.Image(mapData.map.getCvFrame()))
            poseData = imgFrame = None
