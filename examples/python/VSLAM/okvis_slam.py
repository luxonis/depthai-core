import time
import depthai as dai
from rerun_node import RerunNode

with dai.Pipeline() as p:
    fps = 60
    width = 640
    height = 400
    left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B, sensorFps=fps)
    right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C, sensorFps=fps)
    for cam in (left, right):
        cam.initialControl.setAutoExposureLimit(2000)
    imu = p.create(dai.node.IMU)
    slam = p.create(dai.node.OkvisSLAM)

    rerunViewer = p.create(RerunNode)
    rerunViewer.matchFrameTimestamps()
    imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], 200)
    imu.setBatchReportThreshold(1)
    imu.setMaxBatchReports(10)

    left.requestOutput((width, height)).link(slam.left)
    right.requestOutput((width, height)).link(slam.right)
    imu.out.link(slam.imu)
    slam.passthrough.link(rerunViewer.inputImg)
    slam.transform.link(rerunViewer.inputPose)
    p.start()
    while p.isRunning():
        time.sleep(0.01)
