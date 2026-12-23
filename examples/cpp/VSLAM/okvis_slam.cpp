#include "depthai/depthai.hpp"
#include "depthai/okvis/OkvisSLAM.hpp"
#include "rerun_node.hpp"

int main() {
    dai::Pipeline pipeline;
    int fps = 60;
    int width = 640;
    int height = 400;

    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::nullopt, fps);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::nullopt, fps);
    for(auto& cam : {left, right}) cam->initialControl.setAutoExposureLimit(std::chrono::microseconds(2000));
    auto imu = pipeline.create<dai::node::IMU>();
    auto slam = pipeline.create<dai::node::OkvisSLAM>();

    auto rerun = pipeline.create<RerunNode>();
    rerun->matchFrameTimestamps();
    imu->enableIMUSensor({dai::IMUSensor::ACCELEROMETER_RAW, dai::IMUSensor::GYROSCOPE_RAW}, 200);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);

    left->requestOutput(std::make_pair(width, height))->link(slam->left);
    right->requestOutput(std::make_pair(width, height))->link(slam->right);
    imu->out.link(slam->imu);
    slam->transform.link(rerun->inputOdom);
    slam->passthrough.link(rerun->inputImg);

    pipeline.start();
    pipeline.wait();
}
