// OG01 (OG01A1B mono, OG01A10 color) replaces the OV9282/OV9782 on RVC2. MonoCamera and ColorCamera
// keep their OV9282/OV9782 resolutions on it: THE_800_P and THE_720_P are centered crops of the
// 1280x1024 sensor, THE_400_P of the 2x2 binned 640x512. The test passes without an OG01 connected.
#include <chrono>
#include <iostream>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

struct Size {
    int width;
    int height;
};

bool isOg01(const dai::CameraFeatures& features) {
    return features.sensorName.rfind("OG01", 0) == 0;
}

bool hasConfig(const dai::CameraFeatures& features, int width, int height) {
    for(const auto& config : features.configs) {
        if(config.width == width && config.height == height) return true;
    }
    return false;
}

// Streams one MonoCamera or ColorCamera at the given resolution and checks the size of 5 frames
bool checkResolution(dai::Device& device, const dai::CameraFeatures& features, bool mono, int resolutionIndex) {
    const Size sizes[] = {{1280, 800}, {1280, 720}, {640, 400}};
    const auto expected = sizes[resolutionIndex];

    dai::Pipeline pipeline;
    auto xout = pipeline.create<dai::node::XLinkOut>();
    xout->setStreamName("frames");
    if(mono) {
        const dai::MonoCameraProperties::SensorResolution resolutions[] = {dai::MonoCameraProperties::SensorResolution::THE_800_P,
                                                                           dai::MonoCameraProperties::SensorResolution::THE_720_P,
                                                                           dai::MonoCameraProperties::SensorResolution::THE_400_P};
        auto cam = pipeline.create<dai::node::MonoCamera>();
        cam->setBoardSocket(features.socket);
        cam->setResolution(resolutions[resolutionIndex]);
        cam->out.link(xout->input);
    } else {
        if(expected.height == 400) return true;  // ColorCamera has no 400p
        const dai::ColorCameraProperties::SensorResolution resolutions[] = {dai::ColorCameraProperties::SensorResolution::THE_800_P,
                                                                            dai::ColorCameraProperties::SensorResolution::THE_720_P};
        auto cam = pipeline.create<dai::node::ColorCamera>();
        cam->setBoardSocket(features.socket);
        cam->setResolution(resolutions[resolutionIndex]);
        cam->isp.link(xout->input);
    }

    device.startPipeline(pipeline);
    auto queue = device.getOutputQueue("frames", 4, false);
    for(int i = 0; i < 5; i++) {
        bool timedOut = false;
        auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
        if(timedOut || !frame) {
            std::cout << features.sensorName << " on " << features.socket << ": no frame at " << expected.width << "x" << expected.height << std::endl;
            return false;
        }
        if(static_cast<int>(frame->getWidth()) != expected.width || static_cast<int>(frame->getHeight()) != expected.height) {
            std::cout << features.sensorName << " on " << features.socket << ": got " << frame->getWidth() << "x" << frame->getHeight() << ", expected "
                      << expected.width << "x" << expected.height << std::endl;
            return false;
        }
    }
    return true;
}

}  // namespace

int main() {
    std::vector<dai::CameraFeatures> og01s;
    {
        dai::Device device;
        for(const auto& features : device.getConnectedCameraFeatures()) {
            if(isOg01(features)) og01s.push_back(features);
        }
    }
    if(og01s.empty()) {
        std::cout << "No OG01 connected, nothing to test" << std::endl;
        return 0;
    }

    bool ok = true;
    for(const auto& features : og01s) {
        // The full sensor and the binned mode stay available for the Camera node
        if(!hasConfig(features, 1280, 1024) || !hasConfig(features, 640, 512)) {
            std::cout << features.sensorName << " on " << features.socket << ": 1280x1024 or 640x512 config missing" << std::endl;
            ok = false;
        }
        const bool mono = features.sensorName == "OG01A1B";
        for(int resolutionIndex = 0; resolutionIndex < 3; resolutionIndex++) {
            dai::Device device;
            ok = checkResolution(device, features, mono, resolutionIndex) && ok;
        }
    }
    return ok ? 0 : 1;
}
