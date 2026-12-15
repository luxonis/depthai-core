#include "depthai/pipeline/node/Camera.hpp"

#include <stdexcept>

#include "depthai/pipeline/Pipeline.hpp"
#include "utility/RecordReplayImpl.hpp"

namespace dai::node {

std::shared_ptr<Camera> Camera::build(CameraBoardSocket boardSocket, ReplayVideo& replay) {
    auto cam = build(boardSocket);
    cam->setMockIsp(replay);
    return cam;
}

std::shared_ptr<Camera> Camera::build(ReplayVideo& replay) {
    auto cam = build(CameraBoardSocket::AUTO);
    cam->setMockIsp(replay);
    return cam;
}

Camera& Camera::setMockIsp(ReplayVideo& replay) {
    if(!replay.getReplayVideoFile().empty()) {
        auto [width, height] = replay.getSize();
        double fps = (double)replay.getFps();
        if(width <= 0 || height <= 0) {
            const auto& [vidWidth, vidHeight, vidFps] = utility::getVideoSize(replay.getReplayVideoFile().string());
            width = vidWidth;
            height = vidHeight;
            fps = vidFps;
        }
        properties.mockIspWidth = width;
        properties.mockIspHeight = height;
        properties.mockIspFps = fps;

        auto mockDevice = device ? device : getParentPipeline().getDefaultDevice();
        if(mockDevice) {
            if(mockDevice->getPlatform() == Platform::RVC2) {
                replay.setOutFrameType(ImgFrame::Type::YUV420p);
            } else {
                replay.setOutFrameType(ImgFrame::Type::NV12);
            }
        }

        replay.out.link(mockIsp);
    } else {
        throw std::runtime_error("ReplayVideo video path not set");
    }
    return *this;
}

}  // namespace dai::node
