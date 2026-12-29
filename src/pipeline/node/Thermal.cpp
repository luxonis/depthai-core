#include "depthai/pipeline/node/Thermal.hpp"

#include <algorithm>
#include <stdexcept>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "spdlog/fmt/fmt.h"

namespace dai {
namespace node {

Thermal::Thermal(std::unique_ptr<Properties> props) : DeviceNodeCRTP<DeviceNode, Thermal, ThermalProperties>(std::move(props)) {}

Thermal::Properties& Thermal::getProperties() {
    if(initialConfig->ffcParams.triggerFFC.value_or(false) || initialConfig->fscParams.action.has_value()) {
        throw std::invalid_argument("Thermal: ffcParams.triggerFFC and fscParams.action are commands: send them to inputConfig, not in initialConfig");
    }
    properties.initialConfig = *initialConfig;
    return properties;
}

void Thermal::setFps(float fps) {
    properties.fps = fps;
}

std::shared_ptr<Thermal> Thermal::build(CameraBoardSocket boardSocket, float fps) {
    if(isBuilt) {
        throw std::runtime_error("Thermal node is already built");
    }
    if(!device) {
        throw std::runtime_error("Device pointer is not valid");
    }

    std::vector<CameraBoardSocket> usedSockets;
    for(const auto& node : getParentPipeline().getAllNodes()) {
        auto other = std::dynamic_pointer_cast<Thermal>(node);
        if(other && other.get() != this && other->isBuilt && other->device == device) usedSockets.push_back(other->properties.boardSocket);
    }
    const auto inUse = [&usedSockets](CameraBoardSocket socket) { return std::find(usedSockets.begin(), usedSockets.end(), socket) != usedSockets.end(); };

    auto cameraFeatures = device->getConnectedCameraFeatures();
    bool found = false;
    if(boardSocket == CameraBoardSocket::AUTO) {
        std::vector<CameraBoardSocket> defaultSockets = {CameraBoardSocket::CAM_E};
        for(const auto& cf : cameraFeatures) defaultSockets.push_back(cf.socket);
        for(auto socket : defaultSockets) {
            if(inUse(socket)) continue;
            for(const auto& cf : cameraFeatures) {
                if(cf.socket == socket) {
                    for(const auto& sensorType : cf.supportedTypes) {
                        if(sensorType == CameraSensorType::THERMAL) {
                            found = true;
                            break;
                        }
                    }
                }
            }
            if(found) {
                boardSocket = socket;
                break;
            }
        }
        if(!found && !usedSockets.empty()) {
            throw std::runtime_error("Thermal: every thermal camera of the device is already used by another Thermal node of the pipeline");
        }
    } else {  // Try to find the manually specified socket and verify it has a thermal sensor
        if(inUse(boardSocket)) {
            throw std::runtime_error(fmt::format("Thermal: socket {} is already used by another Thermal node of the pipeline", toString(boardSocket)));
        }
        for(const auto& cf : cameraFeatures) {
            if(cf.socket == boardSocket) {
                if(std::find(cf.supportedTypes.begin(), cf.supportedTypes.end(), CameraSensorType::THERMAL) == cf.supportedTypes.end()) {
                    throw std::runtime_error(fmt::format("Camera on socket {} doesn't have a thermal sensor.", (int)boardSocket));
                }
                found = true;
                break;
            }
        }
    }

    if(!found) {
        throw std::runtime_error("Camera socket not found on the connected device");
    }

    properties.boardSocket = boardSocket;
    properties.fps = fps;
    isBuilt = true;
    return std::static_pointer_cast<Thermal>(shared_from_this());
}

void Thermal::buildStage1() {
    const bool rawUsed = !raw.getConnections().empty() || !raw.getQueueConnections().empty();
    if(rawUsed && device && device->getPlatform() == Platform::RVC2) {
        throw std::runtime_error("Thermal: the raw output is RVC4 only, RVC2 thermal cameras have no raw frames");
    }
}

CameraBoardSocket Thermal::getBoardSocket() const {
    if(!isBuilt) {
        throw std::runtime_error("Thermal node must be built before calling getBoardSocket()");
    }
    return properties.boardSocket;
}

}  // namespace node
}  // namespace dai
