#include "depthai/pipeline/node/Thermal.hpp"

#include <stdexcept>

#include "depthai/device/Device.hpp"
#include "spdlog/fmt/fmt.h"

namespace dai {
namespace node {

Thermal::Thermal(std::unique_ptr<Properties> props) : DeviceNodeCRTP<DeviceNode, Thermal, ThermalProperties>(std::move(props)) {}

Thermal::Properties& Thermal::getProperties() {
    // In the initial config a command would run again at every pipeline start (STORE records a new flat scene correction)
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

    auto cameraFeatures = device->getConnectedCameraFeatures();
    bool found = false;
    if(boardSocket == CameraBoardSocket::AUTO) {
        // CAM_E first (OAK-T), then any socket with a thermal sensor
        std::vector<CameraBoardSocket> defaultSockets = {CameraBoardSocket::CAM_E};
        for(const auto& cf : cameraFeatures) defaultSockets.push_back(cf.socket);
        for(auto socket : defaultSockets) {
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
    } else {  // Try to find the manually specified socket and verify it has a thermal sensor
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

CameraBoardSocket Thermal::getBoardSocket() const {
    if(!isBuilt) {
        throw std::runtime_error("Thermal node must be built before calling getBoardSocket()");
    }
    return properties.boardSocket;
}

}  // namespace node
}  // namespace dai
