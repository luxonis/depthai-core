#include "depthai/pipeline/node/Camera.hpp"

// std
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

// depthai
#include <algorithm>
#include <cctype>
#include <filesystem>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/utility/ReplayCache.hpp"

// depthai internal utilities
#include "utility/ErrorMacros.hpp"
#include "utility/RecordReplayImpl.hpp"
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "opencv/ReplayInternal.hpp"
#endif

namespace dai {
namespace node {

class Camera::Impl {
   public:
    struct OutputRequest {
        int32_t id{};
        ImgFrameCapability capability;
        bool onHost{false};
    };

    int32_t nextOutputRequestId = 0;
    std::optional<CameraBoardSocket> absentReplaySocket;

    std::vector<OutputRequest> outputRequests;

    Node::Output* requestOutput(Camera& parent, const Capability& genericCapability, bool onHost) {
        if(!parent.isBuilt) {
            throw std::runtime_error("Camera node must be built before requesting outputs from it");
        }

        if(const auto* capability = ImgFrameCapability::get(genericCapability)) {
            const auto requestId = nextOutputRequestId;
            outputRequests.push_back({requestId, *capability, onHost});
            ++nextOutputRequestId;
            parent.properties.outputRequests.push_back(*capability);
            return &parent.dynamicOutputs[std::to_string(requestId)];
        }
        return nullptr;
    }

    void buildStage1(Camera& parent) {
        if(absentReplaySocket) {
            throw std::runtime_error("Camera socket " + dai::toString(*absentReplaySocket) + " is not connected");
        }
        size_t numUnconnectedOutputs = 0;
        for(const auto& outputRequest : outputRequests) {
            bool hasQueue = !parent.dynamicOutputs[std::to_string(outputRequest.id)].getQueueConnections().empty();
            bool hasConnections = !parent.dynamicOutputs[std::to_string(outputRequest.id)].getConnections().empty();
            if(!hasQueue && !hasConnections) {
                ++numUnconnectedOutputs;
            }
        }

        DAI_CHECK_V(numUnconnectedOutputs == 0,
                    "Always call output->createOutputQueue() or output->link(*) after calling dai::node::Camera::requestOutput(). There is(are) {} requested "
                    "Camera output(s) with no connected inputs or created output queues.",
                    numUnconnectedOutputs);
    }
};

Camera::Camera() : pimpl(spimpl::make_impl<Impl>()) {}

Camera::Camera(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, Camera, CameraProperties>(std::move(props)), initialControl(properties.initialControl), pimpl(spimpl::make_impl<Impl>()) {}

Camera::Camera(std::shared_ptr<Device>& defaultDevice)
    : DeviceNodeCRTP<DeviceNode, Camera, CameraProperties>(defaultDevice), pimpl(spimpl::make_impl<Impl>()) {}

std::shared_ptr<Camera> Camera::build(CameraBoardSocket boardSocket,
                                      const std::optional<std::pair<uint32_t, uint32_t>>& sensorResolution,
                                      std::optional<float> sensorFps) {
    if(isBuilt) {
        throw std::runtime_error("Camera node is already built");
    }
    if(!device) {
        throw std::runtime_error("Device pointer is not valid");
    }

    auto cameraFeaturesVector = device->getConnectedCameraFeatures();
    // First handle the case if the boardSocket is set to AUTO
    if(boardSocket == CameraBoardSocket::AUTO) {
        auto defaultSockets = {CameraBoardSocket::CAM_A, CameraBoardSocket::CAM_B, CameraBoardSocket::CAM_C};
        for(auto socket : defaultSockets) {
            bool found = false;
            for(const auto& cf : cameraFeaturesVector) {
                if(cf.socket == socket) {
                    found = true;
                    break;
                }
            }
            if(found) {
                boardSocket = socket;
                break;
            }
        }
    }

    // Check if the board socket is valid
    bool found = false;
    for(const auto& cf : cameraFeaturesVector) {
        if(cf.socket == boardSocket) {
            found = true;
            cameraFeatures = cf;
            break;
        }
    }
    auto fps = sensorFps.value_or(-1.0f);
    // Check if the sensor resolution is valid, if specified
    if(sensorResolution.has_value()) {
        if(static_cast<int32_t>(sensorResolution->first) > cameraFeatures.width || static_cast<int32_t>(sensorResolution->second) > cameraFeatures.height) {
            throw std::runtime_error("Invalid sensor resolution specified, maximum supported resolution is " + std::to_string(cameraFeatures.width) + "x"
                                     + std::to_string(cameraFeatures.height));
        }
        found = false;
        for(const auto& config : cameraFeatures.configs) {
            auto signedWidth = static_cast<int32_t>(sensorResolution->first);
            auto signedHeight = static_cast<int32_t>(sensorResolution->second);
            if(config.width == signedWidth && config.height == signedHeight) {
                found = true;
                properties.resolutionWidth = signedWidth;
                properties.resolutionHeight = signedHeight;
                if(fps > config.maxFps || (fps < config.minFps && fps != -1.0f)) {
                    throw std::runtime_error("Invalid sensor FPS specified, supported range is " + std::to_string(config.minFps) + " - "
                                             + std::to_string(config.maxFps));
                }
                break;
            }
        }
        if(!found) {
            throw std::runtime_error(
                "Invalid sensor resolution specified - check the supported resolutions for the connected device with device.getConnectedCameraFeatures()");
        }
    }

    if(fps != -1.0f) {
        properties.fps = fps;
    }

    if(!found) {
        throw std::runtime_error("Camera socket not found on the connected device");
    }

    properties.boardSocket = boardSocket;
    isBuilt = true;
    return std::static_pointer_cast<Camera>(shared_from_this());
}
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
std::shared_ptr<Camera> Camera::build(CameraBoardSocket boardSocket, ReplayVideo& replay) {
    const auto device = getDevice();
    if(!device) throw std::runtime_error("Device pointer is not valid");
    bool connected = false;
    for(const auto socket : device->getConnectedCameras()) {
        if(socket == boardSocket) connected = true;
    }
    // A socket that is not connected must fail at pipeline.start(), naming the socket.
    // build(socket) throws "socket not found" before start, which is a different error.
    if(!connected) {
        properties.boardSocket = boardSocket;
        isBuilt = true;
        pimpl->absentReplaySocket = boardSocket;
        setMockIsp(replay);
        return std::static_pointer_cast<Camera>(shared_from_this());
    }
    auto cam = build(boardSocket);
    cam->setMockIsp(replay);
    return cam;
}

std::shared_ptr<Camera> Camera::build(ReplayVideo& replay) {
    auto cam = build(CameraBoardSocket::AUTO);
    cam->setMockIsp(replay);
    return cam;
}
#endif

Camera::Properties& Camera::getProperties() {
    properties.initialControl = initialControl;
    return properties;
}

// Get current board socket
CameraBoardSocket Camera::getBoardSocket() const {
    if(!isBuilt) {
        throw std::runtime_error("Camera node must be built before calling getBoardSocket()");
    }
    return properties.boardSocket;
}

uint32_t Camera::getMaxWidth() const {
    if(!isBuilt) {
        throw std::runtime_error("Camera node must be built before calling getMaxWidth()");
    }
    return properties.resolutionWidth > 0 ? properties.resolutionWidth : cameraFeatures.width;
}

uint32_t Camera::getMaxHeight() const {
    if(!isBuilt) {
        throw std::runtime_error("Camera node must be built before calling getMaxHeight()");
    }
    return properties.resolutionHeight > 0 ? properties.resolutionHeight : cameraFeatures.height;
}

Node::Output* Camera::requestFullResolutionOutput(std::optional<ImgFrame::Type> type, std::optional<float> fps, bool useHighestResolution) {
    if(!isBuilt) {
        throw std::runtime_error("Camera node must be built before requesting outputs from it");
    }
    if(!device) {
        throw std::runtime_error("Invalid device pointer");
    }

    ImgFrameCapability cap;
    if(useHighestResolution) {
        cap.size.fixed({cameraFeatures.width, cameraFeatures.height});
    } else {
        int32_t maxWidth = 0;
        int32_t maxHeight = 0;
        // Loop over all the configs and find the highest resolution that is not higher than 5000x4000
        for(const auto& config : cameraFeatures.configs) {
            // Only consider the full FOV configurations
            auto denormalizedFov = config.fov.denormalize(cameraFeatures.width, cameraFeatures.height);
            if((static_cast<int>(denormalizedFov.width) != cameraFeatures.width) || (static_cast<int>(denormalizedFov.height) != cameraFeatures.height)
               || denormalizedFov.x != 0 || denormalizedFov.y != 0) {
                continue;
            }
            if(config.width <= 5000 && config.height <= 4000) {
                if(config.width > maxWidth || config.height > maxHeight) {
                    maxWidth = config.width;
                    maxHeight = config.height;
                }
            }
        }
        if(maxWidth == 0 || maxHeight == 0) {
            throw std::runtime_error("No valid full resolution configuration found for the connected camera");
        }
        cap.size.fixed({maxWidth, maxHeight});
    }
    if(fps.has_value()) {
        cap.fps.fixed(fps.value());
    }
    cap.type = type;
    return pimpl->requestOutput(*this, cap, false);
}

Node::Output* Camera::requestOutput(const std::pair<uint32_t, uint32_t>& size,
                                    std::optional<ImgFrame::Type> type,
                                    ImgResizeMode resizeMode,
                                    std::optional<float> fps,
                                    std::optional<bool> enableUndistortion,
                                    std::optional<float> alphaScaling) {
    ImgFrameCapability cap;
    cap.size.fixed(size);

    if(fps.has_value()) {
        cap.fps.fixed(fps.value());
    }

    cap.type = type;
    cap.resizeMode = resizeMode;
    if(alphaScaling.has_value()) {
        if(alphaScaling.value() < 0.0f || alphaScaling.value() > 1.0f) {
            throw std::runtime_error("alphaScaling must be between 0.0 and 1.0");
        }
        cap.enableUndistortion = true;

    } else {
        cap.enableUndistortion = enableUndistortion;
    }
    cap.alphaScaling = alphaScaling;
    return pimpl->requestOutput(*this, cap, false);
}

Node::Output* Camera::requestIspOutput(std::optional<float> fps) {
    ImgFrameCapability cap;

    if(fps.has_value()) {
        cap.fps.fixed(fps.value());
    }

    cap.type = std::nullopt;
    cap.enableUndistortion = false;
    cap.ispOutput = true;
    return pimpl->requestOutput(*this, cap, false);
}

Node::Output* Camera::requestOutput(const Capability& capability, bool onHost) {
    return pimpl->requestOutput(*this, capability, onHost);
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
namespace {

bool replayPathIsArchive(const std::filesystem::path& path) {
    auto filename = path.filename().string();
    std::transform(filename.begin(), filename.end(), filename.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return filename.size() >= 4 && (filename.find(".tar") != std::string::npos || filename.find(".tgz") != std::string::npos);
}

}  // namespace

Camera& Camera::setMockIsp(ReplayVideo& replay) {
    const auto source = replay.getReplayVideoFile();
    if(source.empty()) {
        throw std::runtime_error("ReplayVideo video path not set");
    }

    // The output type follows the camera platform. A pipeline with no device is not RVC2.
    auto mockDevice = device ? device : getParentPipeline().getDefaultDevice();
    const bool rvc2 = mockDevice && mockDevice->getPlatform() == Platform::RVC2;
    replay.setOutFrameType(rvc2 ? ImgFrame::Type::YUV420p : ImgFrame::Type::NV12);

    auto [width, height] = replay.getSize();
    double fps = replay.getFps();
    const bool needSize = width <= 0 || height <= 0;
    const bool needFps = !(fps > 0.0);
    if(needSize || needFps) {
        int probedWidth = 0;
        int probedHeight = 0;
        double probedFps = 0.0;
        if(replay.getSourceLocation() == ReplaySourceLocation::DEVICE) {
            if(!mockDevice) throw std::runtime_error("ReplayVideo source size is not set");
            const auto size = mockDevice->replayCacheSourceSize(source.string());
            probedWidth = std::get<0>(size);
            probedHeight = std::get<1>(size);
            probedFps = std::get<2>(size);
        } else if(std::filesystem::is_directory(source)) {
            const auto probed = replay::probeMediaSize(source);
            probedWidth = std::get<0>(probed);
            probedHeight = std::get<1>(probed);
            probedFps = std::get<2>(probed);
        } else if(replayPathIsArchive(source)) {
            if(needSize) throw std::runtime_error("ReplayVideo source size is not set");
        } else {
            const auto [vidWidth, vidHeight, vidFps] = utility::getVideoSize(source.string());
            probedWidth = static_cast<int>(vidWidth);
            probedHeight = static_cast<int>(vidHeight);
            probedFps = vidFps;
        }
        if(needSize) {
            width = probedWidth;
            height = probedHeight;
        }
        if(needFps) fps = probedFps > 0.0 ? probedFps : 30.0;
    }
    if(width <= 0 || height <= 0) throw std::runtime_error("ReplayVideo source size is not set");

    properties.mockIspWidth = width;
    properties.mockIspHeight = height;
    properties.mockIspFps = fps;
    replay.out.link(mockIsp);
    return *this;
}
#endif

void Camera::buildStage1() {
    return pimpl->buildStage1(*this);
}

bool Camera::isSourceNode() const {
    return true;
}

NodeRecordParams Camera::getNodeRecordParams() const {
    if(properties.boardSocket == CameraBoardSocket::AUTO) {
        throw std::runtime_error("For record and replay functionality, board socket must be specified (Camera).");
    }
    NodeRecordParams params;
    params.video = true;
    params.name = "Camera" + toString(properties.boardSocket);
    return params;
}
Camera::Input& Camera::getReplayInput() {
    return mockIsp;
}
float Camera::getMaxRequestedFps() const {
    float maxFps = 0;
    for(const auto& outputRequest : pimpl->outputRequests) {
        if(outputRequest.capability.fps.value) {
            if(const auto* fps = std::get_if<float>(&(*outputRequest.capability.fps.value))) {
                maxFps = std::max(maxFps, *fps);
            } else if(const auto* fps = std::get_if<std::pair<float, float>>(&(*outputRequest.capability.fps.value))) {
                maxFps = std::max(maxFps, std::get<1>(*fps));
            } else if(const auto* fps = std::get_if<std::vector<float>>(&(*outputRequest.capability.fps.value))) {
                DAI_CHECK(fps->size() > 0, "When passing a vector to ImgFrameCapability->fps, please pass a non empty vector!");
                maxFps = std::max(maxFps, (*fps)[0]);
            } else {
                throw std::runtime_error("Unsupported fps value");
            }
        }
    }
    return maxFps == 0 ? 30 : maxFps;
}
uint32_t Camera::getMaxRequestedWidth() const {
    uint32_t width = 0;
    for(const auto& outputRequest : pimpl->outputRequests) {
        auto& spec = outputRequest.capability;
        if(spec.size.value) {
            if(const auto* size = std::get_if<std::pair<uint32_t, uint32_t>>(&(*spec.size.value))) {
                width = std::max(width, size->first);
            } else {
                DAI_CHECK_IN(false);
            }
        }
    }
    return width == 0 ? getMaxWidth() : width;
}
uint32_t Camera::getMaxRequestedHeight() const {
    uint32_t height = 0;
    for(const auto& outputRequest : pimpl->outputRequests) {
        auto& spec = outputRequest.capability;
        if(spec.size.value) {
            if(const auto* size = std::get_if<std::pair<uint32_t, uint32_t>>(&(*spec.size.value))) {
                height = std::max(height, size->second);
            } else {
                DAI_CHECK_IN(false);
            }
        }
    }
    return height == 0 ? getMaxHeight() : height;
}

std::shared_ptr<Camera> Camera::setRawNumFramesPool(int num) {
    properties.numFramesPoolRaw = num;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

std::shared_ptr<Camera> Camera::setMaxSizePoolRaw(int size) {
    properties.maxSizePoolRaw = size;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

std::shared_ptr<Camera> Camera::setIspNumFramesPool(int num) {
    properties.numFramesPoolIsp = num;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

std::shared_ptr<Camera> Camera::setMaxSizePoolIsp(int size) {
    properties.maxSizePoolIsp = size;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

std::shared_ptr<Camera> Camera::setOutputsNumFramesPool(int num) {
    properties.numFramesPoolOutputs = num;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

std::shared_ptr<Camera> Camera::setOutputsMaxSizePool(int size) {
    properties.maxSizePoolOutputs = size;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

std::shared_ptr<Camera> Camera::setNumFramesPools(int raw, int isp, int outputs) {
    properties.numFramesPoolRaw = raw;
    properties.numFramesPoolIsp = isp;
    properties.numFramesPoolOutputs = outputs;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

std::shared_ptr<Camera> Camera::setMaxSizePools(int raw, int isp, int outputs) {
    properties.maxSizePoolRaw = raw;
    properties.maxSizePoolIsp = isp;
    properties.maxSizePoolOutputs = outputs;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

int Camera::getRawNumFramesPool() const {
    return properties.numFramesPoolRaw;
}

int Camera::getMaxSizePoolRaw() const {
    return properties.maxSizePoolRaw;
}

int Camera::getIspNumFramesPool() const {
    return properties.numFramesPoolIsp;
}

int Camera::getMaxSizePoolIsp() const {
    return properties.maxSizePoolIsp;
}

std::optional<int> Camera::getOutputsNumFramesPool() const {
    return properties.numFramesPoolOutputs;
}

std::optional<size_t> Camera::getOutputsMaxSizePool() const {
    return properties.maxSizePoolOutputs;
}

std::shared_ptr<Camera> Camera::setImageOrientation(CameraImageOrientation imageOrientation) {
    properties.imageOrientation = imageOrientation;
    return std::dynamic_pointer_cast<Camera>(shared_from_this());
}

CameraImageOrientation Camera::getImageOrientation() const {
    return properties.imageOrientation;
}

}  // namespace node
}  // namespace dai
