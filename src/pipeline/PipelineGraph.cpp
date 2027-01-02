#include <XLink/XLinkPublicDefines.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "depthai/pipeline/NodeConnectionSchema.hpp"
#include "depthai/pipeline/node/internal/PipelineEventAggregation.hpp"
#include "depthai/pipeline/node/internal/PipelineStateMerge.hpp"
#include "depthai/pipeline/node/internal/XLinkIn.hpp"
#include "depthai/pipeline/node/internal/XLinkInHost.hpp"
#include "depthai/pipeline/node/internal/XLinkOut.hpp"
#include "depthai/pipeline/node/internal/XLinkOutHost.hpp"
#include "depthai/xlink/XLinkConstants.hpp"
#include "pipeline/PipelineImpl.hpp"
#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
    #include "depthai/pipeline/node/AutoCalibration.hpp"
#endif
#include "pipeline/node/host/ReplayPrepare.hpp"
#include "spdlog/fmt/fmt.h"
#include "utility/Environment.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"

namespace dai {

namespace {

constexpr std::size_t RVC2_MAX_IOS_PER_NODE = 32;

std::mutex pipelineBuildMutex;

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
const char* autoCalibrationModeToString(PipelineAutoCalibrationMode mode) {
    switch(mode) {
        case PipelineAutoCalibrationMode::OFF:
            return "OFF";
        case PipelineAutoCalibrationMode::ON_START:
            return "ON_START";
        case PipelineAutoCalibrationMode::CONTINUOUS:
            return "CONTINUOUS";
    }
    return "ON_START";
}

std::optional<PipelineAutoCalibrationMode> parseAutoCalibrationMode(std::string_view mode) {
    std::string modeStr(mode);
    std::transform(modeStr.begin(), modeStr.end(), modeStr.begin(), [](char c) { return static_cast<char>(std::toupper(static_cast<unsigned char>(c))); });
    if(modeStr == "OFF") {
        return PipelineAutoCalibrationMode::OFF;
    }
    if(modeStr == "ON_START") {
        return PipelineAutoCalibrationMode::ON_START;
    }
    if(modeStr == "CONTINUOUS") {
        return PipelineAutoCalibrationMode::CONTINUOUS;
    }
    return std::nullopt;
}

    #ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
bool hasDifferentDistortion(const CalibrationHandler& lhs, const CalibrationHandler& rhs, CameraBoardSocket socket) {
    if(!lhs.hasCameraCalibration(socket) || !rhs.hasCameraCalibration(socket)) {
        if(!lhs.hasCameraCalibration(socket) && !rhs.hasCameraCalibration(socket)) {
            return false;
        }
        return true;
    }

    if(lhs.getDistortionModel(socket) != rhs.getDistortionModel(socket)) {
        return true;
    }

    const auto lhsDist = lhs.getDistortionCoefficients(socket);
    const auto rhsDist = rhs.getDistortionCoefficients(socket);

    if(lhsDist.size() != rhsDist.size()) {
        return true;
    }

    constexpr float EPS = 1e-6f;
    for(size_t i = 0; i < lhsDist.size(); ++i) {
        if(std::fabs(lhsDist[i] - rhsDist[i]) > EPS) {
            return true;
        }
    }

    return false;
}
    #endif
#endif

}  // namespace

Node::Id PipelineImpl::getNextUniqueId() {
    return latestId++;
}

std::shared_ptr<Node> PipelineImpl::getNode(Node::Id id) const {
    for(const auto& node : nodes) {
        auto n = node->getNode(id);
        if(n != nullptr) {
            return n;
        }
    }
    return nullptr;
}

std::vector<std::shared_ptr<Node>> PipelineImpl::getAllNodes() const {
    std::vector<std::shared_ptr<Node>> allNodes;
    for(auto& node : nodes) {
        allNodes.push_back(node);
        auto n = node->getAllNodes();
        allNodes.insert(allNodes.end(), n.begin(), n.end());
    }
    return allNodes;
}

std::vector<std::shared_ptr<Node>> PipelineImpl::getSourceNodes() {
    std::vector<std::shared_ptr<Node>> sourceNodes;
    for(auto& node : nodes) {
        if(node->isSourceNode()) {
            sourceNodes.push_back(node);
        }
    }
    return sourceNodes;
}

void PipelineImpl::adoptSubtree(const std::shared_ptr<Node>& root) {
    if(root == nullptr) {
        return;
    }

    std::vector<std::shared_ptr<Node>> subtree;
    {
        std::queue<std::shared_ptr<Node>> search;
        search.push(root);
        while(!search.empty()) {
            auto curNode = search.front();
            search.pop();
            auto owner = curNode->parent.lock();
            if(owner != nullptr && owner != shared_from_this()) {
                throw std::invalid_argument("Cannot add a node that is already part of another pipeline");
            }
            subtree.push_back(curNode);
            for(auto& n : curNode->nodeMap) {
                search.push(n);
            }
        }
    }
    for(const auto& node : subtree) {
        if(auto deviceNode = std::dynamic_pointer_cast<DeviceNode>(node)) {
            if(deviceNode->getDevice() != nullptr) {
                registerDevice(deviceNode->getDevice());
            }
        }
    }

    for(const auto& curNode : subtree) {
        if(curNode->id == -1) {
            curNode->id = getNextUniqueId();
        }
        if(curNode->parent.lock() == nullptr) {
            curNode->parent = shared_from_this();
        }
        if(auto deviceNode = std::dynamic_pointer_cast<DeviceNode>(curNode)) {
            if(deviceNode->getDevice() == nullptr) {
                deviceNode->setDevice(defaultDevice);
            }
        }
        for(auto& n : curNode->nodeMap) {
            n->parentId = curNode->id;
        }
    }
}

void PipelineImpl::add(std::shared_ptr<Node> node) {
    if(node == nullptr) {
        throw std::invalid_argument(fmt::format("Given node pointer is null"));
    }

    auto localNodes = getAllNodes();
    for(auto& n : localNodes) {
        if(node.get() == n.get()) {
            throw std::invalid_argument(fmt::format("Node with id '{}' has already been added to the pipeline", node->id));
        }
    }

    adoptSubtree(node);

    nodes.push_back(std::move(node));
}

void PipelineImpl::remove(const std::shared_ptr<Node>& toRemove) {
    DAI_CHECK_V(!isBuilt(), "Cannot remove node from pipeline once it is built.");
    DAI_CHECK_V(toRemove->parent.lock() != nullptr, "Cannot remove a node that is not a part of any pipeline");
    DAI_CHECK_V(toRemove->parent.lock() == shared_from_this(), "Cannot remove a node that is not a part of this pipeline");

    auto it = std::remove(nodes.begin(), nodes.end(), toRemove);
    nodes.erase(it, nodes.end());

    for(auto& node : nodes) {
        node->remove(toRemove);
    }
}

PipelineImpl::NodeConnectionMap PipelineImpl::getConnectionMap() const {
    NodeConnectionMap map;

    for(const auto& node : nodes) {
        auto nodeConnMap = node->getConnectionMap();
        for(auto& kv : nodeConnMap) {
            auto& n = kv.first;
            map[n->id] = kv.second;
        }
    }

    return map;
}

std::vector<Node::ConnectionInternal> PipelineImpl::getConnectionsInternal() const {
    std::vector<Node::ConnectionInternal> conns;
    auto nodeConnectionMap = getConnectionMap();
    for(const auto& kv : nodeConnectionMap) {
        const auto& connections = kv.second;
        for(const auto& conn : connections) {
            conns.push_back(conn);
        }
    }
    return conns;
}

std::vector<Node::Connection> PipelineImpl::getConnections() const {
    auto connectionsInternal = getConnectionsInternal();
    std::vector<Node::Connection> conns;
    for(const auto& conn : connectionsInternal) {
        conns.emplace_back(conn);
    }
    return conns;
}

std::shared_ptr<Device> PipelineImpl::getInputSourceDevice(const Node::Input* input) const {
    auto resolve = [input](const std::vector<std::shared_ptr<Device>>& sources) -> std::shared_ptr<Device> {
        std::shared_ptr<Device> device;
        for(const auto& source : sources) {
            if(source == nullptr) continue;
            if(device != nullptr && device != source) {
                throw std::runtime_error(fmt::format("Input '{}' receives data from sources on more than one device", input->toString()));
            }
            device = source;
        }
        return device;
    };
    if(isBuild) {
        auto it = inputSourceDevices.find(input);
        if(it == inputSourceDevices.end()) {
            return nullptr;
        }
        return resolve(it->second);
    }
    std::vector<std::shared_ptr<Device>> sources;
    for(const auto& connection : getConnectionsInternal()) {
        if(connection.in != input) continue;
        auto outNode = connection.outputNode.lock();
        std::shared_ptr<Device> device = nullptr;
        if(outNode != nullptr && !outNode->runOnHost()) {
            device = getAssignedDevice(outNode);
        }
        if(std::find(sources.begin(), sources.end(), device) == sources.end()) {
            sources.push_back(device);
        }
    }
    return resolve(sources);
}

bool PipelineImpl::isBuilt() const {
    return isBuild;
}

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
bool PipelineImpl::hasDynamicCalibration() const {
    for(const auto& node : getAllNodes()) {
        const auto nodeName = std::string_view(node->getName());
        if(nodeName == dai::node::DynamicCalibration::NAME || nodeName == dai::node::AutoCalibration::NAME) {
            return true;
        }
    }
    return false;
}
#else
bool PipelineImpl::hasDynamicCalibration() const {
    return false;
}
#endif

std::pair<std::shared_ptr<dai::node::Camera>, std::shared_ptr<dai::node::Camera>> PipelineImpl::getStereoPair(const std::shared_ptr<Device>& device) const {
    if(!device) {
        return {nullptr, nullptr};
    }
    auto stereoSockets = device->getStereoPairs();
    if(stereoSockets.size() != 1) {
        return {nullptr, nullptr};
    }
    std::pair<std::shared_ptr<dai::node::Camera>, std::shared_ptr<dai::node::Camera>> stereoPair = std::pair(nullptr, nullptr);
    for(const auto& node : getAllNodes()) {
        if(std::string_view(node->getName()) == dai::node::Camera::NAME && getAssignedDevice(node) == device) {
            auto camera = std::static_pointer_cast<dai::node::Camera>(node);
            auto boardSocket = camera->getBoardSocket();
            if(boardSocket == stereoSockets[0].left) {
                stereoPair.first = camera;
            } else if(boardSocket == stereoSockets[0].right) {
                stereoPair.second = camera;
            }
        }
    }
    return stereoPair;
}

void PipelineImpl::setupPipelineDebuggingPre() {
    const bool envPipelineDebugging = utility::getEnvAs<bool>("DEPTHAI_PIPELINE_DEBUGGING", false);
    enablePipelineDebugging = enablePipelineDebugging || envPipelineDebugging;
    if(buildingOnHost && enablePipelineDebugging) {
        bool hasDeviceNodes = false;
        for(const auto& node : getAllNodes()) {
            if(std::string(node->getName()) == std::string("NodeGroup") || std::string(node->getName()) == std::string("DeviceNodeGroup")) continue;
            if(!node->runOnHost()) {
                hasDeviceNodes = true;
            }
        }
        std::shared_ptr<node::internal::PipelineEventAggregation> hostEventAgg = create<node::internal::PipelineEventAggregation>();
        std::shared_ptr<node::internal::PipelineEventAggregation> deviceEventAgg = nullptr;
        hostEventAgg->setRunOnHost(true);
        hostEventAgg->setTraceOutput(envPipelineDebugging);
        if(hasDeviceNodes) {
            deviceEventAgg = create<node::internal::PipelineEventAggregation>();
            deviceEventAgg->setRunOnHost(false);
            deviceEventAgg->setTraceOutput(envPipelineDebugging);
        }
        for(auto& node : getAllNodes()) {
            if(std::string(node->getName()) == std::string("NodeGroup") || std::string(node->getName()) == std::string("DeviceNodeGroup")) continue;

            auto threadedNode = std::dynamic_pointer_cast<ThreadedNode>(node);
            if(threadedNode) {
                if(node->runOnHost() && hostEventAgg && node->id != hostEventAgg->id) {
                    threadedNode->pipelineEventOutput.link(hostEventAgg->inputs[fmt::format("{} - {}", node->getName(), node->id)]);
                } else if(!node->runOnHost() && deviceEventAgg && node->id != deviceEventAgg->id) {
                    threadedNode->pipelineEventOutput.link(deviceEventAgg->inputs[fmt::format("{} - {}", node->getName(), node->id)]);
                }
            }
        }
        auto stateMerge = create<node::PipelineStateMerge>()->build(hasDeviceNodes, true);
        std::shared_ptr<node::PipelineStateMerge> traceStateMerge;
        if(envPipelineDebugging) {
            traceStateMerge = create<node::PipelineStateMerge>()->build(hasDeviceNodes, true);
            traceStateMerge->setAllowConfiguration(false);
        }
        if(deviceEventAgg) {
            deviceEventAgg->out.link(stateMerge->inputDevice);
            stateMerge->outRequest.link(deviceEventAgg->request);
            if(envPipelineDebugging) {
                deviceEventAgg->outTrace.link(traceStateMerge->inputDevice);
                traceStateMerge->outRequest.link(deviceEventAgg->request);
            }
        }
        if(hostEventAgg) {
            hostEventAgg->out.link(stateMerge->inputHost);
            stateMerge->outRequest.link(hostEventAgg->request);
            if(envPipelineDebugging) {
                hostEventAgg->outTrace.link(traceStateMerge->inputHost);
                traceStateMerge->outRequest.link(hostEventAgg->request);
            }
        }
        pipelineStateOut = stateMerge->out.createOutputQueue(1, false);
        pipelineStateRequest = stateMerge->request.createInputQueue();
        if(envPipelineDebugging) {
            pipelineStateTraceOut = traceStateMerge->out.createOutputQueue(1, false);
            pipelineStateTraceRequest = traceStateMerge->request.createInputQueue();
        }
    }
}

void PipelineImpl::setupPipelineDebuggingPost(std::unordered_map<Node::Output*, node::internal::XLinkOutBridge>& bridgesOut,
                                              std::unordered_map<Node::Input*, node::internal::XLinkInBridge>& bridgesIn) {
    if(buildingOnHost && enablePipelineDebugging) {
        std::shared_ptr<node::internal::PipelineEventAggregation> pipelineEventAggHost = nullptr;
        std::shared_ptr<node::internal::PipelineEventAggregation> pipelineEventAggDevice = nullptr;
        for(const auto& node : getAllNodes()) {
            if(strcmp(node->getName(), "PipelineEventAggregation") == 0) {
                if(node->runOnHost() && !pipelineEventAggHost) {
                    pipelineEventAggHost = std::dynamic_pointer_cast<node::internal::PipelineEventAggregation>(node);
                } else if(!node->runOnHost() && !pipelineEventAggDevice) {
                    pipelineEventAggDevice = std::dynamic_pointer_cast<node::internal::PipelineEventAggregation>(node);
                }
            }
            if(pipelineEventAggHost && pipelineEventAggDevice) {
                break;
            }
        }
        if(!(bridgesOut.empty() && bridgesIn.empty()) && (!pipelineEventAggHost || !pipelineEventAggDevice)) {
            throw std::runtime_error("PipelineEventAggregation nodes not found for pipeline debugging setup");
        }
        for(auto& bridge : bridgesOut) {
            auto& nodes = bridge.second;
            nodes.xLinkInHost->pipelineEventOutput.link(
                pipelineEventAggHost->inputs[fmt::format("{} - {}", nodes.xLinkInHost->getName(), nodes.xLinkInHost->id)]);
            nodes.xLinkOut->pipelineEventOutput.link(pipelineEventAggDevice->inputs[fmt::format("{} - {}", nodes.xLinkOut->getName(), nodes.xLinkOut->id)]);
        }
        for(auto& bridge : bridgesIn) {
            auto& nodes = bridge.second;
            nodes.xLinkIn->pipelineEventOutput.link(pipelineEventAggDevice->inputs[fmt::format("{} - {}", nodes.xLinkIn->getName(), nodes.xLinkIn->id)]);
            nodes.xLinkOutHost->pipelineEventOutput.link(
                pipelineEventAggHost->inputs[fmt::format("{} - {}", nodes.xLinkOutHost->getName(), nodes.xLinkOutHost->id)]);
        }
    }

    {
        auto allNodes = getAllNodes();
        if(std::find_if(allNodes.begin(), allNodes.end(), [](const std::shared_ptr<Node>& n) { return strcmp(n->getName(), "PipelineEventAggregation") == 0; })
           == allNodes.end()) {
            for(auto& node : allNodes) node->pipelineEventDispatcher->sendEvents = false;
        }
    }
}

void PipelineImpl::build() {
    std::unique_lock<std::mutex> lock(pipelineBuildMutex);
    if(isBuild) return;

    setupHolisticRecordAndReplay();

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
    const auto pipelineAutoCalibrationMode = getAutoCalibrationMode();
    const auto pipelineAutoCalibrationString = std::string(autoCalibrationModeToString(pipelineAutoCalibrationMode));
    std::string autoCalibrationString = pipelineAutoCalibrationString;
    std::optional<PipelineAutoCalibrationMode> effectiveAutoCalibrationMode = pipelineAutoCalibrationMode;
    if(!autoCalibrationModeSetByApi) {
        autoCalibrationString = utility::getEnvAs<std::string>("DEPTHAI_AUTOCALIBRATION", "");
        if(!autoCalibrationString.empty()) {
            effectiveAutoCalibrationMode = parseAutoCalibrationMode(autoCalibrationString);
        }
    }
    #ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    if((effectiveAutoCalibrationMode == PipelineAutoCalibrationMode::CONTINUOUS || effectiveAutoCalibrationMode == PipelineAutoCalibrationMode::ON_START)
       && hasDynamicCalibration()) {
        Logging::getInstance().logger.info("Pipeline contains DynamicCalibration/AutoCalibration node. Disabling implicit AutoCalibration at startup.");
        effectiveAutoCalibrationMode = PipelineAutoCalibrationMode::OFF;
    }

    if(effectiveAutoCalibrationMode == PipelineAutoCalibrationMode::CONTINUOUS || effectiveAutoCalibrationMode == PipelineAutoCalibrationMode::ON_START) {
        if(isHostOnly()) {
            Logging::getInstance().logger.info("DEPTHAI_AUTOCALIBRATION='{}' set on host-only pipeline. Skipping AutoCalibration node creation.",
                                               autoCalibrationString);
        }
        for(const auto& autoCalibDevice : getAllAssignedDevices()) {
            if(!autoCalibDevice->tryGetCalibration()) {
                Logging::getInstance().logger.info("Device {} has no valid initial calibration. Skipping autocalibration.",
                                                   autoCalibDevice->getDeviceInfo().getDeviceId());
                continue;
            }
            auto stereoPair = getStereoPair(autoCalibDevice);

            auto hasStereoPairValidCalibration = [&stereoPair](const std::shared_ptr<CalibrationHandler>& calibration) -> bool {
                if(!calibration) return false;

                const auto leftSocket = stereoPair.first->getBoardSocket();
                const auto rightSocket = stereoPair.second->getBoardSocket();
                if(!calibration->hasCameraCalibration(leftSocket) || !calibration->hasCameraCalibration(rightSocket)) {
                    return false;
                }

                try {
                    calibration->getDefaultIntrinsics(leftSocket);
                    calibration->getDefaultIntrinsics(rightSocket);
                    calibration->getCameraExtrinsics(leftSocket, rightSocket);
                    return true;
                } catch(const std::exception& ex) {
                    return false;
                }
            };

            if(stereoPair.first && stereoPair.second && hasStereoPairValidCalibration(autoCalibDevice->tryGetCalibration())) {
                auto autoCalibrationNode = create<dai::node::AutoCalibration>(autoCalibDevice)->build(stereoPair.first, stereoPair.second);
                Logging::getInstance().logger.info("AutoCalibration is initialized");
                if(autoCalibrationWorldConstraints) {
                    autoCalibrationNode->setWorldConstraints(*autoCalibrationWorldConstraints);
                    Logging::getInstance().logger.info("AutoCalibration uses world constraints ({} marker distances, {} socket distances)",
                                                       autoCalibrationWorldConstraints->markerDistances.size(),
                                                       autoCalibrationWorldConstraints->socketDistances.size());
                }

                const auto runtimeCalibration = autoCalibDevice->tryGetCalibration();
                bool allowFlashCalibration = autoCalibrationNode->initialConfig->flashCalibration;
                if(allowFlashCalibration && runtimeCalibration) {
                    try {
                        const auto eepromCalibration = autoCalibDevice->readFactoryCalibration();

                        bool compared = false;
                        for(const auto socket : {stereoPair.first->getBoardSocket(), stereoPair.second->getBoardSocket()}) {
                            if(socket == CameraBoardSocket::AUTO) {
                                continue;
                            }
                            compared = true;
                            if(hasDifferentDistortion(*runtimeCalibration, eepromCalibration, socket)) {
                                allowFlashCalibration = false;
                                Logging::getInstance().logger.info(
                                    "AutoCalibration build-time flash safety: runtime calibration differs from EEPROM on socket {}. Disabling "
                                    "flashCalibration.",
                                    static_cast<int>(socket));
                                break;
                            }
                        }

                        if(!compared) {
                            allowFlashCalibration = false;
                            Logging::getInstance().logger.info(
                                "AutoCalibration build-time flash safety: no valid stereo sockets to compare. Disabling flashCalibration.");
                        }
                    } catch(const std::exception& ex) {
                        allowFlashCalibration = false;
                        Logging::getInstance().logger.info(
                            "AutoCalibration build-time flash safety: failed to read EEPROM calibration ({}). Disabling flashCalibration.", ex.what());
                    }
                }
                autoCalibrationNode->initialConfig->flashCalibration = allowFlashCalibration;

                if(effectiveAutoCalibrationMode == PipelineAutoCalibrationMode::CONTINUOUS) {
                    autoCalibrationNode->initialConfig->mode = dai::AutoCalibrationConfig::Mode::CONTINUOUS;
                } else {
                    autoCalibrationNode->initialConfig->mode = dai::AutoCalibrationConfig::Mode::ON_START;
                }
            }
        }
    } else if(!effectiveAutoCalibrationMode && !autoCalibrationString.empty()) {
        Logging::getInstance().logger.warn("DEPTHAI_AUTOCALIBRATION can be CONTINUOUS, ON_START or OFF not {}", autoCalibrationString);
    }
    #endif
#endif

    try {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
        {
            Pipeline replayPipeline(shared_from_this());
            node::checkDeviceReplayCacheFit(replayPipeline);
        }
#endif
        for(const auto& node : getAllNodes()) {
            node->buildStage1();
        }
    } catch(...) {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
        Pipeline replayPipeline(shared_from_this());
        node::releaseEveryReplayPrepare(replayPipeline);
#endif
        throw;
    }

    for(const auto& node : getAllNodes()) {
        node->buildStage2();
    }

    for(const auto& node : getAllNodes()) {
        node->buildStage3();
    }

    if(getAllAssignedDevices().size() > 1 && (enablePipelineDebugging || utility::getEnvAs<bool>("DEPTHAI_PIPELINE_DEBUGGING", false))) {
        throw std::runtime_error("Pipeline debugging is not supported for multi-device pipelines in this MVP");
    }

    setupPipelineDebuggingPre();

    inputSourceDevices.clear();
    for(auto& connection : getConnectionsInternal()) {
        auto outNode = connection.outputNode.lock();
        std::shared_ptr<Device> sourceDevice = nullptr;
        if(outNode != nullptr && !outNode->runOnHost()) {
            sourceDevice = getAssignedDevice(outNode);
        }
        auto& sources = inputSourceDevices[connection.in];
        if(std::find(sources.begin(), sources.end(), sourceDevice) == sources.end()) {
            sources.push_back(sourceDevice);
        }
    }

    std::unordered_map<dai::Node::Output*, dai::node::internal::XLinkOutBridge> bridgesOut;
    std::unordered_map<dai::Node::Input*, dai::node::internal::XLinkInBridge> bridgesIn;
    std::unordered_set<std::string> uniqueStreamNames;
    xlinkBridges.clear();
    bridgeHostDevices.clear();
    fatalDevices.clear();
    for(auto& connection : getConnectionsInternal()) {
        auto inNode = connection.inputNode.lock();
        auto outNode = connection.outputNode.lock();
        if(!inNode || !outNode) {
            throw std::runtime_error(fmt::format(
                "Input node in connection {}-{}_{}-{} is null", connection.inputName, connection.inputGroup, connection.outputName, connection.outputGroup));
        }
        if(!outNode->runOnHost() && !inNode->runOnHost()) {
            auto outDevice = getAssignedDevice(outNode);
            auto inDevice = getAssignedDevice(inNode);
            if(outDevice == nullptr || inDevice == nullptr) {
                throw std::runtime_error("Device-to-device connection found with an unassigned device");
            }
            if(outDevice != inDevice) {
                if(bridgesOut.count(connection.out) == 0) {
                    bridgesOut[connection.out] = dai::node::internal::XLinkOutBridge{
                        create<node::internal::XLinkOut>(outDevice),
                        create<node::internal::XLinkInHost>(),
                    };
                    auto& outBridge = bridgesOut[connection.out];
                    auto streamName = fmt::format("__x_{}_{}_{}", outNode->id, connection.outputGroup, connection.outputName);
                    if(uniqueStreamNames.count(streamName) > 0) {
                        throw std::runtime_error(fmt::format("Stream name '{}' is not unique", streamName));
                    }
                    uniqueStreamNames.insert(streamName);
                    outBridge.xLinkOut->setStreamName(streamName);
                    outBridge.xLinkInHost->setStreamName(streamName);
                    outBridge.xLinkInHost->setConnection(outDevice->getConnection());
                    connection.out->link(outBridge.xLinkOut->input);
                    bridgeHostDevices[outBridge.xLinkInHost->id] = outDevice;
                    xlinkBridges.push_back({outBridge.xLinkOut->id, outBridge.xLinkInHost->id});
                    connection.out->xLinkBridge = std::make_shared<dai::node::internal::XLinkOutBridge>(outBridge);
                }
                if(bridgesIn.count(connection.in) == 0) {
                    bridgesIn[connection.in] = dai::node::internal::XLinkInBridge{
                        create<node::internal::XLinkOutHost>(),
                        create<node::internal::XLinkIn>(inDevice),
                    };
                    auto& inBridge = bridgesIn[connection.in];
                    auto streamName = fmt::format("__x_{}_{}_{}", inNode->id, connection.inputGroup, connection.inputName);
                    if(uniqueStreamNames.count(streamName) > 0) {
                        throw std::runtime_error(fmt::format("Stream name '{}' is not unique", streamName));
                    }
                    uniqueStreamNames.insert(streamName);
                    inBridge.xLinkOutHost->setStreamName(streamName);
                    inBridge.xLinkIn->setStreamName(streamName);
                    inBridge.xLinkOutHost->setConnection(inDevice->getConnection());
                    inBridge.xLinkIn->out.link(*connection.in);
                    inBridge.xLinkOutHost->allowStreamResize(true);
                    bridgeHostDevices[inBridge.xLinkOutHost->id] = inDevice;
                    xlinkBridges.push_back({inBridge.xLinkOutHost->id, inBridge.xLinkIn->id});
                    connection.in->xLinkBridge = std::make_shared<dai::node::internal::XLinkInBridge>(inBridge);
                }
                auto outBridge = bridgesOut[connection.out];
                auto inBridge = bridgesIn[connection.in];
                inBridge.xLinkOutHost->in.setBlocking(false);
                inBridge.xLinkOutHost->in.setMaxSize(8);
                connection.out->unlink(*connection.in);
                outBridge.xLinkInHost->out.link(inBridge.xLinkOutHost->in);
                fatalDevices.insert(inDevice.get());
                Logging::getInstance().logger.info("Inserted host relay '__x_{}_{}_{}': device {} -> device {}",
                                                   outNode->id,
                                                   connection.outputGroup,
                                                   connection.outputName,
                                                   outDevice->getDeviceInfo().getDeviceId(),
                                                   inDevice->getDeviceInfo().getDeviceId());
            }
        } else if(!outNode->runOnHost() && inNode->runOnHost()) {
            auto outDevice = getAssignedDevice(outNode);
            if(outDevice == nullptr) {
                throw std::runtime_error(fmt::format("Device node '{}' has no assigned device", outNode->getName()));
            }
            if(bridgesOut.count(connection.out) == 0) {
                bridgesOut[connection.out] = dai::node::internal::XLinkOutBridge{
                    create<node::internal::XLinkOut>(outDevice),
                    create<node::internal::XLinkInHost>(),
                };
                auto& xLinkBridge = bridgesOut[connection.out];
                auto streamName = fmt::format("__x_{}_{}_{}", outNode->id, connection.outputGroup, connection.outputName);

                if(uniqueStreamNames.count(streamName) > 0) {
                    throw std::runtime_error(fmt::format("Stream name '{}' is not unique", streamName));
                }
                uniqueStreamNames.insert(streamName);
                xLinkBridge.xLinkOut->setStreamName(streamName);
                xLinkBridge.xLinkInHost->setStreamName(streamName);
                xLinkBridge.xLinkInHost->setConnection(outDevice->getConnection());
                connection.out->link(xLinkBridge.xLinkOut->input);
                bridgeHostDevices[xLinkBridge.xLinkInHost->id] = outDevice;

                xlinkBridges.push_back({xLinkBridge.xLinkOut->id, xLinkBridge.xLinkInHost->id});
                connection.out->xLinkBridge = std::make_shared<dai::node::internal::XLinkOutBridge>(xLinkBridge);
            }
            auto xLinkBridge = bridgesOut[connection.out];
            connection.out->unlink(*connection.in);
            xLinkBridge.xLinkInHost->out.link(*connection.in);
        } else if(!inNode->runOnHost() && outNode->runOnHost()) {
            auto inDevice = getAssignedDevice(inNode);
            if(inDevice == nullptr) {
                throw std::runtime_error(fmt::format("Device node '{}' has no assigned device", inNode->getName()));
            }
            if(bridgesIn.count(connection.in) == 0) {
                bridgesIn[connection.in] = dai::node::internal::XLinkInBridge{
                    create<node::internal::XLinkOutHost>(),
                    create<node::internal::XLinkIn>(inDevice),
                };
                auto& xLinkBridge = bridgesIn[connection.in];
                auto streamName = fmt::format("__x_{}_{}_{}", inNode->id, connection.inputGroup, connection.inputName);

                if(uniqueStreamNames.count(streamName) > 0) {
                    throw std::runtime_error(fmt::format("Stream name '{}' is not unique", streamName));
                }
                uniqueStreamNames.insert(streamName);
                xLinkBridge.xLinkOutHost->setStreamName(streamName);
                xLinkBridge.xLinkIn->setStreamName(streamName);
                xLinkBridge.xLinkOutHost->setConnection(inDevice->getConnection());
                xLinkBridge.xLinkIn->out.link(*connection.in);
                xLinkBridge.xLinkOutHost->allowStreamResize(true);
                bridgeHostDevices[xLinkBridge.xLinkOutHost->id] = inDevice;

                xlinkBridges.push_back({xLinkBridge.xLinkOutHost->id, xLinkBridge.xLinkIn->id});
                connection.in->xLinkBridge = std::make_shared<dai::node::internal::XLinkInBridge>(xLinkBridge);
            }
            auto xLinkBridge = bridgesIn[connection.in];
            connection.out->unlink(*connection.in);
            connection.out->link(xLinkBridge.xLinkOutHost->in);
        }
    }

    std::vector<std::shared_ptr<Node>> allNodes = getAllNodes();
    for(auto node : allNodes) {
        if(node->runOnHost()) {
            continue;
        }
        for(auto* output : node->getOutputRefs()) {
            for(auto& queueConnection : output->getQueueConnections()) {
                auto outputDevice = getAssignedDevice(node);
                if(outputDevice == nullptr) {
                    throw std::runtime_error(fmt::format("Device node '{}' has no assigned device", node->getName()));
                }
                if(bridgesOut.count(queueConnection.output) == 0) {
                    bridgesOut[queueConnection.output] = dai::node::internal::XLinkOutBridge{
                        create<node::internal::XLinkOut>(outputDevice),
                        create<node::internal::XLinkInHost>(),
                    };
                    auto& xLinkBridge = bridgesOut[queueConnection.output];
                    auto streamName = fmt::format("__x_{}_{}", node->id, output->getName());

                    if(uniqueStreamNames.count(streamName) > 0) {
                        throw std::runtime_error(fmt::format("Stream name '{}' is not unique", streamName));
                    }
                    uniqueStreamNames.insert(streamName);
                    xLinkBridge.xLinkOut->setStreamName(streamName);
                    xLinkBridge.xLinkInHost->setStreamName(streamName);
                    xLinkBridge.xLinkInHost->setConnection(outputDevice->getConnection());
                    queueConnection.output->link(xLinkBridge.xLinkOut->input);
                    bridgeHostDevices[xLinkBridge.xLinkInHost->id] = outputDevice;

                    xlinkBridges.push_back({xLinkBridge.xLinkOut->id, xLinkBridge.xLinkInHost->id});
                    queueConnection.output->xLinkBridge = std::make_shared<dai::node::internal::XLinkOutBridge>(xLinkBridge);
                }
                auto xLinkBridge = bridgesOut[queueConnection.output];
                queueConnection.output->unlink(queueConnection.queue);
                xLinkBridge.xLinkInHost->out.link(queueConnection.queue);
            }
        }
    }

    setupPipelineDebuggingPost(bridgesOut, bridgesIn);

    std::unordered_map<std::shared_ptr<Device>, int> streams;
    for(const auto& node : getAllNodes()) {
        auto device = getAssignedDevice(node);
        if(device == nullptr) continue;
        if(std::dynamic_pointer_cast<node::internal::XLinkIn>(node) || std::dynamic_pointer_cast<node::internal::XLinkOut>(node)) {
            streams[device]++;
        }
        if(device->getPlatform() != Platform::RVC2) continue;
        std::size_t ios = node->getInputRefs().size();
        if(const auto aggregation = std::dynamic_pointer_cast<node::internal::PipelineEventAggregation>(node)) ios -= aggregation->inputs.size();
        for(const auto* output : node->getOutputRefs()) {
            if(output->getName() != "pipelineEventOutput") ios++;
        }
        if(ios > RVC2_MAX_IOS_PER_NODE) {
            throw std::runtime_error(
                fmt::format("Node '{}' (id {}) has {} inputs and outputs, but a node on RVC2 can have at most {}. Split them over more nodes.",
                            node->getName(),
                            node->id,
                            ios,
                            RVC2_MAX_IOS_PER_NODE));
        }
    }
    constexpr int maxStreams = XLINK_MAX_STREAMS - static_cast<int>(std::size(dai::device::XLINK_CHANNELS_INTERNAL));
    for(const auto& [device, count] : streams) {
        if(count > maxStreams) {
            throw std::runtime_error(
                fmt::format("The pipeline needs {} XLink streams to device {}, but a device supports at most {}. Each host queue and each link "
                            "between two devices uses one stream. Use fewer host queues.",
                            count,
                            device->getDeviceInfo().getDeviceId(),
                            maxStreams));
        }
    }

    isBuild = true;
}

void PipelineImpl::freezePipelineSchemas() {
    std::map<std::pair<SerializationType, bool>, PipelineSchema> snapshot;
    for(const auto type : {SerializationType::LIBNOP, SerializationType::JSON, SerializationType::JSON_MSGPACK}) {
        for(const bool includeDebugging : {false, true}) {
            snapshot.emplace(std::make_pair(type, includeDebugging), buildPipelineSchema(type, includeDebugging));
        }
    }
    std::lock_guard<std::mutex> lock(frozenSchemasMtx);
    frozenSchemas = std::move(snapshot);
}

void PipelineImpl::clearFrozenPipelineSchemas() {
    std::lock_guard<std::mutex> lock(frozenSchemasMtx);
    frozenSchemas.clear();
}

PipelineSchema PipelineImpl::getPipelineSchema(SerializationType type, bool includePipelineDebugging) const {
    std::optional<PipelineSchema> cached;
    {
        std::lock_guard<std::mutex> lock(frozenSchemasMtx);
        const auto it = frozenSchemas.find({type, includePipelineDebugging});
        if(it != frozenSchemas.end()) {
            cached = it->second;
        }
    }
    if(cached.has_value()) {
        std::lock_guard<std::mutex> calibLock(multiDeviceCalibMtx);
        cached->globalProperties = globalProperties;
        return std::move(*cached);
    }
    return buildPipelineSchema(type, includePipelineDebugging);
}

PipelineSchema PipelineImpl::buildPipelineSchema(SerializationType type, bool includePipelineDebugging) const {
    PipelineSchema schema;
    schema.globalProperties = globalProperties;
    schema.bridges = xlinkBridges;
    int latestIoId = 0;

    std::vector<Node::Id> pipelineDebuggingNodeIds;
    if(!includePipelineDebugging) {
        for(const auto& node : getAllNodes()) {
            if(std::string(node->getName()) == std::string("PipelineEventAggregation") || std::string(node->getName()) == std::string("PipelineStateMerge")) {
                pipelineDebuggingNodeIds.push_back(node->id);
            }
        }
        for(const auto& conn : getConnectionsInternal()) {
            auto outNode = conn.outputNode.lock();
            auto inNode = conn.inputNode.lock();
            if(conn.outputName == "pipelineEventOutput") continue;
            if(std::string(outNode->getName()).find("XLink") != std::string::npos || std::string(inNode->getName()).find("XLink") != std::string::npos
               || std::string(outNode->getName()).find("InputQueue") != std::string::npos
               || std::string(inNode->getName()).find("OutputQueue") != std::string::npos) {
                if(std::find(pipelineDebuggingNodeIds.begin(), pipelineDebuggingNodeIds.end(), inNode->id) != pipelineDebuggingNodeIds.end()) {
                    pipelineDebuggingNodeIds.push_back(outNode->id);
                }
                if(std::find(pipelineDebuggingNodeIds.begin(), pipelineDebuggingNodeIds.end(), outNode->id) != pipelineDebuggingNodeIds.end()) {
                    pipelineDebuggingNodeIds.push_back(inNode->id);
                }
            }
        }
    }

    for(const auto& node : getAllNodes()) {
        if(!includePipelineDebugging
           && std::find(pipelineDebuggingNodeIds.begin(), pipelineDebuggingNodeIds.end(), node->id) != pipelineDebuggingNodeIds.end()) {
            continue;
        }
        NodeObjInfo info;
        info.id = node->id;
        info.name = node->getName();
        info.alias = node->getAlias();
        info.parentId = node->parentId;
        info.deviceNode = !node->runOnHost();
        info.builtInNode = node->isBuiltInNode();
        if(!node->runOnHost()) info.deviceId = defaultDeviceId;

        const auto& deviceNode = std::dynamic_pointer_cast<DeviceNode>(node);
        if(!node->runOnHost() && !deviceNode) {
            throw std::invalid_argument(fmt::format("Node '{}' should subclass DeviceNode or have hostNode == true", info.name));
        }
        if(deviceNode) {
            auto device = deviceNode->getDevice();
            if(!node->runOnHost() && device == nullptr) {
                throw std::invalid_argument(fmt::format("Device node '{}' has no assigned device", info.name));
            }
            if(device != nullptr) {
                info.deviceId = device->getDeviceInfo().getDeviceId();
            }
            deviceNode->getProperties().serialize(info.properties, type);
            info.logLevel = deviceNode->ThreadedNode::getLogLevel();
        }
        const auto inputs = node->getInputRefs();
        const auto outputs = node->getOutputRefs();

        info.ioInfo.reserve(inputs.size() + outputs.size());

        for(const auto* input : inputs) {
            NodeIoInfo io;
            io.id = latestIoId;
            latestIoId++;
            io.blocking = input->getBlocking();
            io.queueSize = input->getMaxSize();
            io.name = input->getName();
            io.group = input->getGroup();
            auto ioKey = std::make_tuple(io.group, io.name);

            io.waitForMessage = input->getWaitForMessage();
            switch(input->getType()) {
                case Node::Input::Type::MReceiver:
                    io.type = NodeIoInfo::Type::MReceiver;
                    break;
                case Node::Input::Type::SReceiver:
                    io.type = NodeIoInfo::Type::SReceiver;
                    break;
            }

            if(info.ioInfo.count(ioKey) > 0) {
                if(io.group == "") {
                    throw std::invalid_argument(fmt::format("'{}.{}' redefined. Inputs and outputs must have unique names", info.name, io.name));
                } else {
                    throw std::invalid_argument(
                        fmt::format("'{}.{}[\"{}\"]' redefined. Inputs and outputs must have unique names", info.name, io.group, io.name));
                }
            }
            info.ioInfo[ioKey] = io;
        }

        for(const auto* output : outputs) {
            if(!includePipelineDebugging && output->getName() == "pipelineEventOutput") continue;
            NodeIoInfo io;
            io.id = latestIoId;
            latestIoId++;
            io.blocking = false;
            io.name = output->getName();
            io.group = output->getGroup();
            auto ioKey = std::make_tuple(io.group, io.name);

            switch(output->getType()) {
                case Node::Output::Type::MSender:
                    io.type = NodeIoInfo::Type::MSender;
                    break;
                case Node::Output::Type::SSender:
                    io.type = NodeIoInfo::Type::SSender;
                    break;
            }

            if(info.ioInfo.count(ioKey) > 0) {
                if(io.group == "") {
                    throw std::invalid_argument(fmt::format("'{}.{}' redefined. Inputs and outputs must have unique names", info.name, io.name));
                } else {
                    throw std::invalid_argument(
                        fmt::format("'{}.{}[\"{}\"]' redefined. Inputs and outputs must have unique names", info.name, io.group, io.name));
                }
            }
            info.ioInfo[ioKey] = io;
        }

        schema.nodes[info.id] = info;
    }

    for(const auto& conn : getConnectionsInternal()) {
        if(!includePipelineDebugging && conn.outputName == "pipelineEventOutput") continue;
        NodeConnectionSchema c;
        auto outNode = conn.outputNode.lock();
        auto inNode = conn.inputNode.lock();
        c.node1Id = outNode->id;
        c.node1Output = conn.outputName;
        c.node1OutputGroup = conn.outputGroup;
        c.node2Id = inNode->id;
        c.node2Input = conn.inputName;
        c.node2InputGroup = conn.inputGroup;

        if(!includePipelineDebugging
           && (std::find(pipelineDebuggingNodeIds.begin(), pipelineDebuggingNodeIds.end(), c.node1Id) != pipelineDebuggingNodeIds.end()
               || std::find(pipelineDebuggingNodeIds.begin(), pipelineDebuggingNodeIds.end(), c.node2Id) != pipelineDebuggingNodeIds.end())) {
            continue;
        }

        bool outputHost = outNode->runOnHost();
        bool inputHost = inNode->runOnHost();

        if(outputHost && !inputHost) {
            throw std::invalid_argument(
                fmt::format("Connection from host node '{}' to device node '{}' is not allowed during serialization.", outNode->getName(), inNode->getName()));
        }

        if(!outputHost && inputHost) {
            throw std::invalid_argument(
                fmt::format("Connection from device node '{}' to host node '{}' is not allowed during serialization.", outNode->getName(), inNode->getName()));
        }

        schema.connections.push_back(c);
    }

    return schema;
}

PipelineSchema PipelineImpl::getDevicePipelineSchema(SerializationType type, bool includePipelineDebugging, std::optional<std::string> deviceId) const {
    auto schema = getPipelineSchema(type, includePipelineDebugging);
    schema.bridges.clear();
    for(auto it = schema.nodes.begin(); it != schema.nodes.end();) {
        const bool wrongDevice = deviceId.has_value() && it->second.deviceId != *deviceId;
        if(!it->second.deviceNode || it->second.name == "NodeGroup" || it->second.name == "DeviceNodeGroup" || wrongDevice) {
            it = schema.nodes.erase(it);
        } else {
            ++it;
        }
    }
    schema.connections.erase(std::remove_if(schema.connections.begin(),
                                            schema.connections.end(),
                                            [&schema](const NodeConnectionSchema& c) {
                                                auto node1 = schema.nodes.find(c.node1Id);
                                                auto node2 = schema.nodes.find(c.node2Id);
                                                return node1 == schema.nodes.end() || node2 == schema.nodes.end();
                                            }),
                             schema.connections.end());
    return schema;
}

void PipelineImpl::serialize(
    PipelineSchema& schema, Assets& assets, std::vector<std::uint8_t>& assetStorage, SerializationType type, std::optional<std::string> deviceId) const {
    std::lock_guard<std::mutex> lock(serializeMtx);

    schema = getDevicePipelineSchema(type, true, deviceId);

    auto includeNodeAssets = [&deviceId](const std::shared_ptr<Node>& node) {
        if(!deviceId.has_value()) return true;
        if(node->runOnHost()) return false;
        auto deviceNode = std::dynamic_pointer_cast<DeviceNode>(node);
        if(deviceNode == nullptr || deviceNode->getDevice() == nullptr) return false;
        return deviceNode->getDevice()->getDeviceInfo().getDeviceId() == *deviceId;
    };

    assetStorage.clear();
    std::size_t storageSize = assetManager.getSerializedSize();
    for(auto& node : getAllNodes()) {
        if(!includeNodeAssets(node)) continue;
        storageSize = node->getAssetManager().getSerializedSize(storageSize);
    }
    assetStorage.reserve(storageSize);
    AssetsMutable mutableAssets;
    assetManager.serialize(mutableAssets, assetStorage, "/pipeline/");
    for(auto& node : getAllNodes()) {
        if(!includeNodeAssets(node)) continue;
        node->getAssetManager().serialize(mutableAssets, assetStorage, fmt::format("/node/{}/", node->id));
    }

    assets = mutableAssets;
}

nlohmann::json PipelineImpl::serializeToJson(bool includeAssets) const {
    PipelineSchema schema;
    Assets assets;
    std::vector<uint8_t> assetStorage;
    serialize(schema, assets, assetStorage, SerializationType::JSON);

    nlohmann::json j;
    j["pipeline"] = schema;
    for(auto& node : j["pipeline"]["nodes"]) {
        node[1]["properties"] = nlohmann::json::parse(node[1]["properties"].get<std::vector<uint8_t>>());
    }
    if(includeAssets) {
        j["assets"] = assets;
        j["assetStorage"] = assetStorage;
    }
    return j;
}

PipelineStateApi PipelineImpl::getPipelineState() {
    bool hasPipelineMergeNode = false;
    for(const auto& node : getAllNodes()) {
        if(strcmp(node->getName(), "PipelineStateMerge") == 0) {
            hasPipelineMergeNode = true;
            break;
        }
    }
    if(!hasPipelineMergeNode) {
        throw std::runtime_error("Pipeline debugging disabled. Cannot get pipeline state.");
    }
    return PipelineStateApi(pipelineStateOut, pipelineStateRequest, getAllNodes());
}

}  // namespace dai
