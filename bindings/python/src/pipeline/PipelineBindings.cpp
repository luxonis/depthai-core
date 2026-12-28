#include "PipelineBindings.hpp"

#include <pybind11/attr.h>
#include <pybind11/gil.h>
#ifdef __GLIBCXX__
    #include <cxxabi.h>
#endif
#include <pybind11/stl/filesystem.h>

#include <algorithm>
#include <memory>
#include <mutex>
#include <vector>

#include "DeviceBindings.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/node/AprilTag.hpp"
#include "depthai/pipeline/node/BenchmarkIn.hpp"
#include "depthai/pipeline/node/BenchmarkOut.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/ColorCamera.hpp"
#include "depthai/pipeline/node/DetectionNetwork.hpp"
#include "depthai/pipeline/node/DetectionParser.hpp"
#include "depthai/pipeline/node/EdgeDetector.hpp"
#include "depthai/pipeline/node/FeatureTracker.hpp"
#include "depthai/pipeline/node/IMU.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/MonoCamera.hpp"
#include "depthai/pipeline/node/NeuralDepth.hpp"
#include "depthai/pipeline/node/NeuralNetwork.hpp"
#include "depthai/pipeline/node/ObjectTracker.hpp"
#include "depthai/pipeline/node/Rectification.hpp"
#include "depthai/pipeline/node/SPIIn.hpp"
#include "depthai/pipeline/node/SPIOut.hpp"
#include "depthai/pipeline/node/Script.hpp"
#include "depthai/pipeline/node/SpatialDetectionNetwork.hpp"
#include "depthai/pipeline/node/SpatialLocationCalculator.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"
#include "depthai/pipeline/node/SystemLogger.hpp"
#include "depthai/pipeline/node/UVC.hpp"
#include "depthai/pipeline/node/VideoEncoder.hpp"
#include "depthai/pipeline/node/Vpp.hpp"
#include "depthai/pipeline/node/Warp.hpp"
#include "depthai/pipeline/node/internal/XLinkIn.hpp"
#include "depthai/pipeline/node/internal/XLinkOut.hpp"
#include "depthai/properties/GlobalProperties.hpp"
#include "depthai/utility/RecordReplay.hpp"
#include "node/NodeBindings.hpp"
#include "pipeline/node/host/ReplayPrepare.hpp"

std::shared_ptr<dai::Node> createNode(dai::Pipeline& p, py::object class_, const std::shared_ptr<dai::Device>& device = nullptr) {
    auto nodeCreateMap = NodeBindings::getNodeCreateMap();
    for(auto& kv : nodeCreateMap) {
        auto& node = kv.first;
        auto& create = kv.second;
        if(node.is(class_)) {
            return create(p, class_, device);
        }
    }
    return nullptr;
}

static std::mutex startedPipelinesMtx;
static std::vector<std::weak_ptr<dai::PipelineImpl>> startedPipelines;

static void trackStartedPipeline(dai::Pipeline& pipeline) {
    std::shared_ptr<dai::PipelineImpl> impl = pipeline.impl()->shared_from_this();
    std::lock_guard<std::mutex> lock(startedPipelinesMtx);
    const auto isStaleOrSame = [&](const std::weak_ptr<dai::PipelineImpl>& tracked) {
        return tracked.expired() || (!tracked.owner_before(impl) && !impl.owner_before(tracked));
    };
    startedPipelines.erase(std::remove_if(startedPipelines.begin(), startedPipelines.end(), isStaleOrSame), startedPipelines.end());
    startedPipelines.push_back(impl);
}

static void stopStartedPipelines() {
    std::vector<std::weak_ptr<dai::PipelineImpl>> pipelines;
    {
        std::lock_guard<std::mutex> lock(startedPipelinesMtx);
        pipelines.swap(startedPipelines);
    }
    py::gil_scoped_release release;
    for(const auto& tracked : pipelines) {
        if(auto impl = tracked.lock()) {
            dai::Pipeline pipeline(std::move(impl));
            pipeline.stop();
            pipeline.wait();
        }
    }
}

template <typename F>
static void callWithoutGil(F&& f) {  // Not py::gil_scoped_release: its destructor is noexcept
    PyThreadState* state = PyEval_SaveThread();
    try {
        f();
#ifdef __GLIBCXX__
    } catch(abi::__forced_unwind&) {  // A Python task in f() hit pthread_exit during finalization: taking the GIL again would exit twice
        throw;
#endif
    } catch(...) {
        PyEval_RestoreThread(state);
        throw;
    }
    PyEval_RestoreThread(state);  // During finalization, CPython < 3.14 pthread_exits here; pybind11 rethrows the forced unwind
}

static void checkPythonSignals() {  // Long host work (a replay upload) calls it between steps, so Ctrl+C stops start()
    py::gil_scoped_acquire acquire;
    if(PyErr_CheckSignals() != 0) throw py::error_already_set();
}

static std::string pyQualifiedTypeName(py::handle type) {
    const auto attrAsString = [&](const char* name, const char* fallback) {
        return static_cast<std::string>(py::str(py::getattr(type, name, py::str(fallback))));
    };
    const auto module = attrAsString("__module__", "");
    const auto qualname = attrAsString("__qualname__", "?");
    if(module.empty() || module == "builtins") return qualname;
    return module + "." + qualname;
}

static std::shared_ptr<dai::Device> parseBoundNodeCreateArgs(py::handle class_, const py::args& args, const py::kwargs& kwargs) {
    const std::string context = "pipeline.create(" + pyQualifiedTypeName(class_) + ", ...)";
    const std::string expected = "a depthai.Device (as returned by pipeline.addDevice(...), or a depthai.Device instance) or None";

    if(args.size() > 1) {
        throw py::type_error(context + " takes at most one positional argument after the node class (an optional depthai.Device), but "
                             + std::to_string(args.size()) + " were given");
    }
    for(const auto& item : kwargs) {
        const auto key = item.first.cast<std::string>();
        if(key != "device") {
            throw py::type_error(context + " got an unexpected keyword argument '" + key
                                 + "'; the only keyword argument it accepts is 'device' (an optional depthai.Device)");
        }
    }
    const bool hasPositional = args.size() == 1;
    const bool hasKeyword = kwargs.contains("device");
    if(hasPositional && hasKeyword) {
        throw py::type_error(context + " got multiple values for argument 'device' (passed both positionally and as a keyword argument)");
    }
    if(!hasPositional && !hasKeyword) return nullptr;

    const py::object deviceArg = hasPositional ? py::object(args[0]) : py::object(kwargs["device"]);
    if(deviceArg.is_none()) return nullptr;
    if(py::isinstance<dai::Device>(deviceArg)) return deviceArg.cast<std::shared_ptr<dai::Device>>();

    std::string message = context + ": the 'device' argument must be " + expected + ", but got '" + pyQualifiedTypeName(py::type::of(deviceArg)) + "'.";
    if(py::isinstance<dai::DeviceInfo>(deviceArg)) {
        message +=
            " A depthai.DeviceInfo only identifies a device: connect it first with 'device = pipeline.addDevice(deviceInfo)' and pass the returned"
            " depthai.Device instead.";
    } else if(py::isinstance<py::str>(deviceArg)) {
        message +=
            " A string only identifies a device (by id, IP or name): connect it first with 'device = pipeline.addDevice(\"...\")' and pass the returned"
            " depthai.Device instead.";
    }
    throw py::type_error(message);
}

void PipelineBindings::bind(pybind11::module& m, void* pCallstack) {
    using namespace dai;

    py::class_<GlobalProperties> globalProperties(m, "GlobalProperties", DOC(dai, GlobalProperties));
    py::class_<DeviceProperties> deviceProperties(m, "DeviceProperties", DOC(dai, DeviceProperties));
    py::class_<RecordConfig> recordConfig(m, "RecordConfig", DOC(dai, RecordConfig));
    py::enum_<RecordFormat> recordFormat(m, "RecordFormat", DOC(dai, RecordFormat));
    py::enum_<HolisticReplayOnEnd> holisticReplayOnEnd(m, "HolisticReplayOnEnd", DOC(dai, HolisticReplayOnEnd));
    py::enum_<RecordConfig::RecordReplayState> recordState(recordConfig, "RecordReplayState", DOC(dai, RecordConfig, RecordReplayState));
    py::enum_<RecordConfig::CompressionLevel> recordCompression(recordConfig, "CompressionLevel", DOC(dai, RecordConfig, CompressionLevel));
    py::class_<RecordConfig::VideoEncoding> recordVideoConfig(recordConfig, "VideoEncoding", DOC(dai, RecordConfig, VideoEncoding));
    py::class_<RecordConfig::StreamConfig> recordStreamConfig(recordConfig, "StreamConfig", DOC(dai, RecordConfig, StreamConfig));
    py::class_<PipelineStateApi> pipelineStateApi(m, "PipelineStateApi", DOC(dai, PipelineStateApi));
    py::enum_<DeviceState>(m, "DeviceState", DOC(dai, DeviceState))
        .value("RUNNING", DeviceState::RUNNING)
        .value("DISCONNECTED", DeviceState::DISCONNECTED)
        .value("RECONNECTING", DeviceState::RECONNECTING)
        .value("FAILED", DeviceState::FAILED);
    py::enum_<HealthStatus>(m, "HealthStatus", DOC(dai, HealthStatus))
        .value("UNKNOWN", HealthStatus::UNKNOWN)
        .value("GOOD", HealthStatus::GOOD)
        .value("WARNING", HealthStatus::WARNING);
    py::enum_<HealthPart>(m, "HealthPart", DOC(dai, HealthPart))
        .value("CAMERA", HealthPart::CAMERA)
        .value("IMU", HealthPart::IMU)
        .value("TEMPERATURE", HealthPart::TEMPERATURE);
    py::class_<PartHealth>(m, "PartHealth", DOC(dai, PartHealth))
        .def(py::init<>())
        .def_readwrite("deviceId", &PartHealth::deviceId, DOC(dai, PartHealth, deviceId))
        .def_readwrite("part", &PartHealth::part, DOC(dai, PartHealth, part))
        .def_readwrite("socket", &PartHealth::socket, DOC(dai, PartHealth, socket))
        .def_readwrite("status", &PartHealth::status, DOC(dai, PartHealth, status))
        .def_readwrite("message", &PartHealth::message, DOC(dai, PartHealth, message));
    py::class_<NodesStateApi> nodesStateApi(m, "NodesStateApi", DOC(dai, NodesStateApi));
    py::class_<NodeStateApi> nodeStateApi(m, "NodeStateApi", DOC(dai, NodeStateApi));
    py::class_<Pipeline> pipeline(m, "Pipeline", DOC(dai, Pipeline, 2), py::release_gil_before_calling_cpp_dtor());
    py::module_::import("atexit").attr("register")(py::cpp_function(&stopStartedPipelines));
    py::enum_<Pipeline::AutoCalibrationMode> pipelineAutoCalibrationMode(pipeline, "AutoCalibrationMode");

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    pipelineAutoCalibrationMode.value("OFF", Pipeline::AutoCalibrationMode::OFF)
        .value("ON_START", Pipeline::AutoCalibrationMode::ON_START)
        .value("CONTINUOUS", Pipeline::AutoCalibrationMode::CONTINUOUS);

    globalProperties.def(py::init<>())
        .def_readwrite("pipelineName", &GlobalProperties::pipelineName)
        .def_readwrite("pipelineVersion", &GlobalProperties::pipelineVersion)
        .def_readwrite("multiDeviceCalibration", &GlobalProperties::multiDeviceCalibration)
        .def_readwrite("distortionRefinement", &GlobalProperties::distortionRefinement, DOC(dai, GlobalProperties, distortionRefinement));

    deviceProperties.def(py::init<>())
        .def_readwrite("calibData", &dai::DeviceProperties::calibData, DOC(dai, DeviceProperties, calibData))
        .def("setFrom", &DeviceProperties::setFrom, py::arg("other"), DOC(dai, DeviceProperties, setFrom))
        .def_readwrite("eepromId", &dai::DeviceProperties::eepromId, DOC(dai, DeviceProperties, eepromId))
        .def_readwrite("leonCssFrequencyHz", &DeviceProperties::leonCssFrequencyHz)
        .def_readwrite("leonMssFrequencyHz", &DeviceProperties::leonMssFrequencyHz)
        .def_readwrite("cameraTuningBlobSize", &DeviceProperties::cameraTuningBlobSize, DOC(dai, DeviceProperties, cameraTuningBlobSize))
        .def_readwrite("cameraTuningBlobUri", &DeviceProperties::cameraTuningBlobUri, DOC(dai, DeviceProperties, cameraTuningBlobUri))
        .def_readwrite("cameraSocketTuningBlobSize", &DeviceProperties::cameraSocketTuningBlobSize, DOC(dai, DeviceProperties, cameraSocketTuningBlobSize))
        .def_readwrite("cameraSocketTuningBlobUri", &DeviceProperties::cameraSocketTuningBlobUri, DOC(dai, DeviceProperties, cameraSocketTuningBlobUri))
        .def_readwrite("xlinkChunkSize", &DeviceProperties::xlinkChunkSize, DOC(dai, DeviceProperties, xlinkChunkSize))
        .def_readwrite("sippBufferSize", &DeviceProperties::sippBufferSize, DOC(dai, DeviceProperties, sippBufferSize))
        .def_readwrite("sippDmaBufferSize", &DeviceProperties::sippDmaBufferSize, DOC(dai, DeviceProperties, sippDmaBufferSize));

    recordVideoConfig.def(py::init<>())
        .def_readwrite("enabled", &RecordConfig::VideoEncoding::enabled, DOC(dai, RecordConfig, VideoEncoding, enabled))
        .def_readwrite("bitrate", &RecordConfig::VideoEncoding::bitrate, DOC(dai, RecordConfig, VideoEncoding, bitrate))
        .def_readwrite("profile", &RecordConfig::VideoEncoding::profile, DOC(dai, RecordConfig, VideoEncoding, profile))
        .def_readwrite("lossless", &RecordConfig::VideoEncoding::lossless, DOC(dai, RecordConfig, VideoEncoding, lossless))
        .def_readwrite("quality", &RecordConfig::VideoEncoding::quality, DOC(dai, RecordConfig, VideoEncoding, quality));

    recordState.value("NONE", RecordConfig::RecordReplayState::NONE)
        .value("RECORD", RecordConfig::RecordReplayState::RECORD)
        .value("REPLAY", RecordConfig::RecordReplayState::REPLAY);
    recordCompression.value("NONE", RecordConfig::CompressionLevel::NONE)
        .value("FASTEST", RecordConfig::CompressionLevel::FASTEST)
        .value("FAST", RecordConfig::CompressionLevel::FAST)
        .value("DEFAULT", RecordConfig::CompressionLevel::DEFAULT)
        .value("SLOW", RecordConfig::CompressionLevel::SLOW)
        .value("SLOWEST", RecordConfig::CompressionLevel::SLOWEST);

    recordFormat.value("VIDEO", RecordFormat::VIDEO, DOC(dai, RecordFormat, VIDEO))
        .value("RAW_FRAMES", RecordFormat::RAW_FRAMES, DOC(dai, RecordFormat, RAW_FRAMES));
    holisticReplayOnEnd.value("LOOP", HolisticReplayOnEnd::LOOP, DOC(dai, HolisticReplayOnEnd, LOOP))
        .value("STOP", HolisticReplayOnEnd::STOP, DOC(dai, HolisticReplayOnEnd, STOP))
        .value("NOTHING", HolisticReplayOnEnd::NOTHING, DOC(dai, HolisticReplayOnEnd, NOTHING));
    m.def("holisticReplayOnEndName", &holisticReplayOnEndName, py::arg("onEnd"), DOC(dai, holisticReplayOnEndName));
    m.def("holisticReplayOnEndFromString", &holisticReplayOnEndFromString, py::arg("text"), DOC(dai, holisticReplayOnEndFromString));
    recordStreamConfig.def(py::init<>()).def_readwrite("fps", &RecordConfig::StreamConfig::fps, DOC(dai, RecordConfig, StreamConfig, fps));

    recordConfig.def(py::init<>())
        .def_readwrite("state", &RecordConfig::state, DOC(dai, RecordConfig, state))
        .def_readwrite("outputDir", &RecordConfig::outputDir, DOC(dai, RecordConfig, outputDir))
        .def_readwrite("videoEncoding", &RecordConfig::videoEncoding, DOC(dai, RecordConfig, videoEncoding))
        .def_readwrite("compressionLevel", &RecordConfig::compressionLevel, DOC(dai, RecordConfig, compressionLevel))
        .def_readwrite("syncCameraOutputs", &RecordConfig::syncCameraOutputs, DOC(dai, RecordConfig, syncCameraOutputs))
        .def_readwrite("format", &RecordConfig::format, DOC(dai, RecordConfig, format))
        .def_readwrite("keepOnDevice", &RecordConfig::keepOnDevice, DOC(dai, RecordConfig, keepOnDevice))
        .def_readwrite("streams", &RecordConfig::streams, DOC(dai, RecordConfig, streams))
        .def_readwrite("replayOnEnd", &RecordConfig::replayOnEnd, DOC(dai, RecordConfig, replayOnEnd));

    pipelineStateApi.def("nodes", static_cast<NodesStateApi (PipelineStateApi::*)()>(&PipelineStateApi::nodes), DOC(dai, PipelineStateApi, nodes))
        .def("stateAsync",
             &PipelineStateApi::stateAsync,
             py::arg("callback"),
             py::arg("config") = std::nullopt,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, PipelineStateApi, stateAsync))
        .def("nodes",
             static_cast<NodesStateApi (PipelineStateApi::*)(const std::vector<Node::Id>&)>(&PipelineStateApi::nodes),
             py::arg("nodeIds"),
             DOC(dai, PipelineStateApi, nodes, 2))
        .def("nodes",
             static_cast<NodeStateApi (PipelineStateApi::*)(Node::Id)>(&PipelineStateApi::nodes),
             py::arg("nodeId"),
             DOC(dai, PipelineStateApi, nodes, 3));

    nodesStateApi.def("summary", &NodesStateApi::summary, DOC(dai, NodesStateApi, summary), py::call_guard<py::gil_scoped_release>())
        .def("detailed", &NodesStateApi::detailed, DOC(dai, NodesStateApi, detailed), py::call_guard<py::gil_scoped_release>())
        .def("outputs", &NodesStateApi::outputs, DOC(dai, NodesStateApi, outputs), py::call_guard<py::gil_scoped_release>())
        .def("inputs", &NodesStateApi::inputs, DOC(dai, NodesStateApi, inputs), py::call_guard<py::gil_scoped_release>())
        .def("otherTimings", &NodesStateApi::otherTimings, DOC(dai, NodesStateApi, otherTimings), py::call_guard<py::gil_scoped_release>());

    nodeStateApi.def("summary", &NodeStateApi::summary, DOC(dai, NodeStateApi, summary), py::call_guard<py::gil_scoped_release>())
        .def("events", &NodeStateApi::events, py::call_guard<py::gil_scoped_release>(), DOC(dai, NodeStateApi, events))
        .def("detailed", &NodeStateApi::detailed, DOC(dai, NodeStateApi, detailed), py::call_guard<py::gil_scoped_release>())
        .def("outputs",
             static_cast<std::unordered_map<std::string, NodeState::OutputQueueState> (NodeStateApi::*)()>(&NodeStateApi::outputs),
             DOC(dai, NodeStateApi, outputs),
             py::call_guard<py::gil_scoped_release>())
        .def("outputs",
             static_cast<std::unordered_map<std::string, NodeState::OutputQueueState> (NodeStateApi::*)(const std::vector<std::string>&)>(
                 &NodeStateApi::outputs),
             py::arg("outputNames"),
             DOC(dai, NodeStateApi, outputs, 2),
             py::call_guard<py::gil_scoped_release>())
        .def("outputs",
             static_cast<NodeState::OutputQueueState (NodeStateApi::*)(const std::string&)>(&NodeStateApi::outputs),
             py::arg("outputName"),
             DOC(dai, NodeStateApi, outputs, 3),
             py::call_guard<py::gil_scoped_release>())
        .def("inputs",
             static_cast<std::unordered_map<std::string, NodeState::InputQueueState> (NodeStateApi::*)()>(&NodeStateApi::inputs),
             DOC(dai, NodeStateApi, inputs),
             py::call_guard<py::gil_scoped_release>())
        .def("inputs",
             static_cast<std::unordered_map<std::string, NodeState::InputQueueState> (NodeStateApi::*)(const std::vector<std::string>&)>(&NodeStateApi::inputs),
             py::arg("inputNames"),
             DOC(dai, NodeStateApi, inputs, 2),
             py::call_guard<py::gil_scoped_release>())
        .def("inputs",
             static_cast<NodeState::InputQueueState (NodeStateApi::*)(const std::string&)>(&NodeStateApi::inputs),
             py::arg("inputName"),
             DOC(dai, NodeStateApi, inputs, 3),
             py::call_guard<py::gil_scoped_release>())
        .def("otherTimings",
             static_cast<std::unordered_map<std::string, NodeState::Timing> (NodeStateApi::*)()>(&NodeStateApi::otherTimings),
             DOC(dai, NodeStateApi, otherTimings),
             py::call_guard<py::gil_scoped_release>())
        .def("otherTimings",
             static_cast<std::unordered_map<std::string, NodeState::Timing> (NodeStateApi::*)(const std::vector<std::string>&)>(&NodeStateApi::otherTimings),
             py::arg("timingNames"),
             DOC(dai, NodeStateApi, otherTimings, 2),
             py::call_guard<py::gil_scoped_release>())
        .def("otherTimings",
             static_cast<NodeState::Timing (NodeStateApi::*)(const std::string&)>(&NodeStateApi::otherTimings),
             py::arg("timingName"),
             DOC(dai, NodeStateApi, otherTimings),
             py::call_guard<py::gil_scoped_release>());

    pipeline
        .def(py::init([](bool createImplicitDevice) {
                 if(createImplicitDevice) {  // deviceSearchHelper: it checks for Python interrupts while it searches
                     dai::DeviceInfo deviceInfo = deviceSearchHelper<dai::Device>();
                     auto device = std::make_shared<dai::Device>(deviceInfo);
                     return new Pipeline(device);
                 }

                 assert(createImplicitDevice == false);
                 return new Pipeline(createImplicitDevice);
             }),
             py::arg("createImplicitDevice") = true,
             DOC(dai, Pipeline, Pipeline))
        .def(py::init<std::shared_ptr<Device>>(), py::arg("defaultDevice"), DOC(dai, Pipeline, Pipeline))
        .def("getSourceNodes", &dai::Pipeline::getSourceNodes, DOC(dai, Pipeline, getSourceNodes))
        .def("getConnections", &dai::Pipeline::getConnections, DOC(dai, Pipeline, getConnections))
        .def("setGlobalProperties", &dai::Pipeline::setGlobalProperties, py::arg("globalProperties"), DOC(dai, Pipeline, setGlobalProperties))
        .def("enableDistortionRefinement", &dai::Pipeline::enableDistortionRefinement, py::arg("enable") = true, DOC(dai, Pipeline, enableDistortionRefinement))
        .def("isDistortionRefinementEnabled", &dai::Pipeline::isDistortionRefinementEnabled, DOC(dai, Pipeline, isDistortionRefinementEnabled))
        .def("setOpenVINOVersion", &dai::Pipeline::setOpenVINOVersion, py::arg("version"), DOC(dai, Pipeline, setOpenVINOVersion))
        .def("isHolisticRecordEnabled", &dai::Pipeline::isHolisticRecordEnabled, DOC(dai, Pipeline, isHolisticRecordEnabled))
        .def("isHolisticReplayEnabled", &dai::Pipeline::isHolisticReplayEnabled, DOC(dai, Pipeline, isHolisticReplayEnabled))
        .def("isPipelineDebuggingEnabled", &dai::Pipeline::isPipelineDebuggingEnabled, DOC(dai, Pipeline, isPipelineDebuggingEnabled))
        .def("getPipelineStateOut", &dai::Pipeline::getPipelineStateOut, DOC(dai, Pipeline, getPipelineStateOut))
        .def("getPipelineStateRequest", &dai::Pipeline::getPipelineStateRequest, DOC(dai, Pipeline, getPipelineStateRequest))
        .def("__enter__", [](Pipeline& p) -> Pipeline& { return p; })
        .def("__exit__",
             [](Pipeline& d, py::object type, py::object value, py::object traceback) {
                 py::gil_scoped_release release;
                 d.stop();
                 d.wait();
             })
        .def("getGlobalProperties", &Pipeline::getGlobalProperties, DOC(dai, Pipeline, getGlobalProperties))
        .def(
            "setMultiDeviceCalibration",
            [](Pipeline& p, std::vector<MultiDeviceExtrinsics> graph) {
                py::gil_scoped_release release;
                p.setMultiDeviceCalibration(std::move(graph));
            },
            py::arg("graph"),
            DOC(dai, Pipeline, setMultiDeviceCalibration))
        .def("getMultiDeviceCalibration", &Pipeline::getMultiDeviceCalibration, DOC(dai, Pipeline, getMultiDeviceCalibration))
        .def(
            "clearMultiDeviceCalibration",
            [](Pipeline& p) {
                py::gil_scoped_release release;
                p.clearMultiDeviceCalibration();
            },
            DOC(dai, Pipeline, clearMultiDeviceCalibration))
        .def("setDefaultDeviceProperties",
             &Pipeline::setDefaultDeviceProperties,
             py::call_guard<py::gil_scoped_release>(),
             py::arg("deviceProperties"),
             DOC(dai, Pipeline, setDefaultDeviceProperties))
        .def("getDefaultDeviceProperties",
             &Pipeline::getDefaultDeviceProperties,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, Pipeline, getDefaultDeviceProperties))
        .def("remove", &Pipeline::remove, py::arg("node"), DOC(dai, Pipeline, remove))
        .def("getAllNodes", static_cast<std::vector<std::shared_ptr<Node>> (Pipeline::*)() const>(&Pipeline::getAllNodes), DOC(dai, Pipeline, getAllNodes))
        .def("getNode", static_cast<std::shared_ptr<Node> (Pipeline::*)(Node::Id)>(&Pipeline::getNode), DOC(dai, Pipeline, getNode))
        .def("getAssetManager",
             static_cast<const AssetManager& (Pipeline::*)() const>(&Pipeline::getAssetManager),
             py::return_value_policy::reference_internal,
             DOC(dai, Pipeline, getAssetManager))
        .def("getAssetManager",
             static_cast<AssetManager& (Pipeline::*)()>(&Pipeline::getAssetManager),
             py::return_value_policy::reference_internal,
             DOC(dai, Pipeline, getAssetManager))
        .def("setCameraTuningBlobPath",
             py::overload_cast<const fs::path&>(&Pipeline::setCameraTuningBlobPath),
             py::arg("path"),
             DOC(dai, Pipeline, setCameraTuningBlobPath))
        .def("setCameraTuningBlobPath",
             py::overload_cast<CameraBoardSocket, const fs::path&>(&Pipeline::setCameraTuningBlobPath),
             py::arg("socket"),
             py::arg("path"),
             DOC(dai, Pipeline, setCameraTuningBlobPath, 2))
        .def("setCameraTuningBlobPath",
             py::overload_cast<const std::shared_ptr<Device>&, const fs::path&>(&Pipeline::setCameraTuningBlobPath),
             py::arg("device"),
             py::arg("path"),
             DOC(dai, Pipeline, setCameraTuningBlobPath, 3))
        .def("setCameraTuningBlobPath",
             py::overload_cast<const std::shared_ptr<Device>&, CameraBoardSocket, const fs::path&>(&Pipeline::setCameraTuningBlobPath),
             py::arg("device"),
             py::arg("socket"),
             py::arg("path"),
             DOC(dai, Pipeline, setCameraTuningBlobPath, 4))
        .def("setXLinkChunkSize", py::overload_cast<int>(&Pipeline::setXLinkChunkSize), py::arg("sizeBytes"), DOC(dai, Pipeline, setXLinkChunkSize))
        .def("setXLinkChunkSize",
             py::overload_cast<const std::shared_ptr<Device>&, int>(&Pipeline::setXLinkChunkSize),
             py::arg("device"),
             py::arg("sizeBytes"),
             DOC(dai, Pipeline, setXLinkChunkSize, 2))
        .def("setSippBufferSize", py::overload_cast<int>(&Pipeline::setSippBufferSize), py::arg("sizeBytes"), DOC(dai, Pipeline, setSippBufferSize))
        .def("setSippBufferSize",
             py::overload_cast<const std::shared_ptr<Device>&, int>(&Pipeline::setSippBufferSize),
             py::arg("device"),
             py::arg("sizeBytes"),
             DOC(dai, Pipeline, setSippBufferSize, 2))
        .def("setSippDmaBufferSize", py::overload_cast<int>(&Pipeline::setSippDmaBufferSize), py::arg("sizeBytes"), DOC(dai, Pipeline, setSippDmaBufferSize))
        .def("setSippDmaBufferSize",
             py::overload_cast<const std::shared_ptr<Device>&, int>(&Pipeline::setSippDmaBufferSize),
             py::arg("device"),
             py::arg("sizeBytes"),
             DOC(dai, Pipeline, setSippDmaBufferSize, 2))
        .def("setCalibrationData",
             py::overload_cast<CalibrationHandler>(&Pipeline::setCalibrationData),
             py::arg("calibrationDataHandler"),
             DOC(dai, Pipeline, setCalibrationData))
        .def("setCalibrationData",
             py::overload_cast<const std::shared_ptr<Device>&, const CalibrationHandler&>(&Pipeline::setCalibrationData),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             py::arg("calibrationDataHandler"),
             DOC(dai, Pipeline, setCalibrationData, 2))
        .def("getCalibrationData", py::overload_cast<>(&Pipeline::getCalibrationData, py::const_), DOC(dai, Pipeline, getCalibrationData))
        .def("getCalibrationData",
             py::overload_cast<const std::shared_ptr<Device>&>(&Pipeline::getCalibrationData, py::const_),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             DOC(dai, Pipeline, getCalibrationData, 2))
        .def("isCalibrationDataAvailable",
             py::overload_cast<>(&Pipeline::isCalibrationDataAvailable, py::const_),
             DOC(dai, Pipeline, isCalibrationDataAvailable))
        .def("isCalibrationDataAvailable",
             py::overload_cast<const std::shared_ptr<Device>&>(&Pipeline::isCalibrationDataAvailable, py::const_),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             DOC(dai, Pipeline, isCalibrationDataAvailable, 2))
        .def("setEepromData", py::overload_cast<std::optional<EepromData>>(&Pipeline::setEepromData), py::arg("eepromData"), DOC(dai, Pipeline, setEepromData))
        .def("setEepromData",
             py::overload_cast<const std::shared_ptr<Device>&, const std::optional<EepromData>&>(&Pipeline::setEepromData),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             py::arg("eepromData"),
             DOC(dai, Pipeline, setEepromData, 2))
        .def("getEepromData", py::overload_cast<>(&Pipeline::getEepromData, py::const_), DOC(dai, Pipeline, getEepromData))
        .def("getEepromData",
             py::overload_cast<const std::shared_ptr<Device>&>(&Pipeline::getEepromData, py::const_),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             DOC(dai, Pipeline, getEepromData, 2))
        .def("getEepromId", py::overload_cast<>(&Pipeline::getEepromId, py::const_), DOC(dai, Pipeline, getEepromId))
        .def("getEepromId",
             py::overload_cast<const std::shared_ptr<Device>&>(&Pipeline::getEepromId, py::const_),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             DOC(dai, Pipeline, getEepromId, 2))
        .def("setDeviceProperties",
             &Pipeline::setDeviceProperties,
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             py::arg("deviceProperties"),
             DOC(dai, Pipeline, setDeviceProperties))
        .def("getDeviceProperties",
             &Pipeline::getDeviceProperties,
             py::call_guard<py::gil_scoped_release>(),
             py::arg("device"),
             DOC(dai, Pipeline, getDeviceProperties))
        .def("getDeviceConfig", py::overload_cast<>(&Pipeline::getDeviceConfig, py::const_), DOC(dai, Pipeline, getDeviceConfig))
        .def("getDeviceConfig",
             py::overload_cast<const std::shared_ptr<Device>&>(&Pipeline::getDeviceConfig, py::const_),
             py::arg("device"),
             DOC(dai, Pipeline, getDeviceConfig, 2))
        .def("serializeToJson", &Pipeline::serializeToJson, py::arg("includeAssets") = true, DOC(dai, Pipeline, serializeToJson))
        .def("setBoardConfig", py::overload_cast<BoardConfig>(&Pipeline::setBoardConfig), DOC(dai, Pipeline, setBoardConfig))
        .def("setBoardConfig",
             py::overload_cast<const std::shared_ptr<Device>&, const BoardConfig&>(&Pipeline::setBoardConfig),
             py::arg("device"),
             py::arg("board"),
             DOC(dai, Pipeline, setBoardConfig, 2))
        .def("getBoardConfig", py::overload_cast<>(&Pipeline::getBoardConfig, py::const_), DOC(dai, Pipeline, getBoardConfig))
        .def("getBoardConfig",
             py::overload_cast<const std::shared_ptr<Device>&>(&Pipeline::getBoardConfig, py::const_),
             py::arg("device"),
             DOC(dai, Pipeline, getBoardConfig, 2))
        .def("setAutoCalibrationMode", &Pipeline::setAutoCalibrationMode, py::arg("mode"))
        .def("getAutoCalibrationMode", &Pipeline::getAutoCalibrationMode)
        .def("setAutoCalibrationWorldConstraints",
             &Pipeline::setAutoCalibrationWorldConstraints,
             py::arg("constraints"),
             DOC(dai, Pipeline, setAutoCalibrationWorldConstraints))
        .def("setAutoCalibrationWorldConstraintsFromJson",
             &Pipeline::setAutoCalibrationWorldConstraintsFromJson,
             py::arg("json"),
             DOC(dai, Pipeline, setAutoCalibrationWorldConstraintsFromJson))
        .def("setAutoCalibrationWorldConstraintsFromFile",
             &Pipeline::setAutoCalibrationWorldConstraintsFromFile,
             py::arg("path"),
             DOC(dai, Pipeline, setAutoCalibrationWorldConstraintsFromFile))
        .def("clearAutoCalibrationWorldConstraints", &Pipeline::clearAutoCalibrationWorldConstraints, DOC(dai, Pipeline, clearAutoCalibrationWorldConstraints))
        .def("getAutoCalibrationWorldConstraints", &Pipeline::getAutoCalibrationWorldConstraints, DOC(dai, Pipeline, getAutoCalibrationWorldConstraints))
        .def("getDefaultDevice", static_cast<std::shared_ptr<Device> (Pipeline::*)()>(&Pipeline::getDefaultDevice), DOC(dai, Pipeline, getDefaultDevice))
        .def("addDevice", py::overload_cast<std::shared_ptr<Device>>(&Pipeline::addDevice), py::arg("device"), DOC(dai, Pipeline, addDevice))
        .def("addDevice",
             py::overload_cast<const DeviceInfo&>(&Pipeline::addDevice),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("deviceInfo"),
             DOC(dai, Pipeline, addDevice, 2))
        .def("addDevice",
             py::overload_cast<const std::string&>(&Pipeline::addDevice),
             py::call_guard<py::gil_scoped_release>(),
             py::arg("idOrIpOrName"),
             DOC(dai, Pipeline, addDevice, 3))
        .def("getDevices", &Pipeline::getDevices, DOC(dai, Pipeline, getDevices))
        .def("getDeviceState", &Pipeline::getDeviceState, py::arg("device"), DOC(dai, Pipeline, getDeviceState))
        .def("setDeviceStateCallback", &Pipeline::setDeviceStateCallback, py::arg("callback"), DOC(dai, Pipeline, setDeviceStateCallback))
        .def("getHealth", &Pipeline::getHealth, py::call_guard<py::gil_scoped_release>(), DOC(dai, Pipeline, getHealth))
        .def("setHealthCallback", &Pipeline::setHealthCallback, py::arg("callback"), DOC(dai, Pipeline, setHealthCallback))
        .def("setHealthMonitoring", &Pipeline::setHealthMonitoring, py::arg("enable"), DOC(dai, Pipeline, setHealthMonitoring))
        .def("setStopOnDeviceLoss", &Pipeline::setStopOnDeviceLoss, py::arg("stop"), DOC(dai, Pipeline, setStopOnDeviceLoss))
        .def("getStopOnDeviceLoss", &Pipeline::getStopOnDeviceLoss, DOC(dai, Pipeline, getStopOnDeviceLoss))
        .def(
            "add",
            [](Pipeline& p, std::shared_ptr<Node> hostNode) {
                p.add(hostNode);
                return hostNode;
            },
            py::keep_alive<1, 2>())
        .def(
            "create",
            [](dai::Pipeline& p, py::object class_, const py::args& args, const py::kwargs& kwargs) {
                py::object issubclass = py::module::import("builtins").attr("issubclass");
                py::object nodeClass = py::module::import("depthai").attr("node").attr("ThreadedHostNode");
                auto isSubclass = issubclass(class_, nodeClass).cast<bool>();

                const auto nodeModule = class_.attr("__module__").cast<std::string>();
                auto isFromBindings = nodeModule == "depthai.node" || nodeModule == "depthai.beta.node";

                py::object colorCameraClass = py::module::import("depthai").attr("node").attr("ColorCamera");
                py::object monoCameraClass = py::module::import("depthai").attr("node").attr("MonoCamera");
                if(class_.is(colorCameraClass)) {
                    PyErr_WarnEx(PyExc_FutureWarning, "ColorCamera node is deprecated. Use Camera node instead.", 1);
                }

                if(class_.is(monoCameraClass)) {
                    PyErr_WarnEx(PyExc_FutureWarning, "MonoCamera node is deprecated. Use Camera node instead.", 1);
                }
                if(isSubclass && !isFromBindings) {
                    setImplicitPipeline(&p);
                    std::shared_ptr<Node> hostNode;
                    try {
                        auto nodeObject = class_(*args, **kwargs);
                        nodeObject.attr("_setPythonNodeName")(class_.attr("__name__").cast<std::string>());
                        hostNode = py::cast<std::shared_ptr<node::ThreadedHostNode>>(nodeObject);
                    } catch(...) {
                        delImplicitPipeline();
                        throw;
                    }
                    delImplicitPipeline();
                    auto allNodes = p.getAllNodes();
                    auto found = false;
                    for(auto& n : allNodes) {
                        if(n == hostNode) {
                            found = true;
                            break;
                        }
                    }
                    if(!found) {
                        throw std::invalid_argument("Internal error: Node wasn't added to the pipeline");
                    }
                    return hostNode;
                }
                const auto explicitDevice = parseBoundNodeCreateArgs(class_, args, kwargs);  // Strict: a wrong argument raises, never a silent default device
                auto node = createNode(p, class_, explicitDevice);
                if(node == nullptr) {
                    throw std::invalid_argument(std::string(py::str(class_)) + " is not a subclass of depthai.node");
                }
                return node;
            },
            py::keep_alive<1, 0>())
        .def("start",
             [](Pipeline& p) {
                 trackStartedPipeline(p);
                 dai::node::ScopedInterruptCheck interrupt(checkPythonSignals);
                 callWithoutGil([&p] { p.start(); });
             })
        .def("wait", [](Pipeline& p) { callWithoutGil([&p] { p.wait(); }); })
        .def("stop", &Pipeline::stop, py::call_guard<py::gil_scoped_release>(), DOC(dai, Pipeline, stop))
        .def("run",
             [](Pipeline& p) {
                 trackStartedPipeline(p);
                 {
                     dai::node::ScopedInterruptCheck interrupt(checkPythonSignals);
                     py::gil_scoped_release release;
                     p.start();
                 }
                 static constexpr double timeoutSeconds = 0.1;
                 while(p.isRunning()) {
                     callWithoutGil([&p] { p.processTasks(false, timeoutSeconds); });
                     if(PyErr_CheckSignals() != 0) throw py::error_already_set();
                 }
                 callWithoutGil([&p] { p.stop(); });  // stop() joins RecordVideo threads, and a status callback can need the GIL
             })
        .def("build",
             [](Pipeline& p) {
                 dai::node::ScopedInterruptCheck interrupt(checkPythonSignals);
                 p.build();
             })
        .def("isBuilt", &Pipeline::isBuilt)
        .def("isRunning", &Pipeline::isRunning)
        .def("processTasks", &Pipeline::processTasks, py::arg("waitForTasks") = false, py::arg("timeoutSeconds") = -1.0)
        .def("enableHolisticRecord", &Pipeline::enableHolisticRecord, py::arg("recordConfig"), DOC(dai, Pipeline, enableHolisticRecord))
        .def("enableHolisticReplay",
             py::overload_cast<const std::string&, std::optional<HolisticReplayOnEnd>>(&Pipeline::enableHolisticReplay),
             py::arg("recordingPath"),
             py::arg("onEnd") = std::nullopt,
             DOC(dai, Pipeline, enableHolisticReplay))
        .def("enablePipelineDebugging", &Pipeline::enablePipelineDebugging, py::arg("enable") = true, DOC(dai, Pipeline, enablePipelineDebugging))
        .def("getPipelineState", &Pipeline::getPipelineState, DOC(dai, Pipeline, getPipelineState));
    ;
}
