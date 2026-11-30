#include "Common.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/node/ToF.hpp"
#include "depthai/utility/CompilerWarnings.hpp"

void bind_tof(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace dai::node;
    using namespace pybind11::literals;

    py::class_<ToFProperties> tofProperties(m, "ToFProperties", DOC(dai, ToFProperties));
    auto tofBase = ADD_NODE(ToFBase);
    auto tof = ADD_NODE_DERIVED(ToF, DeviceNodeGroup);

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    tofProperties.def(py::init<>());

    tofProperties.def_readwrite("boardSocket", &dai::ToFProperties::boardSocket, DOC(dai, ToFProperties, boardSocket))
        .def_readwrite("cameraName", &dai::ToFProperties::cameraName, DOC(dai, ToFProperties, cameraName))
        .def_readwrite("fps", &dai::ToFProperties::fps, DOC(dai, ToFProperties, fps))
        .def_readwrite("imageOrientation", &dai::ToFProperties::imageOrientation, DOC(dai, ToFProperties, imageOrientation))
        .def_readwrite("numFramesPoolRaw", &dai::ToFProperties::numFramesPoolRaw, DOC(dai, ToFProperties, numFramesPoolRaw))
        .def_readwrite("initialConfig", &ToFProperties::initialConfig, DOC(dai, ToFProperties, initialConfig))
        .def_readwrite("numFramesPool", &ToFProperties::numFramesPool, DOC(dai, ToFProperties, numFramesPool))
        .def_readwrite("numShaves", &ToFProperties::numShaves, DOC(dai, ToFProperties, numShaves))
        .def_readwrite("warpHwIds", &ToFProperties::warpHwIds, DOC(dai, ToFProperties, warpHwIds))
        .def_readwrite("enableUndistortion", &ToFProperties::enableUndistortion, DOC(dai, ToFProperties, enableUndistortion))
        .def_readwrite("modulationFrequenciesHz", &ToFProperties::modulationFrequenciesHz, DOC(dai, ToFProperties, modulationFrequenciesHz));

    tofBase.def_readonly("inputConfig", &ToFBase::inputConfig, DOC(dai, node, ToFBase, inputConfig), DOC(dai, node, ToFBase, inputConfig))
        .def_readonly("depth", &ToFBase::depth, DOC(dai, node, ToFBase, depth), DOC(dai, node, ToFBase, depth))
        .def_readonly("amplitude", &ToFBase::amplitude, DOC(dai, node, ToFBase, amplitude), DOC(dai, node, ToFBase, amplitude))
        .def_readonly("intensity", &ToFBase::intensity, DOC(dai, node, ToFBase, intensity), DOC(dai, node, ToFBase, intensity))
        .def_readonly("confidence", &ToFBase::confidence, DOC(dai, node, ToFBase, confidence), DOC(dai, node, ToFBase, confidence))
        .def_readonly("phase", &ToFBase::phase, DOC(dai, node, ToFBase, phase), DOC(dai, node, ToFBase, phase))
        .def_readonly("raw", &ToFBase::raw, DOC(dai, node, ToFBase, raw), DOC(dai, node, ToFBase, raw))
        .def_readonly("initialConfig", &ToFBase::initialConfig, DOC(dai, node, ToFBase, initialConfig), DOC(dai, node, ToFBase, initialConfig))
        .def("build",
             py::overload_cast<CameraBoardSocket, ToFConfig::Profile, std::optional<float>>(&ToFBase::build),
             "boardSocket"_a = CameraBoardSocket::AUTO,
             "profile"_a = ToFConfig::Profile::MID_RANGE,
             "fps"_a = std::nullopt,
             DOC(dai, node, ToFBase, build))
        .def("build",
             py::overload_cast<CameraBoardSocket, ToFConfig::Profile, std::optional<float>, const std::vector<float>&>(&ToFBase::build),
             "boardSocket"_a = CameraBoardSocket::AUTO,
             "profile"_a = ToFConfig::Profile::MID_RANGE,
             "fps"_a = std::nullopt,
             "modulationFrequenciesMHz"_a,
             DOC(dai, node, ToFBase, build, 2))
        .def("getModulationFrequencies", &ToFBase::getModulationFrequencies, DOC(dai, node, ToFBase, getModulationFrequencies))
        .def("setOutputUndistortion", &ToFBase::setOutputUndistortion, "enable"_a, DOC(dai, node, ToFBase, setOutputUndistortion))
        .def("getBoardSocket", &ToFBase::getBoardSocket, DOC(dai, node, ToFBase, getBoardSocket));

    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    tof.def_property_readonly(
           "tofBaseNode", [](const ToF& self) -> const dai::node::ToFBase& { return self.tofBaseNode; }, DOC(dai, node, ToF, tofBaseNode))
        .def_static("create", &ToF::create, "device"_a, DOC(dai, node, ToF, create))
        .def("build",
             py::overload_cast<CameraBoardSocket, ImageFiltersPresetMode, std::optional<float>>(&ToF::build),
             "boardSocket"_a = CameraBoardSocket::AUTO,
             "presetMode"_a = ImageFiltersPresetMode::TOF_MID_RANGE,
             "fps"_a = std::nullopt,
             DOC(dai, node, ToF, build))
        .def("build",
             py::overload_cast<CameraBoardSocket, ToFConfig::Profile, std::optional<float>>(&ToF::build),
             "boardSocket"_a = CameraBoardSocket::AUTO,
             "profile"_a = ToFConfig::Profile::MID_RANGE,
             "fps"_a = std::nullopt)
        .def("build",
             py::overload_cast<CameraBoardSocket, ToFConfig::Profile, std::optional<float>, const std::vector<float>&>(&ToF::build),
             "boardSocket"_a = CameraBoardSocket::AUTO,
             "profile"_a = ToFConfig::Profile::MID_RANGE,
             "fps"_a = std::nullopt,
             "modulationFrequenciesMHz"_a,
             DOC(dai, node, ToF, build, 3))
        .def("setOutputUndistortion", &ToF::setOutputUndistortion, "enable"_a, DOC(dai, node, ToF, setOutputUndistortion))
        .def("getInitialConfig", [&](const ToF& self) { return *self.tofBaseNode.initialConfig; })
        .def("setInitialConfig", [&](ToF& self, ToFConfig& config) { self.tofBaseNode.initialConfig = std::make_shared<ToFConfig>(config); });
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    tof.def_property_readonly(
        "imageFiltersNode",
        [](const ToF& self) -> const dai::node::ImageFilters& {
            if(self.imageFiltersNode == nullptr) {
                throw std::runtime_error("imageFiltersNode is not available on this platform");
            }
            return *self.imageFiltersNode;
        },
        DOC(dai, node, ToF, imageFiltersNode));
#endif

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    tof.def_property_readonly(
           "inputConfig",
           [](ToF& self) -> Node::Input& { return self.inputConfig; },
           py::return_value_policy::reference_internal,
           DOC(dai, node, ToF, inputConfig))
        .def_property_readonly(
            "rawDepth", [](const ToF& self) -> const dai::DeviceNode::Output& { return self.rawDepth; }, DOC(dai, node, ToF, rawDepth))
        .def_property_readonly(
            "depth", [](const ToF& self) -> const dai::DeviceNode::Output& { return self.depth; }, DOC(dai, node, ToF, depth))
        .def_property_readonly(
            "amplitude", [](const ToF& self) -> const dai::DeviceNode::Output& { return self.amplitude; }, DOC(dai, node, ToF, amplitude))
        .def_property_readonly(
            "intensity", [](const ToF& self) -> const dai::DeviceNode::Output& { return self.intensity; }, DOC(dai, node, ToF, intensity))
        .def_property_readonly(
            "phase", [](const ToF& self) -> const dai::DeviceNode::Output& { return self.phase; }, DOC(dai, node, ToF, phase))
        .def_property_readonly(
            "confidence", [](const ToF& self) -> const dai::DeviceNode::Output& { return self.confidence; }, DOC(dai, node, ToF, confidence))
        .def_property_readonly(
            "raw", [](const ToF& self) -> const dai::DeviceNode::Output& { return self.raw; }, DOC(dai, node, ToF, raw))
        .def_property_readonly(
            "tofBaseInputConfig",
            [](const ToF& self) -> const dai::DeviceNode::Input& { return self.tofBaseInputConfig; },
            DOC(dai, node, ToF, tofBaseInputConfig));
    #ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    tof.def_property_readonly(
        "imageFiltersInputConfig",
        [](const ToF& self) -> const dai::DeviceNode::Input& {
            if(self.imageFiltersInputConfig == nullptr) {
                throw std::runtime_error("imageFiltersInputConfig is not available on this platform");
            }
            return *self.imageFiltersInputConfig;
        },
        DOC(dai, node, ToF, imageFiltersInputConfig));
    #endif
#endif

    daiNodeModule.attr("ToFBase").attr("Properties") = tofProperties;
}
