#include "Common.hpp"
#include "NodeBindings.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"
#include "depthai/utility/CompilerWarnings.hpp"

DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING

namespace {

void warnDeprecated(const char* message) {
    if(PyErr_WarnEx(PyExc_FutureWarning, message, 1) < 0) {
        throw pybind11::error_already_set();
    }
}

template <typename... Args>
auto deprecatedMethod(void (dai::node::StereoDepth::*method)(Args...), const char* message) {
    return [method, message](dai::node::StereoDepth& self, Args... args) {
        warnDeprecated(message);
        (self.*method)(std::forward<Args>(args)...);
    };
}

template <typename T>
auto deprecatedMember(T dai::node::StereoDepth::*member, const char* message) {
    return [member, message](dai::node::StereoDepth& self) -> T& {
        warnDeprecated(message);
        return self.*member;
    };
}

}  // namespace

void bind_stereodepth(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace dai::node;

    auto stereoDepth = ADD_NODE(StereoDepth);
    py::class_<StereoDepthProperties> stereoDepthProperties(m, "StereoDepthProperties", DOC(dai, StereoDepthProperties));
    py::class_<StereoDepthProperties::RectificationMesh> rectificationMesh(
        stereoDepthProperties, "RectificationMesh", DOC(dai, StereoDepthProperties, RectificationMesh));
    py::enum_<StereoDepth::PresetMode> stereoDepthPresetMode(stereoDepth, "PresetMode", DOC(dai, node, StereoDepth, PresetMode));

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    rectificationMesh
        .def_readwrite("meshLeftUri", &StereoDepthProperties::RectificationMesh::meshLeftUri, DOC(dai, StereoDepthProperties, RectificationMesh, meshLeftUri))
        .def_readwrite(
            "meshRightUri", &StereoDepthProperties::RectificationMesh::meshRightUri, DOC(dai, StereoDepthProperties, RectificationMesh, meshRightUri))
        .def_readwrite("meshSize", &StereoDepthProperties::RectificationMesh::meshSize, DOC(dai, StereoDepthProperties, RectificationMesh, meshSize))
        .def_readwrite("stepWidth", &StereoDepthProperties::RectificationMesh::stepWidth, DOC(dai, StereoDepthProperties, RectificationMesh, stepWidth))
        .def_readwrite("stepHeight", &StereoDepthProperties::RectificationMesh::stepHeight, DOC(dai, StereoDepthProperties, RectificationMesh, stepHeight))
        .def("expectedSize",
             &StereoDepthProperties::RectificationMesh::expectedSize,
             py::arg("width"),
             py::arg("height"),
             DOC(dai, StereoDepthProperties, RectificationMesh, expectedSize));

    stereoDepthProperties.def(py::init<>());

    stereoDepthProperties.def_readwrite("enableFrameSync", &dai::StereoDepthProperties::enableFrameSync, DOC(dai, StereoDepthProperties, enableFrameSync))
        .def_readwrite("initialConfig", &StereoDepthProperties::initialConfig, DOC(dai, StereoDepthProperties, initialConfig))
        .def_readwrite("depthAlignCamera", &StereoDepthProperties::depthAlignCamera, DOC(dai, StereoDepthProperties, depthAlignCamera))
        .def_readwrite("enableRectification", &StereoDepthProperties::enableRectification, DOC(dai, StereoDepthProperties, enableRectification))
        .def_readwrite("rectifyEdgeFillColor", &StereoDepthProperties::rectifyEdgeFillColor, DOC(dai, StereoDepthProperties, rectifyEdgeFillColor))
        .def_readwrite("width", &StereoDepthProperties::width, DOC(dai, StereoDepthProperties, width))
        .def_readwrite("height", &StereoDepthProperties::height, DOC(dai, StereoDepthProperties, height))
        .def_readwrite("outWidth", &StereoDepthProperties::outWidth, DOC(dai, StereoDepthProperties, outWidth))
        .def_readwrite("outHeight", &StereoDepthProperties::outHeight, DOC(dai, StereoDepthProperties, outHeight))
        .def_readwrite("outKeepAspectRatio", &StereoDepthProperties::outKeepAspectRatio, DOC(dai, StereoDepthProperties, outKeepAspectRatio))
        .def_readwrite("mesh", &StereoDepthProperties::mesh, DOC(dai, StereoDepthProperties, mesh))
        .def_readwrite("enableRuntimeStereoModeSwitch",
                       &StereoDepthProperties::enableRuntimeStereoModeSwitch,
                       DOC(dai, StereoDepthProperties, enableRuntimeStereoModeSwitch))
        .def_readwrite("numFramesPool", &StereoDepthProperties::numFramesPool, DOC(dai, StereoDepthProperties, numFramesPool))
        .def_readwrite("numPostProcessingShaves", &StereoDepthProperties::numPostProcessingShaves, DOC(dai, StereoDepthProperties, numPostProcessingShaves))
        .def_readwrite("numPostProcessingMemorySlices",
                       &StereoDepthProperties::numPostProcessingMemorySlices,
                       DOC(dai, StereoDepthProperties, numPostProcessingMemorySlices))
        .def_readwrite(
            "focalLengthFromCalibration", &StereoDepthProperties::focalLengthFromCalibration, DOC(dai, StereoDepthProperties, focalLengthFromCalibration))
        .def_readwrite(
            "useHomographyRectification", &StereoDepthProperties::useHomographyRectification, DOC(dai, StereoDepthProperties, useHomographyRectification))
        .def_readwrite("baseline", &StereoDepthProperties::baseline, DOC(dai, StereoDepthProperties, baseline))
        .def_readwrite("focalLength", &StereoDepthProperties::focalLength, DOC(dai, StereoDepthProperties, focalLength))
        .def_readwrite("disparityToDepthUseSpecTranslation",
                       &StereoDepthProperties::disparityToDepthUseSpecTranslation,
                       DOC(dai, StereoDepthProperties, disparityToDepthUseSpecTranslation))
        .def_readwrite("rectificationUseSpecTranslation",
                       &StereoDepthProperties::rectificationUseSpecTranslation,
                       DOC(dai, StereoDepthProperties, rectificationUseSpecTranslation))
        .def_readwrite("depthAlignmentUseSpecTranslation",
                       &StereoDepthProperties::depthAlignmentUseSpecTranslation,
                       DOC(dai, StereoDepthProperties, depthAlignmentUseSpecTranslation))
        .def_readwrite("alphaScaling", &StereoDepthProperties::alphaScaling, DOC(dai, StereoDepthProperties, alphaScaling));

    stereoDepthPresetMode.value("FAST_ACCURACY", StereoDepth::PresetMode::FAST_ACCURACY)
        .value("FAST_DENSITY", StereoDepth::PresetMode::FAST_DENSITY)
        .value("DEFAULT", StereoDepth::PresetMode::DEFAULT)
        .value("FACE", StereoDepth::PresetMode::FACE)
        .value("HIGH_DETAIL", StereoDepth::PresetMode::HIGH_DETAIL)
        .value("ROBOTICS", StereoDepth::PresetMode::ROBOTICS)
        .value("DENSITY", StereoDepth::PresetMode::DENSITY)
        .value("ACCURACY", StereoDepth::PresetMode::ACCURACY);

    stereoDepth
        .def("setFrameSync",
             deprecatedMethod(&dai::node::StereoDepth::setFrameSync, "StereoDepth.setFrameSync is deprecated and will be removed in a future release."),
             py::arg("enableFrameSync"),
             DOC(dai, node, StereoDepth, setFrameSync))
        .def("build",
             static_cast<std::shared_ptr<StereoDepth> (StereoDepth::*)(Node::Output&, Node::Output&, StereoDepth::PresetMode)>(&StereoDepth::build),
             py::arg("left"),
             py::arg("right"),
             py::arg("presetMode") = StereoDepth::PresetMode::DEFAULT,
             DOC(dai, node, StereoDepth, build))
        .def("build",
             static_cast<std::shared_ptr<StereoDepth> (StereoDepth::*)(
                 bool autoCreate, StereoDepth::PresetMode, const std::pair<int, int>& size, std::optional<float> fps)>(&StereoDepth::build),
             py::arg("autoCreateCameras"),
             py::arg("presetMode") = StereoDepth::PresetMode::DEFAULT,
             py::arg("size") = std::pair<int, int>{640, 400},
             py::arg("fps") = std::nullopt)
        .def_readonly("initialConfig", &StereoDepth::initialConfig, DOC(dai, node, StereoDepth, initialConfig))
        .def_readonly("inputConfig", &StereoDepth::inputConfig, DOC(dai, node, StereoDepth, inputConfig))
        .def_property_readonly(
            "inputAlignTo",
            deprecatedMember(&StereoDepth::inputAlignTo,
                             "StereoDepth.inputAlignTo is deprecated and will be removed in a future release. Use the ImageAlign node instead."),
            DOC(dai, node, StereoDepth, inputAlignTo))
        .def_property_readonly(
            "left",
            [](const StereoDepth& n) { return &n.manipLeft->inputImage; },
            py::return_value_policy::reference_internal,
            DOC(dai, node, StereoDepth, left))
        .def_property_readonly(
            "right",
            [](const StereoDepth& n) { return &n.manipRight->inputImage; },
            py::return_value_policy::reference_internal,
            DOC(dai, node, StereoDepth, right))
        .def_property_readonly(
            "manipLeft", [](StereoDepth& n) { return &(*n.manipLeft); }, py::return_value_policy::reference_internal, DOC(dai, node, StereoDepth, manipLeft))
        .def_property_readonly(
            "manipRight", [](StereoDepth& n) { return &(*n.manipRight); }, py::return_value_policy::reference_internal, DOC(dai, node, StereoDepth, manipRight))
        .def_property_readonly(
            "rectification",
            [](StereoDepth& n) { return &(*n.rectification); },
            py::return_value_policy::reference_internal,
            DOC(dai, node, StereoDepth, rectification))
        .def_readonly("depth", &StereoDepth::depth, DOC(dai, node, StereoDepth, depth))
        .def_readonly("disparity", &StereoDepth::disparity, DOC(dai, node, StereoDepth, disparity))
        .def_property_readonly("syncedLeft",
                               deprecatedMember(&StereoDepth::syncedLeft, "StereoDepth.syncedLeft is deprecated and will be removed in a future release."),
                               DOC(dai, node, StereoDepth, syncedLeft))
        .def_property_readonly("syncedRight",
                               deprecatedMember(&StereoDepth::syncedRight, "StereoDepth.syncedRight is deprecated and will be removed in a future release."),
                               DOC(dai, node, StereoDepth, syncedRight))
        .def_readonly("rectifiedLeft", &StereoDepth::rectifiedLeft, DOC(dai, node, StereoDepth, rectifiedLeft))
        .def_readonly("rectifiedRight", &StereoDepth::rectifiedRight, DOC(dai, node, StereoDepth, rectifiedRight))
        .def_property_readonly("outConfig",
                               deprecatedMember(&StereoDepth::outConfig, "StereoDepth.outConfig is deprecated and will be removed in a future release."),
                               DOC(dai, node, StereoDepth, outConfig))
        .def_property_readonly(
            "debugDispLrCheckIt1",
            deprecatedMember(&StereoDepth::debugDispLrCheckIt1, "StereoDepth.debugDispLrCheckIt1 is deprecated and will be removed in a future release."),
            DOC(dai, node, StereoDepth, debugDispLrCheckIt1))
        .def_property_readonly(
            "debugDispLrCheckIt2",
            deprecatedMember(&StereoDepth::debugDispLrCheckIt2, "StereoDepth.debugDispLrCheckIt2 is deprecated and will be removed in a future release."),
            DOC(dai, node, StereoDepth, debugDispLrCheckIt2))
        .def_property_readonly(
            "debugExtDispLrCheckIt1",
            deprecatedMember(&StereoDepth::debugExtDispLrCheckIt1, "StereoDepth.debugExtDispLrCheckIt1 is deprecated and will be removed in a future release."),
            DOC(dai, node, StereoDepth, debugExtDispLrCheckIt1))
        .def_property_readonly(
            "debugExtDispLrCheckIt2",
            deprecatedMember(&StereoDepth::debugExtDispLrCheckIt2, "StereoDepth.debugExtDispLrCheckIt2 is deprecated and will be removed in a future release."),
            DOC(dai, node, StereoDepth, debugExtDispLrCheckIt2))
        .def_property_readonly(
            "debugDispCostDump",
            deprecatedMember(&StereoDepth::debugDispCostDump, "StereoDepth.debugDispCostDump is deprecated and will be removed in a future release."),
            DOC(dai, node, StereoDepth, debugDispCostDump))
        .def_readonly("confidenceMap", &StereoDepth::confidenceMap, DOC(dai, node, StereoDepth, confidenceMap))
#if 0  // will be enabled when confidence map RGB alignment/LR-check support will be added
        .def_readonly("debugConfMapLrCheckIt1", &StereoDepth::debugConfMapLrCheckIt1, DOC(dai, node, StereoDepth, debugConfMapLrCheckIt1))
        .def_readonly("debugConfMapLrCheckIt2", &StereoDepth::debugConfMapLrCheckIt2, DOC(dai, node, StereoDepth, debugConfMapLrCheckIt2))
#endif
        .def("loadMeshFiles",
             deprecatedMethod(&StereoDepth::loadMeshFiles, "StereoDepth.loadMeshFiles is deprecated and will be removed in a future release."),
             py::arg("pathLeft"),
             py::arg("pathRight"),
             DOC(dai, node, StereoDepth, loadMeshFiles))
        .def("loadMeshData",
             deprecatedMethod(&StereoDepth::loadMeshData, "StereoDepth.loadMeshData is deprecated and will be removed in a future release."),
             py::arg("dataLeft"),
             py::arg("dataRight"),
             DOC(dai, node, StereoDepth, loadMeshData))
        .def("setMeshStep",
             deprecatedMethod(&StereoDepth::setMeshStep, "StereoDepth.setMeshStep is deprecated and will be removed in a future release."),
             py::arg("width"),
             py::arg("height"),
             DOC(dai, node, StereoDepth, setMeshStep))
        .def("setInputResolution",
             deprecatedMethod(static_cast<void (StereoDepth::*)(int, int)>(&StereoDepth::setInputResolution),
                              "StereoDepth.setInputResolution is deprecated and will be removed in a future release."),
             py::arg("width"),
             py::arg("height"),
             DOC(dai, node, StereoDepth, setInputResolution))
        .def("setInputResolution",
             deprecatedMethod(static_cast<void (StereoDepth::*)(const std::tuple<int, int>&)>(&StereoDepth::setInputResolution),
                              "StereoDepth.setInputResolution is deprecated and will be removed in a future release."),
             py::arg("resolution"),
             DOC(dai, node, StereoDepth, setInputResolution, 2))
        .def("setOutputSize",
             deprecatedMethod(&StereoDepth::setOutputSize, "StereoDepth.setOutputSize is deprecated and will be removed in a future release."),
             py::arg("width"),
             py::arg("height"),
             DOC(dai, node, StereoDepth, setOutputSize))
        .def("setOutputKeepAspectRatio",
             deprecatedMethod(&StereoDepth::setOutputKeepAspectRatio,
                              "StereoDepth.setOutputKeepAspectRatio is deprecated and will be removed in a future release."),
             py::arg("keep"),
             DOC(dai, node, StereoDepth, setOutputKeepAspectRatio))
        .def("setDepthAlign",
             deprecatedMethod(static_cast<void (StereoDepth::*)(StereoDepthProperties::DepthAlign)>(&StereoDepth::setDepthAlign),
                              "StereoDepth.setDepthAlign is deprecated and will be removed in a future release. Use the ImageAlign node instead."),
             py::arg("align"),
             DOC(dai, node, StereoDepth, setDepthAlign))
        .def("setDepthAlign",
             deprecatedMethod(static_cast<void (StereoDepth::*)(CameraBoardSocket)>(&StereoDepth::setDepthAlign),
                              "StereoDepth.setDepthAlign is deprecated and will be removed in a future release. Use the ImageAlign node instead."),
             py::arg("camera"),
             DOC(dai, node, StereoDepth, setDepthAlign, 2))
        .def("setRectification",
             deprecatedMethod(&StereoDepth::setRectification,
                              "StereoDepth.setRectification is deprecated and will be removed in a future release. The rectification state is now "
                              "automatically detected from the image transformations of the input frames."),
             py::arg("enable"),
             DOC(dai, node, StereoDepth, setRectification))
        .def("setLeftRightCheck",
             deprecatedMethod(
                 &StereoDepth::setLeftRightCheck,
                 "StereoDepth.setLeftRightCheck is deprecated and will be removed in a future release. Use initialConfig.setLeftRightCheck() instead."),
             py::arg("enable"),
             DOC(dai, node, StereoDepth, setLeftRightCheck))
        .def("setSubpixel",
             deprecatedMethod(&StereoDepth::setSubpixel,
                              "StereoDepth.setSubpixel is deprecated and will be removed in a future release. Use initialConfig.setSubpixel() instead."),
             py::arg("enable"),
             DOC(dai, node, StereoDepth, setSubpixel))
        .def("setSubpixelFractionalBits",
             deprecatedMethod(&StereoDepth::setSubpixelFractionalBits,
                              "StereoDepth.setSubpixelFractionalBits is deprecated and will be removed in a future release. Use "
                              "initialConfig.setSubpixelFractionalBits() instead."),
             py::arg("subpixelFractionalBits"),
             DOC(dai, node, StereoDepth, setSubpixelFractionalBits))
        .def("setExtendedDisparity", &StereoDepth::setExtendedDisparity, py::arg("enable"), DOC(dai, node, StereoDepth, setExtendedDisparity))
        .def("setRectifyEdgeFillColor",
             deprecatedMethod(&StereoDepth::setRectifyEdgeFillColor,
                              "StereoDepth.setRectifyEdgeFillColor is deprecated and will be removed in a future release."),
             py::arg("color"),
             DOC(dai, node, StereoDepth, setRectifyEdgeFillColor))
        .def("setRuntimeModeSwitch",
             deprecatedMethod(&StereoDepth::setRuntimeModeSwitch, "StereoDepth.setRuntimeModeSwitch is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, setRuntimeModeSwitch))
        .def("setNumFramesPool", &StereoDepth::setNumFramesPool, DOC(dai, node, StereoDepth, setNumFramesPool))
        .def("setPostProcessingHardwareResources",
             deprecatedMethod(&StereoDepth::setPostProcessingHardwareResources,
                              "StereoDepth.setPostProcessingHardwareResources is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, setPostProcessingHardwareResources))
        .def("setDefaultProfilePreset", &StereoDepth::setDefaultProfilePreset, DOC(dai, node, StereoDepth, setDefaultProfilePreset))
        .def("useHomographyRectification",
             deprecatedMethod(&StereoDepth::useHomographyRectification,
                              "StereoDepth.useHomographyRectification is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, useHomographyRectification))
        .def("enableDistortionCorrection",
             deprecatedMethod(&StereoDepth::enableDistortionCorrection,
                              "StereoDepth.enableDistortionCorrection is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, enableDistortionCorrection))
        .def("setBaseline",
             deprecatedMethod(&StereoDepth::setBaseline, "StereoDepth.setBaseline is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, setBaseline))
        .def("setFocalLength",
             deprecatedMethod(&StereoDepth::setFocalLength, "StereoDepth.setFocalLength is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, setFocalLength))
        .def("setDisparityToDepthUseSpecTranslation",
             deprecatedMethod(&StereoDepth::setDisparityToDepthUseSpecTranslation,
                              "StereoDepth.setDisparityToDepthUseSpecTranslation is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, setDisparityToDepthUseSpecTranslation))
        .def("setRectificationUseSpecTranslation",
             deprecatedMethod(&StereoDepth::setRectificationUseSpecTranslation,
                              "StereoDepth.setRectificationUseSpecTranslation is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, setRectificationUseSpecTranslation))
        .def("setDepthAlignmentUseSpecTranslation",
             deprecatedMethod(&StereoDepth::setDepthAlignmentUseSpecTranslation,
                              "StereoDepth.setDepthAlignmentUseSpecTranslation is deprecated and will be removed in a future release."),
             DOC(dai, node, StereoDepth, setDepthAlignmentUseSpecTranslation))
        .def("setAlphaScaling", &StereoDepth::setAlphaScaling, DOC(dai, node, StereoDepth, setAlphaScaling));
    daiNodeModule.attr("StereoDepth").attr("Properties") = stereoDepthProperties;
}

DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
