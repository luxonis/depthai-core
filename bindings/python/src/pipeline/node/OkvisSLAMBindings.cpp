#include <pybind11/chrono.h>

#include "Common.hpp"
#include "NodeBindings.hpp"
#include "depthai/okvis/OkvisSLAM.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"

extern py::handle daiNodeModule;

void bind_okvisslamnode(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace dai::node;

    auto okvisNode = ADD_NODE_DERIVED(OkvisSLAM, ThreadedHostNode);
    py::class_<OkvisSLAM::OkvisConfig> okvisConfig(m, "OkvisConfig");
    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    okvisNode.def_property_readonly(
                 "left", [](OkvisSLAM& node) { return &node.left; }, py::return_value_policy::reference_internal)
        .def_property_readonly(
            "right", [](OkvisSLAM& node) { return &node.right; }, py::return_value_policy::reference_internal)
        .def_readonly("imu", &OkvisSLAM::imu)
        .def_readonly("transform", &OkvisSLAM::transform)
        .def_readonly("passthrough", &OkvisSLAM::passthrough)
        .def_readonly("imuOdom", &OkvisSLAM::imuOdom)
        .def_readonly("mapPoints", &OkvisSLAM::mapPoints)
        .def("setConfigPath", &OkvisSLAM::setConfigPath, py::arg("path"))
        .def("setConfig", &OkvisSLAM::setConfig, py::arg("config"))
        .def("setDefaultConfig", &OkvisSLAM::setDefaultConfig)
        .def("setVocabularyDir", &OkvisSLAM::setVocabularyDir, py::arg("dir"))
        .def("setLoopClosure", &OkvisSLAM::setLoopClosure, py::arg("enable"))
        .def("setBlocking", &OkvisSLAM::setBlocking, py::arg("blocking"))
        .def("setNumThreads", &OkvisSLAM::setNumThreads, py::arg("threads"))
        .def("setPublishMapPoints", &OkvisSLAM::setPublishMapPoints, py::arg("publish"))
        .def("setUseImuCalibration", &OkvisSLAM::setUseImuCalibration, py::arg("use"))
        .def("setUseSpecTranslation", &OkvisSLAM::setUseSpecTranslation, py::arg("use"))
        .def("setImuTimeOffset", &OkvisSLAM::setImuTimeOffset, py::arg("offset"))
        .def("setLocalTransform", &OkvisSLAM::setLocalTransform, py::arg("transform"))
        .def("setImuExtrinsics", &OkvisSLAM::setImuExtrinsics, py::arg("imuExtr"))
        .def("runSyncOnHost", &OkvisSLAM::runSyncOnHost, py::arg("runOnHost"));

    okvisConfig.def(py::init<>())
        .def_readwrite("doLoopClosures", &OkvisSLAM::OkvisConfig::doLoopClosures)
        .def_readwrite("doFinalBa", &OkvisSLAM::OkvisConfig::doFinalBa)
        .def_readwrite("enforceRealtime", &OkvisSLAM::OkvisConfig::enforceRealtime)
        .def_readwrite("onlineExtrinsics", &OkvisSLAM::OkvisConfig::onlineExtrinsics)
        .def_readwrite("maxKeypoints", &OkvisSLAM::OkvisConfig::maxKeypoints)
        .def_readwrite("detectionThreshold", &OkvisSLAM::OkvisConfig::detectionThreshold)
        .def_readwrite("absoluteThreshold", &OkvisSLAM::OkvisConfig::absoluteThreshold)
        .def_readwrite("numKeyframes", &OkvisSLAM::OkvisConfig::numKeyframes);
}
