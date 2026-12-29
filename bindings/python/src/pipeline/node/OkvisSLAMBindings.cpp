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
    py::class_<OkvisSLAM::OkvisConfig> okvisConfig(m, "OkvisConfig", DOC(dai, node, OkvisSLAM, OkvisConfig));
    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    okvisNode.def_property_readonly(
                 "left", [](OkvisSLAM& node) { return &node.left; }, py::return_value_policy::reference_internal)
        .def_property_readonly(
            "right", [](OkvisSLAM& node) { return &node.right; }, py::return_value_policy::reference_internal)
        .def_readonly("imu", &OkvisSLAM::imu, DOC(dai, node, OkvisSLAM, imu))
        .def_readonly("transform", &OkvisSLAM::transform, DOC(dai, node, OkvisSLAM, transform))
        .def_readonly("passthrough", &OkvisSLAM::passthrough, DOC(dai, node, OkvisSLAM, passthrough))
        .def_readonly("imuOdom", &OkvisSLAM::imuOdom, DOC(dai, node, OkvisSLAM, imuOdom))
        .def_readonly("mapPoints", &OkvisSLAM::mapPoints, DOC(dai, node, OkvisSLAM, mapPoints))
        .def("setConfigPath", &OkvisSLAM::setConfigPath, py::arg("path"), DOC(dai, node, OkvisSLAM, setConfigPath))
        .def("setConfig", &OkvisSLAM::setConfig, py::arg("config"), DOC(dai, node, OkvisSLAM, setConfig))
        .def("setDefaultConfig", &OkvisSLAM::setDefaultConfig, DOC(dai, node, OkvisSLAM, setDefaultConfig))
        .def("setVocabularyDir", &OkvisSLAM::setVocabularyDir, py::arg("dir"), DOC(dai, node, OkvisSLAM, setVocabularyDir))
        .def("setLoopClosure", &OkvisSLAM::setLoopClosure, py::arg("enable"), DOC(dai, node, OkvisSLAM, setLoopClosure))
        .def("setBlocking", &OkvisSLAM::setBlocking, py::arg("blocking"), DOC(dai, node, OkvisSLAM, setBlocking))
        .def("setNumThreads", &OkvisSLAM::setNumThreads, py::arg("threads"), DOC(dai, node, OkvisSLAM, setNumThreads))
        .def("setPublishMapPoints", &OkvisSLAM::setPublishMapPoints, py::arg("publish"), DOC(dai, node, OkvisSLAM, setPublishMapPoints))
        .def("setUseImuCalibration", &OkvisSLAM::setUseImuCalibration, py::arg("use"), DOC(dai, node, OkvisSLAM, setUseImuCalibration))
        .def("setUseSpecTranslation", &OkvisSLAM::setUseSpecTranslation, py::arg("use"), DOC(dai, node, OkvisSLAM, setUseSpecTranslation))
        .def("setImuTimeOffset", &OkvisSLAM::setImuTimeOffset, py::arg("offset"), DOC(dai, node, OkvisSLAM, setImuTimeOffset))
        .def("setLocalTransform", &OkvisSLAM::setLocalTransform, py::arg("transform"), DOC(dai, node, OkvisSLAM, setLocalTransform))
        .def("setImuExtrinsics", &OkvisSLAM::setImuExtrinsics, py::arg("imuExtr"), DOC(dai, node, OkvisSLAM, setImuExtrinsics))
        .def("runSyncOnHost", &OkvisSLAM::runSyncOnHost, py::arg("runOnHost"), DOC(dai, node, OkvisSLAM, runSyncOnHost));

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
