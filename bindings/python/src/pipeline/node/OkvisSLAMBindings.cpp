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
        .def("setVocabularyDir", &OkvisSLAM::setVocabularyDir, py::arg("dir"))
        .def("setLoopClosure", &OkvisSLAM::setLoopClosure, py::arg("enable"))
        .def("setDoFinalBa", &OkvisSLAM::setDoFinalBa, py::arg("enable"))
        .def("setEnforceRealtime", &OkvisSLAM::setEnforceRealtime, py::arg("enforce"))
        .def("setBlocking", &OkvisSLAM::setBlocking, py::arg("blocking"))
        .def("setNumThreads", &OkvisSLAM::setNumThreads, py::arg("threads"))
        .def("setMaxKeypoints", &OkvisSLAM::setMaxKeypoints, py::arg("maxKeypoints"))
        .def("setDetectionThreshold", &OkvisSLAM::setDetectionThreshold, py::arg("threshold"))
        .def("setAbsoluteThreshold", &OkvisSLAM::setAbsoluteThreshold, py::arg("threshold"))
        .def("setNumKeyframes", &OkvisSLAM::setNumKeyframes, py::arg("numKeyframes"))
        .def("setOnlineExtrinsics", &OkvisSLAM::setOnlineExtrinsics, py::arg("enable"))
        .def("setPublishMapPoints", &OkvisSLAM::setPublishMapPoints, py::arg("publish"))
        .def("setUseImuCalibration", &OkvisSLAM::setUseImuCalibration, py::arg("use"))
        .def("setUseSpecTranslation", &OkvisSLAM::setUseSpecTranslation, py::arg("use"))
        .def("setImuTimeOffset", &OkvisSLAM::setImuTimeOffset, py::arg("offset"))
        .def("setImuUpdateRate", &OkvisSLAM::setImuUpdateRate, py::arg("rate"))
        .def("setLocalTransform", &OkvisSLAM::setLocalTransform, py::arg("transform"))
        .def("setImuExtrinsics", &OkvisSLAM::setImuExtrinsics, py::arg("imuExtr"))
        .def("setFinalTrajectoryPath", &OkvisSLAM::setFinalTrajectoryPath, py::arg("path"))
        .def("setPoseSmoothing", &OkvisSLAM::setPoseSmoothing, py::arg("enable"))
        .def("runSyncOnHost", &OkvisSLAM::runSyncOnHost, py::arg("runOnHost"));
}
