#include <pybind11/stl/filesystem.h>

#include "Common.hpp"
#include "NodeBindings.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/AutoCalibration.hpp"

void bind_auto_calibration(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace dai::node;
    namespace py = pybind11;

    py::class_<AutoCalibrationProperties> AutoCalibrationProperties(m, "AutoCalibrationProperties", DOC(dai, AutoCalibrationProperties));

    auto dynamicCalibrationWorker = ADD_NODE(AutoCalibration);

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);
    AutoCalibrationProperties.def(py::init<>());

    AutoCalibrationProperties.def_readwrite(
        "initialConfig", &dai::AutoCalibrationProperties::initialConfig, DOC(dai, AutoCalibrationProperties, initialConfig));
    AutoCalibrationProperties.def_readwrite(
        "hasWorldConstraints", &dai::AutoCalibrationProperties::hasWorldConstraints, DOC(dai, AutoCalibrationProperties, hasWorldConstraints));

    dynamicCalibrationWorker.def("build", &AutoCalibration::build, py::arg("cameraLeft"), py::arg("cameraRight"), DOC(dai, node, AutoCalibration, build))
        .def("setRunOnHost", &AutoCalibration::setRunOnHost, py::arg("runOnHost"), DOC(dai, node, AutoCalibration, setRunOnHost))
        .def_readonly("output", &AutoCalibration::output, DOC(dai, node, AutoCalibration, output))
        .def("setThreadPolicy", &AutoCalibration::setThreadPolicy, py::arg("policy"), DOC(dai, node, AutoCalibration, setThreadPolicy))
        .def("getThreadPolicy", &AutoCalibration::getThreadPolicy, DOC(dai, node, AutoCalibration, getThreadPolicy))
        .def_property(
            "initialConfig",
            [](AutoCalibration& self) -> std::shared_ptr<AutoCalibrationConfig> { return self.initialConfig; },
            [](AutoCalibration& self, std::shared_ptr<AutoCalibrationConfig> cfg) { self.initialConfig = cfg; },
            DOC(dai, node, AutoCalibration, initialConfig))
        .def("runOnHost", &AutoCalibration::runOnHost, DOC(dai, node, AutoCalibration, runOnHost))
        .def("setWorldConstraints", &AutoCalibration::setWorldConstraints, py::arg("constraints"), DOC(dai, node, AutoCalibration, setWorldConstraints))
        .def("setWorldConstraintsFromJson",
             &AutoCalibration::setWorldConstraintsFromJson,
             py::arg("json"),
             DOC(dai, node, AutoCalibration, setWorldConstraintsFromJson))
        .def("setWorldConstraintsFromFile",
             &AutoCalibration::setWorldConstraintsFromFile,
             py::arg("path"),
             DOC(dai, node, AutoCalibration, setWorldConstraintsFromFile))
        .def("clearWorldConstraints", &AutoCalibration::clearWorldConstraints, DOC(dai, node, AutoCalibration, clearWorldConstraints))
        .def("getWorldConstraints", &AutoCalibration::getWorldConstraints, DOC(dai, node, AutoCalibration, getWorldConstraints));
}
