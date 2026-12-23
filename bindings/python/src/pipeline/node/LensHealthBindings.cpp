#include "DatatypeBindings.hpp"
#include "depthai/pipeline/node/LensHealth.hpp"
#include "pipeline/node/Common.hpp"

void bind_lenshealth(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace dai::node;

    py::class_<LensHealthProperties> properties(m, "LensHealthProperties", DOC(dai, LensHealthProperties));
    auto node = ADD_NODE(LensHealth);

    Callstack* callstack = static_cast<Callstack*>(pCallstack);
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    properties.def_readwrite("initialConfig", &LensHealthProperties::initialConfig, DOC(dai, LensHealthProperties, initialConfig))
        .def_readwrite("inputConfigSync", &LensHealthProperties::inputConfigSync, DOC(dai, LensHealthProperties, inputConfigSync));

    node.def_readonly("inputImage", &LensHealth::inputImage, DOC(dai, node, LensHealth, inputImage))
        .def_readonly("inputDepth", &LensHealth::inputDepth, DOC(dai, node, LensHealth, inputDepth))
        .def_readonly("inputConfidence", &LensHealth::inputConfidence, DOC(dai, node, LensHealth, inputConfidence))
        .def_readonly("inputFeatures", &LensHealth::inputFeatures, DOC(dai, node, LensHealth, inputFeatures))
        .def_readonly("inputConfig", &LensHealth::inputConfig, DOC(dai, node, LensHealth, inputConfig))
        .def_readonly("out", &LensHealth::out, DOC(dai, node, LensHealth, out))
        .def_readonly("passthrough", &LensHealth::passthrough, DOC(dai, node, LensHealth, passthrough))
        .def_readonly("initialConfig", &LensHealth::initialConfig, DOC(dai, node, LensHealth, initialConfig))
        .def("setWaitForConfigInput",
             &LensHealth::setWaitForConfigInput,
             py::arg("wait"),
             py::return_value_policy::reference_internal,
             DOC(dai, node, LensHealth, setWaitForConfigInput))
        .def("getWaitForConfigInput", &LensHealth::getWaitForConfigInput, DOC(dai, node, LensHealth, getWaitForConfigInput))
        .def("setRunOnHost",
             &LensHealth::setRunOnHost,
             py::arg("runOnHost"),
             py::return_value_policy::reference_internal,
             DOC(dai, node, LensHealth, setRunOnHost))
        .def("runOnHost", &LensHealth::runOnHost, DOC(dai, node, LensHealth, runOnHost));

    node.attr("Properties") = properties;
    node.attr("Config") = m.attr("LensHealthConfig");
}
