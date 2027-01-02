#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/SCRFDParserConfig.hpp"

void bind_scrfdparserconfig(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    py::class_<SCRFDParserConfig, Py<SCRFDParserConfig>, Buffer, py::smart_holder> config(m, "SCRFDParserConfig", DOC(dai, SCRFDParserConfig));

    bindNext(m, pCallstack);

    config.def(py::init<>())
        .def("__repr__", &SCRFDParserConfig::str)
        .def_readwrite("confidenceThreshold", &SCRFDParserConfig::confidenceThreshold)
        .def_readwrite("iouThreshold", &SCRFDParserConfig::iouThreshold)
        .def_readwrite("maxDetections", &SCRFDParserConfig::maxDetections)
        .def("setConfidenceThreshold", &SCRFDParserConfig::setConfidenceThreshold, py::arg("threshold"), DOC(dai, SCRFDParserConfig, setConfidenceThreshold))
        .def("getConfidenceThreshold", &SCRFDParserConfig::getConfidenceThreshold, DOC(dai, SCRFDParserConfig, getConfidenceThreshold))
        .def("setIouThreshold", &SCRFDParserConfig::setIouThreshold, py::arg("threshold"), DOC(dai, SCRFDParserConfig, setIouThreshold))
        .def("getIouThreshold", &SCRFDParserConfig::getIouThreshold, DOC(dai, SCRFDParserConfig, getIouThreshold))
        .def("setMaxDetections", &SCRFDParserConfig::setMaxDetections, py::arg("maxDetections"), DOC(dai, SCRFDParserConfig, setMaxDetections))
        .def("getMaxDetections", &SCRFDParserConfig::getMaxDetections, DOC(dai, SCRFDParserConfig, getMaxDetections))
        .def("validate", &SCRFDParserConfig::validate, DOC(dai, SCRFDParserConfig, validate));
}
