#include "depthai/pipeline/node/SCRFDParser.hpp"
#include "pipeline/node/Common.hpp"

void bind_scrfdparser(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace dai::node;

    py::class_<SCRFDParserProperties> scrfdParserProperties(m, "SCRFDParserProperties", DOC(dai, SCRFDParserProperties));
    auto scrfdParser = ADD_NODE(SCRFDParser);

    bindNext(m, pCallstack);

    scrfdParserProperties.def_readwrite("initialConfig", &SCRFDParserProperties::initialConfig)
        .def_readwrite("outputLayerNames", &SCRFDParserProperties::outputLayerNames)
        .def_readwrite("inputSize", &SCRFDParserProperties::inputSize)
        .def_readwrite("featStrideFpn", &SCRFDParserProperties::featStrideFpn)
        .def_readwrite("numAnchors", &SCRFDParserProperties::numAnchors)
        .def_readwrite("labelNames", &SCRFDParserProperties::labelNames);

    scrfdParser.def_readonly("input", &SCRFDParser::input, DOC(dai, node, SCRFDParser, input))
        .def_readonly("inputConfig", &SCRFDParser::inputConfig, DOC(dai, node, SCRFDParser, inputConfig))
        .def_readonly("out", &SCRFDParser::out, DOC(dai, node, SCRFDParser, out))
        .def_readonly("initialConfig", &SCRFDParser::initialConfig, DOC(dai, node, SCRFDParser, initialConfig))
        .def(
            "build",
            [](SCRFDParser& self, Node::Output& nnInput, const SCRFDParser::Model& model) { return self.build(nnInput, model); },
            py::arg("input"),
            py::arg("model"),
            DOC(dai, node, SCRFDParser, build))
        .def("build",
             py::overload_cast<Node::Output&, const dai::nn_archive::v1::Head&>(&SCRFDParser::build),
             py::arg("input"),
             py::arg("head"),
             DOC(dai, node, SCRFDParser, build, 2))
        .def("setNNArchive", &SCRFDParser::setNNArchive, py::arg("nnArchive"), DOC(dai, node, SCRFDParser, setNNArchive))
        .def("setNNArchiveHead", &SCRFDParser::setNNArchiveHead, py::arg("head"), DOC(dai, node, SCRFDParser, setNNArchiveHead))
        .def("setOutputLayerNames", &SCRFDParser::setOutputLayerNames, py::arg("outputLayerNames"), DOC(dai, node, SCRFDParser, setOutputLayerNames))
        .def("getOutputLayerNames", &SCRFDParser::getOutputLayerNames, DOC(dai, node, SCRFDParser, getOutputLayerNames))
        .def("setConfidenceThreshold", &SCRFDParser::setConfidenceThreshold, py::arg("threshold"), DOC(dai, node, SCRFDParser, setConfidenceThreshold))
        .def("getConfidenceThreshold", &SCRFDParser::getConfidenceThreshold, DOC(dai, node, SCRFDParser, getConfidenceThreshold))
        .def("setIouThreshold", &SCRFDParser::setIouThreshold, py::arg("threshold"), DOC(dai, node, SCRFDParser, setIouThreshold))
        .def("getIouThreshold", &SCRFDParser::getIouThreshold, DOC(dai, node, SCRFDParser, getIouThreshold))
        .def("setMaxDetections", &SCRFDParser::setMaxDetections, py::arg("maxDetections"), DOC(dai, node, SCRFDParser, setMaxDetections))
        .def("getMaxDetections", &SCRFDParser::getMaxDetections, DOC(dai, node, SCRFDParser, getMaxDetections))
        .def("setInputSize", &SCRFDParser::setInputSize, py::arg("width"), py::arg("height"), DOC(dai, node, SCRFDParser, setInputSize))
        .def("getInputSize", &SCRFDParser::getInputSize, DOC(dai, node, SCRFDParser, getInputSize))
        .def("setFeatStrideFPN", &SCRFDParser::setFeatStrideFPN, py::arg("featStrideFpn"), DOC(dai, node, SCRFDParser, setFeatStrideFPN))
        .def("getFeatStrideFPN", &SCRFDParser::getFeatStrideFPN, DOC(dai, node, SCRFDParser, getFeatStrideFPN))
        .def("setNumAnchors", &SCRFDParser::setNumAnchors, py::arg("numAnchors"), DOC(dai, node, SCRFDParser, setNumAnchors))
        .def("getNumAnchors", &SCRFDParser::getNumAnchors, DOC(dai, node, SCRFDParser, getNumAnchors))
        .def("setLabelNames", &SCRFDParser::setLabelNames, py::arg("labelNames"), DOC(dai, node, SCRFDParser, setLabelNames))
        .def("getLabelNames", &SCRFDParser::getLabelNames, DOC(dai, node, SCRFDParser, getLabelNames))
        .def("setRunOnHost", &SCRFDParser::setRunOnHost, py::arg("runOnHost"), DOC(dai, node, SCRFDParser, setRunOnHost))
        .def("runOnHost", &SCRFDParser::runOnHost, DOC(dai, node, SCRFDParser, runOnHost));

    scrfdParser.attr("Properties") = scrfdParserProperties;
}
