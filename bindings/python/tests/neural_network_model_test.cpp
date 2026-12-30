#include "depthai/pipeline/node/NeuralNetwork.hpp"
#include "depthai_pybind11_tests.hpp"

TEST_SUBMODULE(neural_network_model, m) {
    py::module_::import("depthai");
    m.def("create_neural_network", []() { return dai::node::NeuralNetwork::create(); });
}
