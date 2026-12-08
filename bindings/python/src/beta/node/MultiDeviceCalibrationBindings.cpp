#include <pybind11/stl.h>

#include "../../pipeline/node/Common.hpp"
#include "../../pipeline/node/NodeBindings.hpp"
#include "depthai/beta/node/MultiDeviceCalibration.hpp"

void bind_beta_multi_device_calibration(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    using namespace dai::beta::node;
    namespace py = pybind11;
    using namespace pybind11::literals;

    auto node = ADD_BETA_NODE_DERIVED(MultiDeviceCalibration, dai::node::ThreadedHostNode);
    py::enum_<MultiDeviceCalibration::Method>(node, "Method", DOC(dai, beta, node, MultiDeviceCalibration, Method))
        .value("FEATURE_GRAPH", MultiDeviceCalibration::Method::FEATURE_GRAPH, DOC(dai, beta, node, MultiDeviceCalibration, Method, FEATURE_GRAPH))
        .value("STEREO_REGISTRATION",
               MultiDeviceCalibration::Method::STEREO_REGISTRATION,
               DOC(dai, beta, node, MultiDeviceCalibration, Method, STEREO_REGISTRATION));

    auto* callstack = static_cast<Callstack*>(pCallstack);
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    node.def_property_readonly(
            "sync", [](MultiDeviceCalibration& self) -> dai::node::Sync& { return *self.sync; }, py::return_value_policy::reference_internal)
        .def_property_readonly(
            "inputs", [](MultiDeviceCalibration& self) -> Node::InputMap& { return self.inputs; }, py::return_value_policy::reference_internal)
        .def_readonly("inputControl", &MultiDeviceCalibration::inputControl)
        .def_readonly("syncInput", &MultiDeviceCalibration::syncInput)
        .def_readonly("calibrationOutput", &MultiDeviceCalibration::calibrationOutput)
        .def("addCamera", py::overload_cast<Node::Output&>(&MultiDeviceCalibration::addCamera), "cameraOutput"_a)
        .def("addCamera",
             py::overload_cast<std::string, CameraBoardSocket, Node::Output&>(&MultiDeviceCalibration::addCamera),
             "deviceId"_a,
             "socket"_a,
             "cameraOutput"_a)
        .def("setSampleCount", &MultiDeviceCalibration::setSampleCount, "sampleCount"_a)
        .def("getSampleCount", &MultiDeviceCalibration::getSampleCount)
        .def("setKnownDistance",
             &MultiDeviceCalibration::setKnownDistance,
             "fromDeviceId"_a,
             "fromSocket"_a,
             "toDeviceId"_a,
             "toSocket"_a,
             "distance"_a,
             "unit"_a = LengthUnit::CENTIMETER)
        .def("setInitialGuess", &MultiDeviceCalibration::setInitialGuess, "guess"_a)
        .def("setInitialGuesses", py::overload_cast<const std::vector<MultiDeviceExtrinsics>&>(&MultiDeviceCalibration::setInitialGuesses), "guesses"_a)
        .def("setInitialGuesses", py::overload_cast<const beta::MultiDeviceCalibrationHandler&>(&MultiDeviceCalibration::setInitialGuesses), "previous"_a)
        .def("setStereoPair", &MultiDeviceCalibration::setStereoPair, "deviceId"_a, "leftSocket"_a, "rightSocket"_a)
        .def("setMethod", &MultiDeviceCalibration::setMethod, "method"_a, DOC(dai, beta, node, MultiDeviceCalibration, setMethod))
        .def("getMethod", &MultiDeviceCalibration::getMethod, DOC(dai, beta, node, MultiDeviceCalibration, getMethod))
        .def("setApproximateDistance",
             &MultiDeviceCalibration::setApproximateDistance,
             "deviceIdA"_a,
             "deviceIdB"_a,
             "distance"_a,
             "tolerance"_a,
             "unit"_a = LengthUnit::CENTIMETER,
             DOC(dai, beta, node, MultiDeviceCalibration, setApproximateDistance))
        .def("setDeviceCalibration", &MultiDeviceCalibration::setDeviceCalibration, "deviceId"_a, "calibration"_a);
}
