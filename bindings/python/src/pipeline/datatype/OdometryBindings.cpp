#include <memory>

#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "pipeline/CommonBindings.hpp"

void bind_odometry(pybind11::module& m, void* pCallstack) {
    using namespace dai;

    py::class_<Odometry, Py<Odometry>, TransformData, py::smart_holder> odometry(m, "Odometry", DOC(dai, Odometry));
    py::enum_<Odometry::TrackingStatus>(odometry, "TrackingStatus", DOC(dai, Odometry, TrackingStatus))
        .value("OK", Odometry::TrackingStatus::OK)
        .value("DEGRADED", Odometry::TrackingStatus::DEGRADED)
        .value("LOST", Odometry::TrackingStatus::LOST);
    py::enum_<Odometry::MapStatus>(odometry, "MapStatus", DOC(dai, Odometry, MapStatus))
        .value("NONE", Odometry::MapStatus::NONE)
        .value("SEARCHING", Odometry::MapStatus::SEARCHING)
        .value("LOCALIZED", Odometry::MapStatus::LOCALIZED);

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    odometry.def(py::init<>())
        .def(py::init<double, double, double, double, double, double, double, const Point3d&>(),
             py::arg("x"),
             py::arg("y"),
             py::arg("z"),
             py::arg("qx"),
             py::arg("qy"),
             py::arg("qz"),
             py::arg("qw"),
             py::arg("velocity"),
             DOC(dai, Odometry, Odometry))
        .def("__repr__", &Odometry::str)
        .def_readwrite("velocity", &Odometry::velocity)
        .def_readwrite("angularVelocity", &Odometry::angularVelocity)
        .def_readwrite("status", &Odometry::status)
        .def_readwrite("mapStatus", &Odometry::mapStatus);
}
