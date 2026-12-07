#include <pybind11/chrono.h>

#include <memory>

#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/SyncConfig.hpp"
#include "pipeline/CommonBindings.hpp"

void bind_syncconfig(pybind11::module& m, void* pCallstack) {
    using namespace dai;

    py::class_<SyncConfig, Py<SyncConfig>, Buffer, py::smart_holder> syncConfig(m, "SyncConfig", DOC(dai, SyncConfig));

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    syncConfig.def(py::init<>())
        .def("__repr__", &SyncConfig::str)
        .def_readwrite("syncThresholdNs", &SyncConfig::syncThresholdNs, DOC(dai, SyncConfig, syncThresholdNs))
        .def_readwrite("syncAttempts", &SyncConfig::syncAttempts, DOC(dai, SyncConfig, syncAttempts))
        .def("setSyncThreshold", &SyncConfig::setSyncThreshold, py::arg("syncThreshold"), DOC(dai, SyncConfig, setSyncThreshold))
        .def("getSyncThreshold", &SyncConfig::getSyncThreshold, DOC(dai, SyncConfig, getSyncThreshold))
        .def("setSyncAttempts", &SyncConfig::setSyncAttempts, py::arg("syncAttempts"), DOC(dai, SyncConfig, setSyncAttempts))
        .def("getSyncAttempts", &SyncConfig::getSyncAttempts, DOC(dai, SyncConfig, getSyncAttempts));
}
