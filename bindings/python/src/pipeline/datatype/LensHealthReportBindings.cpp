#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/LensHealthReport.hpp"

void bind_lenshealthreport(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    py::class_<LensHealthReport, Py<LensHealthReport>, Buffer, py::smart_holder> report(m, "LensHealthReport", DOC(dai, LensHealthReport));
    py::enum_<LensHealthReport::Status> status(report, "Status", DOC(dai, LensHealthReport, Status));

    Callstack* callstack = static_cast<Callstack*>(pCallstack);
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    status.value("OK", LensHealthReport::Status::OK, DOC(dai, LensHealthReport, Status, OK))
        .value("WARNING", LensHealthReport::Status::WARNING, DOC(dai, LensHealthReport, Status, WARNING))
        .value("DEGRADED", LensHealthReport::Status::DEGRADED, DOC(dai, LensHealthReport, Status, DEGRADED));

    report.def(py::init<>())
        .def_readwrite("sharpnessScore", &LensHealthReport::sharpnessScore, DOC(dai, LensHealthReport, sharpnessScore))
        .def_readwrite("glareFraction", &LensHealthReport::glareFraction, DOC(dai, LensHealthReport, glareFraction))
        .def_readwrite("darkFraction", &LensHealthReport::darkFraction, DOC(dai, LensHealthReport, darkFraction))
        .def_readwrite("intensityStdDev", &LensHealthReport::intensityStdDev, DOC(dai, LensHealthReport, intensityStdDev))
        .def_readwrite("dirtScore", &LensHealthReport::dirtScore, DOC(dai, LensHealthReport, dirtScore))
        .def_readwrite("dirtTileX", &LensHealthReport::dirtTileX, DOC(dai, LensHealthReport, dirtTileX))
        .def_readwrite("dirtTileY", &LensHealthReport::dirtTileY, DOC(dai, LensHealthReport, dirtTileY))
        .def_readwrite("processingTimeMs", &LensHealthReport::processingTimeMs, DOC(dai, LensHealthReport, processingTimeMs))
        .def_readwrite("stereoValidFraction", &LensHealthReport::stereoValidFraction, DOC(dai, LensHealthReport, stereoValidFraction))
        .def_readwrite("stereoMeanConfidence", &LensHealthReport::stereoMeanConfidence, DOC(dai, LensHealthReport, stereoMeanConfidence))
        .def_readwrite("isBlurry", &LensHealthReport::isBlurry, DOC(dai, LensHealthReport, isBlurry))
        .def_readwrite("hasGlare", &LensHealthReport::hasGlare, DOC(dai, LensHealthReport, hasGlare))
        .def_readwrite("isDark", &LensHealthReport::isDark, DOC(dai, LensHealthReport, isDark))
        .def_readwrite("isOccluded", &LensHealthReport::isOccluded, DOC(dai, LensHealthReport, isOccluded))
        .def_readwrite("hasDirt", &LensHealthReport::hasDirt, DOC(dai, LensHealthReport, hasDirt))
        .def_readwrite("stereoDegraded", &LensHealthReport::stereoDegraded, DOC(dai, LensHealthReport, stereoDegraded))
        .def_readwrite("status", &LensHealthReport::status, DOC(dai, LensHealthReport, status))
        .def("getDatatype", &LensHealthReport::getDatatype, DOC(dai, LensHealthReport, getDatatype));
}
