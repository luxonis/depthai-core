#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/LensHealthConfig.hpp"

void bind_lenshealthconfig(pybind11::module& m, void* pCallstack) {
    using namespace dai;
    py::class_<LensHealthConfig, Py<LensHealthConfig>, Buffer, py::smart_holder> config(m, "LensHealthConfig", DOC(dai, LensHealthConfig));

    Callstack* callstack = static_cast<Callstack*>(pCallstack);
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    config.def(py::init<>())
        .def_readwrite("analysisWidth", &LensHealthConfig::analysisWidth, DOC(dai, LensHealthConfig, analysisWidth))
        .def_readwrite("processEveryNFrames", &LensHealthConfig::processEveryNFrames, DOC(dai, LensHealthConfig, processEveryNFrames))
        .def_readwrite("blurThreshold", &LensHealthConfig::blurThreshold, DOC(dai, LensHealthConfig, blurThreshold))
        .def_readwrite("glarePixelThreshold", &LensHealthConfig::glarePixelThreshold, DOC(dai, LensHealthConfig, glarePixelThreshold))
        .def_readwrite("glareFractionThreshold", &LensHealthConfig::glareFractionThreshold, DOC(dai, LensHealthConfig, glareFractionThreshold))
        .def_readwrite("darkPixelThreshold", &LensHealthConfig::darkPixelThreshold, DOC(dai, LensHealthConfig, darkPixelThreshold))
        .def_readwrite("darkFractionThreshold", &LensHealthConfig::darkFractionThreshold, DOC(dai, LensHealthConfig, darkFractionThreshold))
        .def_readwrite("occlusionVarianceThreshold", &LensHealthConfig::occlusionVarianceThreshold, DOC(dai, LensHealthConfig, occlusionVarianceThreshold))
        .def_readwrite("minStereoValidFraction", &LensHealthConfig::minStereoValidFraction, DOC(dai, LensHealthConfig, minStereoValidFraction))
        .def_readwrite("minStereoMeanConfidence", &LensHealthConfig::minStereoMeanConfidence, DOC(dai, LensHealthConfig, minStereoMeanConfidence))
        .def_readwrite("dirtPersistenceFrames", &LensHealthConfig::dirtPersistenceFrames, DOC(dai, LensHealthConfig, dirtPersistenceFrames))
        .def_readwrite("minEgoMotionPx", &LensHealthConfig::minEgoMotionPx, DOC(dai, LensHealthConfig, minEgoMotionPx))
        .def_readwrite("dirtGradientRatio", &LensHealthConfig::dirtGradientRatio, DOC(dai, LensHealthConfig, dirtGradientRatio))
        .def_readwrite("dirtMotionRatio", &LensHealthConfig::dirtMotionRatio, DOC(dai, LensHealthConfig, dirtMotionRatio))
        .def("validate", &LensHealthConfig::validate, DOC(dai, LensHealthConfig, validate))
        .def("getDatatype", &LensHealthConfig::getDatatype, DOC(dai, LensHealthConfig, getDatatype));
}
