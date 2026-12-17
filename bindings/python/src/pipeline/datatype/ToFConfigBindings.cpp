#include <pybind11/chrono.h>
#include <pybind11/numpy.h>

#include <memory>
#include <unordered_map>

#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/ToFConfig.hpp"
#include "pipeline/CommonBindings.hpp"

void bind_tofconfig(pybind11::module& m, void* pCallstack) {
    using namespace dai;

    py::class_<ToFConfig, Py<ToFConfig>, Buffer, py::smart_holder> toFConfig(m, "ToFConfig", DOC(dai, ToFConfig));
    py::enum_<ToFConfig::Profile> toFConfigProfile(toFConfig, "Profile", DOC(dai, ToFConfig, Profile));

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    toFConfigProfile.value("LOW_RANGE", ToFConfig::Profile::LOW_RANGE)
        .value("MID_RANGE", ToFConfig::Profile::MID_RANGE)
        .value("HIGH_RANGE", ToFConfig::Profile::HIGH_RANGE)
        .export_values();

    toFConfig.def(py::init<>())
        .def("__repr__", &ToFConfig::str)
        .def_property(
            "profile",
            [](const ToFConfig& self) { return self.profile; },
            [](ToFConfig& self, ToFConfig::Profile profile) { self.setProfilePreset(profile); },
            DOC(dai, ToFConfig, profile))
        .def_readwrite("median", &ToFConfig::median, DOC(dai, ToFConfig, median))
        .def_readwrite("enablePhaseShuffleTemporalFilter", &ToFConfig::enablePhaseShuffleTemporalFilter, DOC(dai, ToFConfig, enablePhaseShuffleTemporalFilter))
        .def_readwrite("enableBurstMode", &ToFConfig::enableBurstMode, DOC(dai, ToFConfig, enableBurstMode))
        .def_readwrite("enableIntermediateDepth", &ToFConfig::enableIntermediateDepth, DOC(dai, ToFConfig, enableIntermediateDepth))
        .def_readwrite("enableDistortionCorrection", &ToFConfig::enableDistortionCorrection, DOC(dai, ToFConfig, enableDistortionCorrection))
        .def_readwrite("phaseUnwrappingLevel", &ToFConfig::phaseUnwrappingLevel, DOC(dai, ToFConfig, phaseUnwrappingLevel))
        .def_readwrite("enableFPPNCorrection", &ToFConfig::enableFPPNCorrection, DOC(dai, ToFConfig, enableFPPNCorrection))
        .def_readwrite("enableOpticalCorrection", &ToFConfig::enableOpticalCorrection, DOC(dai, ToFConfig, enableOpticalCorrection))
        .def_readwrite("enableTemperatureCorrection", &ToFConfig::enableTemperatureCorrection, DOC(dai, ToFConfig, enableTemperatureCorrection))
        .def_readwrite("enableWiggleCorrection", &ToFConfig::enableWiggleCorrection, DOC(dai, ToFConfig, enableWiggleCorrection))
        .def_readwrite("enablePhaseUnwrapping", &ToFConfig::enablePhaseUnwrapping, DOC(dai, ToFConfig, enablePhaseUnwrapping))
        .def_readwrite("phaseUnwrapErrorThreshold", &ToFConfig::phaseUnwrapErrorThreshold, DOC(dai, ToFConfig, phaseUnwrapErrorThreshold))
        .def_readwrite("confidenceThreshold", &ToFConfig::confidenceThreshold, DOC(dai, ToFConfig, confidenceThreshold))
        .def_readonly_static("DEFAULT_CONFIDENCE_THRESHOLD_RVC4", &ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC4)
        .def_readonly_static("DEFAULT_CONFIDENCE_THRESHOLD_RVC2", &ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC2)

        .def("setMedianFilter", &ToFConfig::setMedianFilter, DOC(dai, ToFConfig, setMedianFilter))
        .def("setConfidenceThreshold", &ToFConfig::setConfidenceThreshold, DOC(dai, ToFConfig, setConfidenceThreshold))
        .def("setProfilePreset", &ToFConfig::setProfilePreset, DOC(dai, ToFConfig, setProfilePreset))

        ;
}
