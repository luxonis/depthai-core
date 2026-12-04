#include <pybind11/chrono.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <memory>

#include "DatatypeBindings.hpp"
#include "depthai/pipeline/datatype/DynamicCalibrationControl.hpp"
#include "depthai/pipeline/node/DynamicCalibrationNode.hpp"

namespace py = pybind11;

void bind_dynamic_calibration_control(py::module& m, void* pCallstack) {
    using namespace dai;
    using DCC = dai::DynamicCalibrationControl;

    auto cls = py::class_<DCC, Py<DCC>, Buffer, py::smart_holder>(m, "DynamicCalibrationControl");
    auto cmds = py::class_<DCC::Commands>(cls, "Commands");

    py::enum_<DCC::PerformanceMode>(cls, "PerformanceMode")
        .value("DEFAULT", DCC::PerformanceMode::DEFAULT)
        .value("STATIC_SCENERY", DCC::PerformanceMode::STATIC_SCENERY)
        .value("OPTIMIZE_SPEED", DCC::PerformanceMode::OPTIMIZE_SPEED)
        .value("OPTIMIZE_PERFORMANCE", DCC::PerformanceMode::OPTIMIZE_PERFORMANCE)
        .value("SKIP_CHECKS", DCC::PerformanceMode::SKIP_CHECKS)
        .value("RELAXED_COVERAGE", DCC::PerformanceMode::RELAXED_COVERAGE)
        .export_values();

    using Calibrate = DCC::Commands::Calibrate;
    using CalibrationQuality = DCC::Commands::CalibrationQuality;
    using StartCalibration = DCC::Commands::StartCalibration;
    using StopCalibration = DCC::Commands::StopCalibration;
    using LoadImage = DCC::Commands::LoadImage;
    using ApplyCalibration = DCC::Commands::ApplyCalibration;
    using ResetData = DCC::Commands::ResetData;
    using SetPerformanceMode = DCC::Commands::SetPerformanceMode;
    using ComputeCalibrationMetrics = dai::DynamicCalibrationControl::Commands::ComputeCalibrationMetrics;

    py::class_<Calibrate, std::shared_ptr<Calibrate>>(cmds, "Calibrate")
        .def(py::init<bool, bool>(), py::arg("force") = false, py::arg("keepCameraCenters") = true)
        .def_readwrite("force", &Calibrate::force)
        .def_readwrite("keepCameraCenters", &Calibrate::keepCameraCenters);

    py::class_<ComputeCalibrationMetrics, std::shared_ptr<ComputeCalibrationMetrics>>(cmds, "ComputeCalibrationMetrics")
        .def(py::init<>())
        .def(py::init<dai::CalibrationHandler&>(), py::arg("calibration"))
        .def_readwrite("calibration", &ComputeCalibrationMetrics::calibration);

    py::class_<CalibrationQuality, py::smart_holder>(cmds, "CalibrationQuality")
        .def(py::init<bool>(), py::arg("force") = false)
        .def_readwrite("force", &CalibrationQuality::force);

    py::class_<StartCalibration, std::shared_ptr<StartCalibration>>(cmds, "StartCalibration")
        .def(py::init([](float loadImagePeriod, float calibrationPeriod, bool keepCameraCenters) {
                 return StartCalibration(std::chrono::duration<float>(loadImagePeriod), std::chrono::duration<float>(calibrationPeriod), keepCameraCenters);
             }),
             py::arg("loadImagePeriod") = 0.5f,
             py::arg("calibrationPeriod") = 5.0f,
             py::arg("keepCameraCenters") = true)
        .def(py::init<std::chrono::duration<float>, std::chrono::duration<float>, bool>(),
             py::arg("loadImagePeriod"),
             py::arg("calibrationPeriod") = std::chrono::duration<float>(5.0f),
             py::arg("keepCameraCenters") = true)
        .def_readwrite("loadImagePeriod", &StartCalibration::loadImagePeriod)
        .def_readwrite("calibrationPeriod", &StartCalibration::calibrationPeriod)
        .def_readwrite("keepCameraCenters", &StartCalibration::keepCameraCenters);

    py::class_<StopCalibration, std::shared_ptr<StopCalibration>>(cmds, "StopCalibration").def(py::init<>());

    py::class_<LoadImage, std::shared_ptr<LoadImage>>(cmds, "LoadImage").def(py::init<>());

    py::class_<ApplyCalibration, std::shared_ptr<ApplyCalibration>>(cmds, "ApplyCalibration")
        .def(py::init<>())
        .def(py::init<const dai::CalibrationHandler&, bool>(), py::arg("calibration"), py::arg("flash") = false)
        .def_readwrite("calibration", &ApplyCalibration::calibration)
        .def_readwrite("flash", &ApplyCalibration::flash);

    py::class_<ResetData, std::shared_ptr<ResetData>>(cmds, "ResetData").def(py::init<>());

    py::class_<SetPerformanceMode, std::shared_ptr<SetPerformanceMode>>(cmds, "SetPerformanceMode")
        .def(py::init<dai::DynamicCalibrationControl::PerformanceMode>(), py::arg("performanceMode"))
        .def_readwrite("performanceMode", &SetPerformanceMode::performanceMode);

    cls.def(py::init<>())
        .def(py::init<const Calibrate&>())
        .def(py::init<const CalibrationQuality&>())
        .def(py::init<const StartCalibration&>())
        .def(py::init<const StopCalibration&>())
        .def(py::init<const LoadImage&>())
        .def(py::init<const ApplyCalibration&>())
        .def(py::init<const ResetData&>())
        .def(py::init<const SetPerformanceMode&>());
    // clang-format off
    cls.def_static(
           "calibrate",
           &DCC::calibrate,
           py::arg("force") = false,
           py::arg("keepCameraCenters") = true,
           "Create a DynamicCalibrationControl with a Calibrate command.");
    cls.def_static(
           "computeCalibrationMetrics",
           &DCC::computeCalibrationMetrics,
           py::arg("calibration"),
           "Comute metrics on the given calibration.");
    cls.def_static(
           "calibrationQuality",
           &DCC::calibrationQuality,
           py::arg("force") = false,
           "Create a DynamicCalibrationControl with a CalibrationQuality command.");
    cls.def_static(
           "startCalibration",
           [](float loadImagePeriod, float calibrationPeriod, bool keepCameraCenters) {
               return DCC::startCalibration(std::chrono::duration<float>(loadImagePeriod), std::chrono::duration<float>(calibrationPeriod), keepCameraCenters);
           },
           py::arg("loadImagePeriod") = 0.5f,
           py::arg("calibrationPeriod") = 5.0f,
           py::arg("keepCameraCenters") = true,
           "Create a DynamicCalibrationControl with a StartCalibration command.");
    cls.def_static(
           "startCalibration",
           py::overload_cast<>(&DCC::startCalibration),
           "Create a DynamicCalibrationControl with a StartCalibration command.");
    cls.def_static(
           "startCalibration",
           py::overload_cast<std::chrono::duration<float>, std::chrono::duration<float>, bool>(&DCC::startCalibration),
           py::arg("loadImagePeriod"),
           py::arg("calibrationPeriod") = std::chrono::duration<float>(5.0f),
           py::arg("keepCameraCenters") = true,
           "Create a DynamicCalibrationControl with a StartCalibration command.");
    cls.def_static(
           "stopCalibration",
           &DCC::stopCalibration,
           "Create a DynamicCalibrationControl with a StopCalibration command.");
    cls.def_static(
           "loadImage",
           &DCC::loadImage,
           "Create a DynamicCalibrationControl with a LoadImage command.");
    cls.def_static(
           "applyCalibration",
           &DCC::applyCalibration,
           py::arg("calibration"),
           py::arg("flash") = false,
           "Create a DynamicCalibrationControl with an ApplyCalibration command.");
    cls.def_static(
           "resetData",
           &DCC::resetData,
           "Create a DynamicCalibrationControl with a ResetData command.");
    cls.def_static(
           "setPerformanceMode",
           &DCC::setPerformanceMode,
           py::arg("mode") = dai::DynamicCalibrationControl::PerformanceMode::DEFAULT,
           "Create a DynamicCalibrationControl with a SetPerformanceMode command.");
    // clang-format on
    auto* callstack = static_cast<Callstack*>(pCallstack);
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);
}
