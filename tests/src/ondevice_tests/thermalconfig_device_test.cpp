#include <catch2/catch_test_macros.hpp>
#include <chrono>

#include "depthai/depthai.hpp"

// Every ThermalConfig field, the histogram ROI too, keeps its value through a device roundtrip. Needs no thermal camera.
TEST_CASE("ThermalConfig survives a device roundtrip", "[ThermalConfig]") {
    using Config = dai::ThermalConfig;
    dai::Pipeline pipeline;
    auto script = pipeline.create<dai::node::Script>();
    script->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
    auto input = script->inputs["in"].createInputQueue();
    auto output = script->outputs["out"].createOutputQueue();
    pipeline.start();

    auto config = std::make_shared<Config>();
    auto& ambient = config->ambientParams;
    ambient.distance = 256;
    ambient.reflectionTemperature = 300;
    ambient.atmosphericTemperature = 301;
    ambient.targetEmissivity = 120;
    ambient.atmosphericTransmittance = 127;
    ambient.gainMode = Config::ThermalGainMode::LOW;
    ambient.temperatureOffset = -1.5f;
    auto& ffc = config->ffcParams;
    ffc.autoFFC = false;
    ffc.minFFCInterval = 15;
    ffc.maxFFCInterval = 600;
    ffc.autoFFCTempThreshold = 3;
    ffc.fallProtection = true;
    ffc.minShutterInterval = 5;
    ffc.closeManualShutter = true;
    ffc.antiFallProtectionThresholdHighGainMode = 100;
    ffc.antiFallProtectionThresholdLowGainMode = 200;
    ffc.triggerFFC = true;
    auto& image = config->imageParams;
    image.timeNoiseFilterLevel = 1;
    image.spatialNoiseFilterLevel = 2;
    image.digitalDetailEnhanceLevel = 3;
    image.brightnessLevel = 40;
    image.contrastLevel = 50;
    image.orientation = Config::MirrorFlip;
    image.colorPalette = Config::ThermalColorPalette::IRON;
    image.gradientCorrection = true;
    image.pipelineMode = Config::ThermalPipelineMode::EAGLE;
    auto& agc = config->agcParams;
    agc.mode = Config::ThermalAGCMode::LINEAR;
    agc.linearLockMode = Config::ThermalLinearAGCLockMode::MANUAL_MAX;
    agc.linearMin = 20.5f;
    agc.linearMax = 40.25f;
    auto& histEq = agc.histEq;
    histEq.plateau = 0.03f;
    histEq.plateauRedistributionMode = Config::ThermalHistEqPlateauRedistributionMode::ACTIVE_BINS_ONLY;
    histEq.gainLimit = 4.0f;
    histEq.gainLimitFactorMode = Config::ThermalHistEqGainLimitFactorMode::MANUAL;
    histEq.gainLimitFactorYMin = 0.5f;
    histEq.gainLimitFactorXMax = 1000;
    histEq.alphaTimeSeconds = 2.0f;
    histEq.trimLeft = 0.01f;
    histEq.trimRight = 0.02f;
    histEq.roiEnable = true;
    histEq.roi = dai::Rect(0.25f, 0.125f, 0.5f, 0.75f, true);
    config->fscParams.enable = true;
    config->fscParams.action = Config::ThermalFSCAction::CLEAR;
    config->setSequenceNum(42);
    input->send(config);

    bool timedOut = false;
    const auto received = output->get<Config>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(received != nullptr);
    REQUIRE(received->getDatatype() == dai::DatatypeEnum::ThermalConfig);
    REQUIRE(received->ambientParams.temperatureOffset == -1.5f);
    REQUIRE(received->ffcParams.triggerFFC == true);
    REQUIRE(received->imageParams.colorPalette == Config::ThermalColorPalette::IRON);
    REQUIRE(received->imageParams.pipelineMode == Config::ThermalPipelineMode::EAGLE);
    REQUIRE(received->agcParams.linearLockMode == Config::ThermalLinearAGCLockMode::MANUAL_MAX);
    REQUIRE(received->agcParams.histEq.gainLimitFactorXMax == 1000u);
    const auto& roi = received->agcParams.histEq.roi;
    REQUIRE(roi.has_value());
    REQUIRE(roi->x == 0.25f);
    REQUIRE(roi->y == 0.125f);
    REQUIRE(roi->width == 0.5f);
    REQUIRE(roi->height == 0.75f);
    REQUIRE(roi->isNormalized());
    REQUIRE(received->fscParams.action == Config::ThermalFSCAction::CLEAR);
    REQUIRE(received->getSequenceNum() == 42);
    // RVC2 fills missing transport timestamps. Compare the rest of the serialized config.
    received->setTimestamp(config->getTimestamp());
    received->setTimestampDevice(config->getTimestampDevice());
    received->setTimestampSystem(config->getTimestampSystem());
    REQUIRE(dai::utility::serialize(*received) == dai::utility::serialize(*config));
}
