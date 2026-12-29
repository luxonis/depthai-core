#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <memory>

#include "depthai/depthai.hpp"

// Every AprilTagConfig field keeps its value through a device roundtrip
TEST_CASE("AprilTagConfig survives a device roundtrip", "[AprilTagConfig]") {
    dai::Pipeline pipeline;
    auto script = pipeline.create<dai::node::Script>();
    script->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
    auto input = script->inputs["in"].createInputQueue();
    auto output = script->outputs["out"].createOutputQueue();
    pipeline.start();

    auto config = std::make_shared<dai::AprilTagConfig>();
    config->setSequenceNum(42);
    config->setFamily(dai::AprilTagConfig::Family::TAG_25H9);
    config->quadDecimate = 2;
    config->quadSigma = 0.75f;
    config->refineEdges = false;
    config->decodeSharpening = 0.5f;
    config->maxHammingDistance = 2;
    config->quadThresholds.minClusterPixels = 12;
    config->quadThresholds.maxNmaxima = 7;
    config->quadThresholds.criticalDegree = 15.5f;
    config->quadThresholds.maxLineFitMse = 8.25f;
    config->quadThresholds.minWhiteBlackDiff = 18;
    config->quadThresholds.deglitch = true;
    input->send(config);

    bool timedOut = false;
    const auto received = output->get<dai::AprilTagConfig>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(received != nullptr);
    REQUIRE(received->getDatatype() == dai::DatatypeEnum::AprilTagConfig);
    REQUIRE(received->getSequenceNum() == 42);
    REQUIRE(received->family == dai::AprilTagConfig::Family::TAG_25H9);
    REQUIRE(received->quadDecimate == 2);
    REQUIRE(received->quadSigma == 0.75f);
    REQUIRE(received->refineEdges == false);
    REQUIRE(received->decodeSharpening == 0.5f);
    REQUIRE(received->maxHammingDistance == 2);
    REQUIRE(received->quadThresholds.minClusterPixels == 12);
    REQUIRE(received->quadThresholds.maxNmaxima == 7);
    REQUIRE(received->quadThresholds.criticalDegree == 15.5f);
    REQUIRE(received->quadThresholds.maxLineFitMse == 8.25f);
    REQUIRE(received->quadThresholds.minWhiteBlackDiff == 18);
    REQUIRE(received->quadThresholds.deglitch == true);
    // RVC2 fills missing transport timestamps. Compare the rest of the serialized config.
    received->setTimestamp(config->getTimestamp());
    received->setTimestampDevice(config->getTimestampDevice());
    received->setTimestampSystem(config->getTimestampSystem());
    REQUIRE(dai::utility::serialize(*received) == dai::utility::serialize(*config));
}
