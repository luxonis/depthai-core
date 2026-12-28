#include <catch2/catch_test_macros.hpp>
#include <chrono>

#include "depthai/depthai.hpp"

// Every PointCloudConfig field keeps its value through a device roundtrip
TEST_CASE("PointCloudConfig survives a device roundtrip", "[PointCloudConfig]") {
    dai::Pipeline pipeline;
    auto script = pipeline.create<dai::node::Script>();
    script->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
    auto input = script->inputs["in"].createInputQueue();
    auto output = script->outputs["out"].createOutputQueue();
    pipeline.start();

    auto config = std::make_shared<dai::PointCloudConfig>();
    config->setLengthUnit(dai::LengthUnit::METER);
    config->setMinDistance(0.35f).setMaxDistance(4.5f).setVoxelSize(0.05f);
    input->send(config);

    bool timedOut = false;
    const auto received = output->get<dai::PointCloudConfig>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(received != nullptr);
    REQUIRE(received->getMinDistance() == 0.35f);
    REQUIRE(received->getMaxDistance() == 4.5f);
    REQUIRE(received->getVoxelSize() == 0.05f);
    REQUIRE(dai::utility::serialize(*received) == dai::utility::serialize(*config));
}
