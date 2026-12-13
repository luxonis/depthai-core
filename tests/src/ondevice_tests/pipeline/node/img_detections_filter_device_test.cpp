#include "../../../onhost_tests/pipeline/node/img_detections_filter_test_cases.hpp"
#include "buffer_test_utils.hpp"

using namespace filtertest;

TEST_CASE("ImgDetectionsFilter V-1: single input defaults to device", "[ImgDetectionsFilter][EX-1]") {
    FilterHarness h({}, {"cam"}, true);
    requireDeviceFilter(h);
    h.pipeline.build();
    REQUIRE_FALSE(h.runOnHost());
}
TEST_CASE("ImgDetectionsFilter V-1b: RVC2 defaults to host", "[ImgDetectionsFilter][EX-1]") {
    FilterHarness h({}, {"cam"}, true);
    const auto device = h.pipeline.getDefaultDevice();
    REQUIRE(device != nullptr);
    if(device->getPlatform() != dai::Platform::RVC2) SKIP("V-1b requires RVC2");
    h.pipeline.build();
    REQUIRE(h.runOnHost());
}
TEST_CASE("ImgDetectionsFilter V-1c: unlinked key does not change device placement", "[ImgDetectionsFilter][EX-1][IN-4]") {
    FilterHarness h({}, {"a"}, true);
    requireDeviceFilter(h);
    h.accessUnlinked("b");
    h.pipeline.build();
    REQUIRE_FALSE(h.runOnHost());
}
TEST_CASE("ImgDetectionsFilter V-2: multiple keys default to host", "[ImgDetectionsFilter][EX-1]") {
    FilterSettings s;
    s.reference = transformation();
    FilterHarness h(s, {"a", "b"}, true);
    requireDeviceFilter(h);
    h.pipeline.build();
    REQUIRE(h.runOnHost());
}
TEST_CASE("ImgDetectionsFilter V-3: device placement rejects multiple keys", "[ImgDetectionsFilter][EX-2][ER-3]") {
    FilterSettings s;
    s.reference = transformation();
    FilterHarness h(s, {"a", "b"}, true);
    requireDeviceFilter(h);
    h.setRunOnHost(false);
    REQUIRE_THROWS_WITH(h.pipeline.start(), Catch::Matchers::ContainsSubstring("device execution supports only one linked input"));
}
TEST_CASE("ImgDetectionsFilter V-4: explicit host placement", "[ImgDetectionsFilter][EX-1]") {
    FilterHarness h({}, {"cam"}, true);
    requireDeviceFilter(h);
    h.setRunOnHost(true);
    h.pipeline.build();
    REQUIRE(h.runOnHost());
}
TEST_CASE("ImgDetectionsFilter V-4b: a linked source mask selects the host", "[ImgDetectionsFilter][EX-1]") {
    FilterHarness h({}, {"cam"}, true);
    requireDeviceFilter(h);
    h.linkMask();
    SECTION("automatic placement") {
        h.pipeline.build();
        REQUIRE(h.runOnHost());
    }
    SECTION("forced device placement") {
        h.setRunOnHost(false);
        REQUIRE_THROWS_WITH(h.pipeline.start(), Catch::Matchers::ContainsSubstring("source masks require host execution"));
    }
}
TEST_CASE("ImgDetectionsFilter V-5: device output matches shared host cases", "[ImgDetectionsFilter][EX-3]") {
    for(const auto* id : {"B-1", "B-3", "B-4", "B-8", "D-1", "E-1", "E-2", "R-1", "R-3"}) {
        DYNAMIC_SECTION(id) {
            runSharedCase(id, true);
        }
    }
}
TEST_CASE("ImgDetectionsFilter V-6: all config options roundtrip through hardware", "[ImgDetectionsFilter][skill-E]") {
    dai::Pipeline pipeline;
    REQUIRE(pipeline.getDefaultDevice() != nullptr);
    const bool useGate = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2NG;
    std::shared_ptr<dai::InputQueue> input;
    std::shared_ptr<dai::MessageQueue> output;
    if(useGate) {
        // RVC2NG can round-trip the config through Gate without a Script runtime.
        auto gate = pipeline.create<dai::node::Gate>();
        input = gate->input.createInputQueue();
        output = gate->output.createOutputQueue();
    } else {
        auto script = pipeline.create<dai::node::Script>();
        script->setScript(R"(
while True:
    config = node.inputs['in'].get()
    assert config.getSequenceNum() == 42
    config.setSequenceNum(43)
    node.outputs['out'].send(config)
)");
        input = script->inputs["in"].createInputQueue();
        output = script->outputs["out"].createOutputQueue();
    }
    const auto config = makeConfig(nondefaultSettings());
    config->setSequenceNum(42);
    // Set all three clocks explicitly to exercise metadata preservation.
    config->ts = {10, 123456000};
    config->tsDevice = {9, 987654000};
    config->tsSystem = dai::Timestamp{1700000000, 123456000};
    auto expected = *config;
    if(!useGate) expected.setSequenceNum(43);
    pipeline.start();
    input->send(config);
    const auto result = buffer_test::take<dai::ImgDetectionsFilterConfig>(output);
    REQUIRE(result->getDatatype() == config->getDatatype());
    REQUIRE(result->getSequenceNum() == expected.getSequenceNum());
    REQUIRE(dai::utility::serialize(*result) == dai::utility::serialize(expected));
}
