#include <catch2/catch_all.hpp>
#include <string>
#include <utility>

#include "depthai/depthai.hpp"

// Host-only checks for the multi-device pipeline API (no device required)

TEST_CASE("DeviceInfo::local targets the booted local shared-memory device") {
    auto info = dai::DeviceInfo::local();
    REQUIRE(info.state == X_LINK_BOOTED);
    REQUIRE(info.protocol == X_LINK_LOCAL_SHDMEM);
}

TEST_CASE("InputMap::getSourceDevices keeps grouped inputs apart") {
    dai::Pipeline p(false);
    auto producer = p.create<dai::node::Sync>();
    auto consumer = p.create<dai::node::Sync>();
    producer->out.link(consumer->inputs["x"]);
    producer->out.link(consumer->inputs[std::pair<std::string, std::string>{"grpA", "x"}]);
    producer->out.link(consumer->inputs[std::pair<std::string, std::string>{"grpB", "x"}]);

    auto sources = consumer->inputs.getSourceDevices();
    REQUIRE(sources.size() == 3);
    REQUIRE(sources.count("x") == 1);
    REQUIRE(sources.count("grpA/x") == 1);
    REQUIRE(sources.count("grpB/x") == 1);
    for(const auto& entry : sources) {
        REQUIRE(entry.second == nullptr);
    }
}
