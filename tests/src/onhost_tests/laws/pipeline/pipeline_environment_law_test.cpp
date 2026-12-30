#include <csignal>

#include "depthai/utility/Initialization.hpp"
#include "pipeline_rig.hpp"

static const auto folder = std::filesystem::temp_directory_path() / ("env-law-" + std::to_string(std::random_device{}()));
static const int environment = [] {  // depthai reads each variable one time
    setenv("DEPTHAI_PIPELINE_DEBUGGING", "1", 1);
    return setenv("DEPTHAI_RECORD", (folder / "record").c_str(), 1) + setenv("DEPTHAI_REPLAY", (folder / "replay").c_str(), 1);
}();

#ifdef DEPTHAI_ENABLE_BACKWARD  // Else there is no signal handler
TEST_CASE("one initialization with a signal handler", "[.]") {
    const auto handler = [] {
        struct sigaction now = {};
        sigaction(SIGSEGV, nullptr, &now);
        return now.sa_sigaction;
    };
    const auto before = handler();
    CHECK(dai::initialize("law", true));
    const char* on = std::getenv("DEPTHAI_INSTALL_SIGNAL_HANDLER");
    CHECK((handler() != before) == (on == nullptr));
}
TEST_CASE("initialize() installs a signal handler, unless DEPTHAI_INSTALL_SIGNAL_HANDLER is 0") {
    inNewProcesses({{"one initialization with a signal handler", {"", "DEPTHAI_INSTALL_SIGNAL_HANDLER=0"}}});
}
#endif

TEST_CASE("DEPTHAI_RECORD and DEPTHAI_REPLAY switch a pipeline on when their folder is there, and both together do nothing") {
    Rig rig(1);
    rig.script(0);
    const auto enabled = [&] { return std::pair(rig.p.isHolisticRecordEnabled(), rig.p.isHolisticReplayEnabled()); };
    CHECK(enabled() == std::pair(false, false));
    std::filesystem::create_directories(folder / "record");
    CHECK(enabled() == std::pair(true, false));
    std::filesystem::create_directories(folder / "replay");
    CHECK(enabled() == std::pair(true, true));
    rig.p.start();
    CHECK(enabled() == std::pair(false, false));
    rig.p.stop();
    rig.p.wait();
    CHECK(std::filesystem::is_empty(folder / "record"));
    std::filesystem::remove_all(folder);
}

TEST_CASE("with DEPTHAI_PIPELINE_DEBUGGING the host and the camera each have one collector for the events of all their nodes") {
    Rig rig(1);
    const auto script = rig.script(0);
    const auto node = rig.p.create<HostNode>();
    script->outputs["out"].link(node->inputs["in"]), node->outputs["out"].link(script->inputs["in"]);
    rig.p.start();
    const auto all = rig.p.getPipelineSchema(), user = rig.p.getPipelineSchema(dai::SerializationType::JSON, false);
    std::map<bool, std::vector<int64_t>> collectors;  // On a camera or not
    for(const auto& [id, n] : all.nodes)
        if(n.name == "PipelineEventAggregation") collectors[n.deviceNode].push_back(id);
    REQUIRE((collectors[true].size() == 1 && collectors[false].size() == 1));
    std::map<int64_t, int64_t> got, expected;
    for(const auto& c : all.connections)
        if(c.node1Output == "pipelineEventOutput") CHECK(got.emplace(c.node1Id, c.node2Id).second);
    for(const auto& [id, n] : user.nodes) expected[id] = collectors[n.deviceNode][0];
    for(const auto& [id, collector] : expected) CHECK(got.at(id) == collector);
    // What the user made: two nodes, and two streams, each with two nodes and two links
    CHECK((user.nodes.size() == 2 + 2 * 2 && user.connections.size() == 2 * 2));

    const auto schema = rig.cameras[0]->schema();
    int requests = 0;
    for(const auto& c : schema.connections) {
        if(c.node2Id != collectors[true][0] || c.node2Input != "request") continue;
        const auto request = rig.cameras[0]->receiveMessage(streamOf(schema.nodes.at(c.node1Id)));  // The log asks for a state
        requests += std::dynamic_pointer_cast<dai::PipelineEventAggregationConfig>(request) != nullptr;
    }
    CHECK(requests > 0);
}
