#include "../../../helpers/fake_helpers.hpp"

namespace {
struct Plain : dai::node::CustomThreadedNode<Plain> {
    void run() override {}
};
}  // namespace

TEST_CASE("one pipeline with a text for DEPTHAI_PIPELINE_DEBUGGING", "[.]") {
    HostPipeline p;
    p.create<Plain>();
    const auto before = p.getAllNodes().size();
    p.build();
    CHECK((p.getAllNodes().size() > before) == (mode() == "on"));
}
TEST_CASE("1, true, t and on switch the pipeline debugging on, in small and large letters, and each other text leaves it off") {
    std::vector<std::string> environments;
    for(const std::string on : {"1", "true", "T", "oN"}) environments.push_back("LAW_MODE=on DEPTHAI_PIPELINE_DEBUGGING=" + on);
    for(const std::string off : {"0", "off", "yes", "2", "'true '", ""}) environments.push_back("LAW_MODE=off DEPTHAI_PIPELINE_DEBUGGING=" + off);
    inNewProcesses({{"one pipeline with a text for DEPTHAI_PIPELINE_DEBUGGING", environments}});
}

TEST_CASE("the list of the permitted cameras can have blanks around the ids and empty parts") {
    std::array<FakeCamera, 3> cameras;
    for(auto& c : cameras) c.visible = true;
    for(const auto* name : {"DEPTHAI_DEVICE_NAME_LIST", "DEPTHAI_DEVICE_MXID_LIST", "DEPTHAI_PLATFORM", "DEPTHAI_PROTOCOL"}) unsetenv(name);
    setenv("DEPTHAI_DEVICE_ID_LIST", (" \t" + cameras[0].id + " ,, " + cameras[2].id + "\n,").c_str(), 1);
    const std::set<std::string> permitted{cameras[0].id, cameras[2].id};
    CHECK(soon([&] {
        std::set<std::string> found;
        for(const auto& d : dai::DeviceBase::getAllConnectedDevices()) found.insert(d.getDeviceId());
        CHECK(found.count(cameras[1].id) == 0);
        return found == permitted;
    }));
}
