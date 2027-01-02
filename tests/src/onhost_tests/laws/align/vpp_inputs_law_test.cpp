#include "../../../helpers/law_test.hpp"

TEST_CASE("Vpp needs exactly one of depth and disparity, or a finished group, and Sync waits only for the linked inputs") {
    const bool depth = GENERATE(false, true), disparity = GENERATE(false, true), confidence = GENERATE(false, true), group = GENERATE(false, true);
    CAPTURE(depth, disparity, confidence, group);
    auto source = dai::node::ImageManip::create();
    auto sync = dai::node::Sync::create();
    auto vpp = dai::node::Vpp::create();
    const std::map<std::string, bool> linked{{"left", true}, {"right", true}, {"depth", depth}, {"disparity", disparity}, {"confidence", confidence}};
    const std::map<std::string, dai::Node::Input*> inputs{
        {"left", &vpp->left}, {"right", &vpp->right}, {"depth", &vpp->depth}, {"disparity", &vpp->disparity}, {"confidence", &vpp->confidence}};
    for(const auto& [name, input] : inputs) {
        if(linked.at(name)) source->out.link(*input);
    }
    if(group) sync->out.link(vpp->syncedInputs);
    const auto build = [&] {
        vpp->buildStage1();
        vpp->postBuildStage();
    };
    for(int start = 0; start < 2; ++start) {
        if(depth && disparity)
            CHECK_THROWS_AS(build(), std::invalid_argument);
        else if(!depth && !disparity && !group)
            CHECK_THROWS_AS(build(), std::invalid_argument);
        else
            CHECK_NOTHROW(build());
        for(const auto& [name, input] : inputs) {
            CAPTURE(name);
            if(depth != disparity) CHECK(vpp->sync->inputs.has(name) == linked.at(name));
            CHECK((input->isConnected() == linked.at(name) && input->getName() == name));
        }
    }
    if(depth != disparity && !confidence) {
        source->out.link(vpp->confidence);
        build();
        CHECK((vpp->sync->inputs.has("confidence") && vpp->confidence.isConnected()));
        source->out.link(depth ? vpp->disparity : vpp->depth);
        CHECK_THROWS_AS(build(), std::invalid_argument);
    }
    if(group) {
        sync->out.unlink(vpp->syncedInputs);
        if(!depth && !disparity) CHECK_THROWS_AS(build(), std::invalid_argument);
    }
}
