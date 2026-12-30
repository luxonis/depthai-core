#pragma once
#include "../../../helpers/fake_helpers.hpp"
#include "depthai/properties/internal/XLinkInProperties.hpp"
#include "depthai/properties/internal/XLinkOutProperties.hpp"
using Catch::Matchers::ContainsSubstring;
using dai::node::Script;

struct Rig {  // The cameras end last: the pipeline closes its devices before
    std::vector<std::unique_ptr<FakeCamera>> cameras;
    dai::Pipeline p{false};
    std::vector<std::shared_ptr<dai::Device>> devices;
    explicit Rig(int count, XLinkPlatform_t platform = X_LINK_RVC4) {
        std::vector<std::future<std::shared_ptr<dai::Device>>> opened;  // At the same time: each needs 50 ms
        for(int i = 0; i < count; ++i) {
            cameras.push_back(std::make_unique<FakeCamera>(platform));
            opened.push_back(std::async(std::launch::async, [camera = cameras.back().get()] { return std::make_shared<dai::Device>(camera->info()); }));
        }
        for(auto& device : opened) devices.push_back(p.addDevice(device.get()));
    }
    FakeCamera& add(XLinkPlatform_t platform = X_LINK_RVC4) {
        cameras.push_back(std::make_unique<FakeCamera>(platform));
        devices.push_back(p.addDevice(std::make_shared<dai::Device>(cameras.back()->info())));
        return *cameras.back();
    }
    std::shared_ptr<Script> script(int device) {
        const auto node = p.create<Script>(devices.at(static_cast<size_t>(device)));
        node->setScript("script of node " + std::to_string(node->id));
        return node;
    }
};
namespace {
struct HostNode : dai::node::CustomThreadedNode<HostNode> {
    InputMap inputs{*this, {"", DEFAULT_GROUP, true, 100}};
    OutputMap outputs{*this, {""}};
    void run() override {}
};
}  // namespace

inline std::string streamOf(const dai::NodeObjInfo& node) {  // Empty: the node is not a stream
    dai::internal::XLinkOutProperties out;
    dai::internal::XLinkInProperties in;
    if(node.name == "XLinkOut") dai::utility::deserialize(node.properties, out);
    if(node.name == "XLinkIn") dai::utility::deserialize(node.properties, in);
    return out.streamName + in.streamName;
}
