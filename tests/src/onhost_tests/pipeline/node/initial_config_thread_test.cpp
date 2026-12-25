#include <catch2/catch_all.hpp>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/utility/ImageManipImpl.hpp"

template <typename NodeType>
class GetPropertiesProbe : public NodeType {
   public:
    static std::shared_ptr<GetPropertiesProbe> create() {
        auto node = std::shared_ptr<GetPropertiesProbe>(new GetPropertiesProbe());
        node->buildInternal();
        return node;
    }

    typename NodeType::Properties& getProperties() override {
        {
            std::lock_guard<std::mutex> lock(callersMutex);
            callers.push_back(std::this_thread::get_id());
        }
        return NodeType::getProperties();
    }

    std::vector<std::thread::id> getCallers() {
        std::lock_guard<std::mutex> lock(callersMutex);
        return callers;
    }

   private:
    std::mutex callersMutex;
    std::vector<std::thread::id> callers;
};

template <typename NodeType>
void checkPropertiesOnlyFromCallerThread() {
    dai::Pipeline pipeline(false);
    auto node = GetPropertiesProbe<NodeType>::create();
    pipeline.add(node);
    node->setRunOnHost(true);
    REQUIRE(node->runOnHost());

    pipeline.start();
    pipeline.getPipelineSchema();
    pipeline.stop();
    pipeline.wait();

    const auto callers = node->getCallers();
    CAPTURE(NodeType::NAME);
    REQUIRE_FALSE(callers.empty());
    for(const auto& caller : callers) {
        CHECK(caller == std::this_thread::get_id());
    }
}

TEST_CASE("Host nodes read their initial config without getProperties() on the node thread", "[onhost]") {
    checkPropertiesOnlyFromCallerThread<dai::node::AprilTag>();
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    checkPropertiesOnlyFromCallerThread<dai::node::ImageFilters>();
    checkPropertiesOnlyFromCallerThread<dai::node::ToFDepthConfidenceFilter>();
#endif
}

struct WarpPropertiesProbe : dai::impl::WarpH {
    static inline const dai::ImageManipProperties* received = nullptr;

    void init(const dai::ImageManipProperties& props) override {
        received = &props;
    }
};

TEST_CASE("ImageManip operations make no copy of the node properties", "[onhost]") {
    using namespace dai::impl;
    const dai::ImageManipProperties properties;
    const auto owners = properties.initialConfig.data.use_count();
    const ImageManipOperations<_ImageManipMemory, ColorChangeH, WarpPropertiesProbe> manip(properties);
    CHECK(WarpPropertiesProbe::received == &properties);
    CHECK(properties.initialConfig.data.use_count() == owners);
}

#ifdef DEPTHAI_HAVE_BETA
TEST_CASE("Beta parsers read their initial config without getProperties() on the node thread", "[onhost][beta]") {
    checkPropertiesOnlyFromCallerThread<dai::beta::node::ClassificationSequenceParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::FastSAMParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::HRNetParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::MapOutputParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::MLSDParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::MPPalmDetectionParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::PPTextDetectionParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::RFDETRParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::SCRFDParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::SuperAnimalParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::XFeatMonoParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::XFeatStereoParser>();
    checkPropertiesOnlyFromCallerThread<dai::beta::node::YuNetParser>();
}
#endif
