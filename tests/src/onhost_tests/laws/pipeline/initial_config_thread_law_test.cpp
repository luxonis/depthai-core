#include "../../../helpers/law_test.hpp"

namespace {
struct Calls {
    std::mutex mutex;
    std::set<std::thread::id> threads;
};
template <class T>  // Not "Node": MSVC takes the base class dai::Node for it
struct Probe : T, Calls {
    typename T::Properties& getProperties() override {
        std::lock_guard<std::mutex> lock(mutex);
        threads.insert(std::this_thread::get_id());
        return T::getProperties();
    }
};
struct Nodes {
    dai::Pipeline p{false};
    std::map<std::string, std::shared_ptr<Calls>> calls;
    template <class... Node>
    void add() {
        (addOne<Node>(), ...);
    }
    template <class Node>
    void addOne() {
        const auto node = std::make_shared<Probe<Node>>();
        p.add(node);
        node->setRunOnHost(true);
        if constexpr(std::is_same_v<Node, dai::node::ImgDetectionsFilter>) node->inputs["in"].createInputQueue();  // Does not start without an input
        calls[Node::NAME] = node;
    }
};
}  // namespace

// getProperties() writes the properties: a call on the thread of the node is a data race with Pipeline::start()
TEST_CASE("a node on the host does not call getProperties() on its own thread before its first message") {
    using namespace dai::node;
    Nodes nodes;
    nodes.add<Align,
              AprilTag,
              DetectionParser,
              ImageAlign,
              ImageFilters,
              ImageManip,
              ImgDetectionsFilter,
              PointCloud,
              SegmentationParser,
              SpatialLocationCalculator,
              ToFDepthConfidenceFilter>();
#ifdef DEPTHAI_HAVE_BETA
    using namespace dai::beta::node;
    nodes.add<ClassificationSequenceParser,
              FastSAMParser,
              HRNetParser,
              MapOutputParser,
              MLSDParser,
              MPPalmDetectionParser,
              PPTextDetectionParser,
              RFDETRParser,
              SCRFDParser,
              SuperAnimalParser,
              XFeatMonoParser,
              XFeatStereoParser,
              YuNetParser>();
#endif
    nodes.p.start();
    nodes.p.getPipelineSchema();
    nodes.p.stop();
    nodes.p.wait();
    CHECK(nodes.calls.size() >= 11);
    for(const auto& [name, calls] : nodes.calls) {
        CAPTURE(name);
        CHECK(calls->threads == std::set<std::thread::id>{std::this_thread::get_id()});
    }
}
