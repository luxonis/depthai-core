#include <catch2/catch_all.hpp>

// Include depthai library
#include <depthai/depthai.hpp>

// internal nodes
#include <depthai/pipeline/node/internal/XLinkIn.hpp>
#include <depthai/pipeline/node/internal/XLinkOut.hpp>

TEST_CASE("Pipeline link and remove") {
    dai::Pipeline p;
    auto x_in = p.create<dai::node::internal::XLinkIn>();
    auto x_out = p.create<dai::node::internal::XLinkOut>();
    x_in->out.link(x_out->input);
    REQUIRE(x_out->input.isConnected());
    p.remove(x_in);
    REQUIRE_FALSE(x_out->input.isConnected());
    REQUIRE_FALSE(x_in->out.isConnected());
}

TEST_CASE("Pipeline node creation, link, unlink and removal") {
    dai::Pipeline p;
    auto cam = p.create<dai::node::ImageManip>();
    auto xlink = p.create<dai::node::internal::XLinkOut>();

    REQUIRE(p.getConnections().size() == 0);
    REQUIRE(p.getAllNodes().size() == 2);

    cam->out.link(xlink->input);

    REQUIRE(cam->out.isConnected());
    REQUIRE(p.getConnections().size() == 1);

    p.remove(xlink);

    REQUIRE(p.getConnections().size() == 0);
    REQUIRE(p.getAllNodes().size() == 1);
    REQUIRE_FALSE(cam->out.isConnected());
    REQUIRE_FALSE(xlink->input.isConnected());

    p.remove(cam);

    REQUIRE(p.getConnections().size() == 0);
    REQUIRE(p.getAllNodes().size() == 0);
}

TEST_CASE("Removing a node after a linked port is renamed") {
    dai::Pipeline p(false);
    auto source = p.create<dai::node::ImageManip>();
    auto sink = p.create<dai::node::ImageManip>();
    source->out.link(sink->inputImage);
    REQUIRE(p.getConnections().size() == 1);

    SECTION("Remove the source after renaming its output") {
        source->out.setName("renamed");
        p.remove(source);
    }
    SECTION("Remove the sink after regrouping its input") {
        sink->inputImage.setGroup("regrouped");
        p.remove(sink);
    }

    REQUIRE(p.getAllNodes().size() == 1);
    REQUIRE(p.getConnections().empty());
    REQUIRE_FALSE(source->out.isConnected());
    REQUIRE_FALSE(sink->inputImage.isConnected());
}

TEST_CASE("Removing a consumer preserves the other links and the output queue") {
    dai::Pipeline p;
    auto source = p.create<dai::node::ImageManip>();
    auto first = p.create<dai::node::internal::XLinkOut>();
    auto second = p.create<dai::node::internal::XLinkOut>();
    source->out.link(first->input);
    source->out.link(second->input);
    auto queue = source->out.createOutputQueue();

    p.remove(first);
    REQUIRE_FALSE(first->input.isConnected());
    REQUIRE(second->input.isConnected());
    REQUIRE(source->out.getConnections().size() == 1);
    p.remove(second);
    REQUIRE(source->out.getConnections().empty());
    REQUIRE(source->out.isConnected());
    const auto queues = source->out.getQueueConnections();
    REQUIRE(queues.size() == 1);
    REQUIRE(queues.front().queue == queue);
}
