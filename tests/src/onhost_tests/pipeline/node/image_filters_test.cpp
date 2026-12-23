#include <catch2/catch_all.hpp>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

std::shared_ptr<dai::ImgFrame> depthFrame(unsigned width, unsigned height) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::RAW16);
    frame->setSize(width, height);
    frame->setStride(width * 2);
    std::vector<std::uint8_t> data(static_cast<size_t>(width) * height * 2);
    for(size_t i = 0; i < data.size(); i += 2) data[i + 1] = static_cast<std::uint8_t>(16 + i % 7);
    frame->setData(data);
    return frame;
}

}  // namespace

TEST_CASE("ImageFilters temporal filter takes a frame larger than the first one", "[ImageFilters]") {
    dai::Pipeline pipeline(false);
    auto filters = pipeline.create<dai::node::ImageFilters>();
    filters->setRunOnHost(true);
    dai::filters::params::TemporalFilter temporal;
    temporal.enable = true;
    filters->initialConfig->insertFilter(temporal);
    auto in = filters->input.createInputQueue();
    auto out = filters->output.createOutputQueue();
    pipeline.start();
    in->send(depthFrame(8, 8));
    REQUIRE(out->get<dai::ImgFrame>()->getWidth() == 8);
    in->send(depthFrame(64, 64));
    REQUIRE(out->get<dai::ImgFrame>()->getWidth() == 64);
    pipeline.stop();
}
