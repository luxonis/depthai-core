#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstring>

#include "depthai/depthai.hpp"

namespace {
std::shared_ptr<dai::ImgFrame> frame(dai::ImgFrame::Type type, const dai::ImgTransformation& transform, const std::vector<uint8_t>& data) {
    auto result = std::make_shared<dai::ImgFrame>();
    const auto [width, height] = transform.getSize();
    result->setType(type);
    result->setSize(width, height);
    result->setData(data);
    result->setTransformation(transform);
    return result;
}

std::vector<uint8_t> depthBytes(const std::vector<uint16_t>& pixels) {
    std::vector<uint8_t> bytes(pixels.size() * sizeof(uint16_t));
    std::memcpy(bytes.data(), pixels.data(), bytes.size());
    return bytes;
}

uint16_t depthAt(const dai::ImgFrame& image, size_t index) {
    uint16_t value;
    std::memcpy(&value, image.getData().data() + index * sizeof(uint16_t), sizeof(value));
    return value;
}
}  // namespace

TEST_CASE("Align MessageGroup preserves registered colors, depth and metadata", "[align][group]") {
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(9, 9, k, dai::CameraModel::Perspective, {}, extrinsics);
    auto target = source;
    const bool downscale = GENERATE(false, true);
    if(downscale) target.addScale(1 / 3.0f, 1 / 3.0f);

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->inputAlignTo.setWaitForMessage(true);
    align->setInterpolation(dai::Interpolation::BICUBIC);
    align->initialConfig->staticDepthPlane = 42;
    auto input = align->input.createInputQueue();
    auto reference = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto passthrough = align->passthroughInput.createOutputQueue();

    std::vector<uint16_t> depths(81, 0);
    std::vector<uint8_t> gray(81, 0);
    std::vector<uint8_t> planar(81 * 3, 0);
    depths[4 * 9 + 3] = 2000;
    depths[4 * 9 + 4] = 1000;
    gray[4 * 9 + 3] = 50;
    gray[4 * 9 + 4] = 200;
    for(size_t plane = 0; plane < 3; ++plane) {
        planar[plane * 81 + 4 * 9 + 3] = 10 + plane;
        planar[plane * 81 + 4 * 9 + 4] = 100 + plane;
    }
    auto group = std::make_shared<dai::MessageGroup>();
    group->setSequenceNum(123);
    group->setTimestamp(std::chrono::steady_clock::now());
    group->setTimestampSource(dai::SyncProperties::TimestampSource::HOST);
    group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths)));
    group->add("gray", frame(dai::ImgFrame::Type::GRAY8, source, gray));
    group->add("rgb", frame(dai::ImgFrame::Type::RGB888p, source, planar));
    const auto [width, height] = target.getSize();
    auto targetFrame = frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(width * height));

    pipeline.start();
    reference->send(targetFrame);
    input->send(group);
    bool timedOut = false;
    auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(aligned != nullptr);
    CHECK(aligned->getSequenceNum() == 123);
    CHECK(aligned->getTimestamp() == group->getTimestamp());
    CHECK(aligned->getTimestampSource() == group->getTimestampSource());
    CHECK(aligned->getMessageNames() == group->getMessageNames());
    auto depth = aligned->get<dai::ImgFrame>("depth");
    auto color = aligned->get<dai::ImgFrame>("gray");
    auto rgb = aligned->get<dai::ImgFrame>("rgb");
    REQUIRE(depth != nullptr);
    REQUIRE(color != nullptr);
    REQUIRE(rgb != nullptr);
    CHECK(depth->getWidth() == width);
    CHECK(depth->getHeight() == height);
    CHECK(depth->transformation.isEqualTransformation(target));
    const size_t pixel = downscale ? width + 1 : 4 * width + 4;
    CHECK(depthAt(*depth, pixel) == 1000);
    CHECK(color->getData()[pixel] == 200);
    for(size_t plane = 0; plane < 3; ++plane) CHECK(rgb->getData()[plane * width * height + pixel] == 100 + plane);
    CHECK(depthAt(*depth, 0) == 0);
    CHECK(color->getData()[0] == 0);
    CHECK(passthrough->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut) == group);
    REQUIRE_FALSE(timedOut);

    align->inputAlignTo.send(frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(81)));
    input->send(frame(dai::ImgFrame::Type::GRAY8, source, gray));
    auto single = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(single != nullptr);
    CHECK(std::equal(single->getData().begin(), single->getData().end(), gray.begin(), gray.end()));
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align on host catches up with input frames queued before the first inputAlignTo frame", "[align]") {
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation transform(8, 8, k, dai::CameraModel::Perspective, {}, extrinsics);

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    auto input = align->input.createInputQueue();
    auto reference = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    pipeline.start();

    constexpr int early = 3, paired = 5;
    const auto sendDepth = [&](int sequenceNum) {
        auto depth = frame(dai::ImgFrame::Type::RAW16, transform, depthBytes(std::vector<uint16_t>(64, 1000)));
        depth->setSequenceNum(sequenceNum);
        input->send(depth);
    };
    for(int i = 0; i < early; ++i) sendDepth(i);
    for(int i = early; i < early + paired; ++i) {
        reference->send(frame(dai::ImgFrame::Type::GRAY8, transform, std::vector<uint8_t>(64)));
        sendDepth(i);
    }

    int64_t last = -1;
    while(last < early + paired - 1) {
        bool timedOut = false;
        auto aligned = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        if(timedOut) break;
        last = aligned->getSequenceNum();
    }
    pipeline.stop();
    pipeline.wait();
    CHECK(last == early + paired - 1);
}
