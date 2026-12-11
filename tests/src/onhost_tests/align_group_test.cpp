#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>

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
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, extrinsics);
    auto target = source;
    const bool downscale = GENERATE(false, true);
    if(downscale) target.addScale(0.5f, 0.5f);

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::BICUBIC);
    align->initialConfig->staticDepthPlane = 42;
    auto input = align->input.createInputQueue();
    auto reference = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto passthrough = align->passthroughInput.createOutputQueue();

    std::vector<uint16_t> depths(64, 0);
    std::vector<uint8_t> gray(64, 0);
    std::vector<uint8_t> planar(64 * 3, 0);
    // Distinct depth and color values exercise the shared remaps when scaling.
    depths[4 * 8 + 3] = 2000;
    depths[4 * 8 + 4] = 1000;
    gray[4 * 8 + 3] = 50;
    gray[4 * 8 + 4] = 200;
    for(size_t plane = 0; plane < 3; ++plane) {
        planar[plane * 64 + 4 * 8 + 3] = 10 + plane;
        planar[plane * 64 + 4 * 8 + 4] = 100 + plane;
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
    const size_t pixel = downscale ? 2 * width + 2 : 4 * width + 4;
    CHECK(depthAt(*depth, pixel) == 1000);
    CHECK(color->getData()[pixel] == 200);
    for(size_t plane = 0; plane < 3; ++plane) CHECK(rgb->getData()[plane * width * height + pixel] == 100 + plane);
    CHECK(depthAt(*depth, 0) == 0);
    CHECK(color->getData()[0] == 0);
    CHECK(passthrough->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut) == group);
    REQUIRE_FALSE(timedOut);

    // A single frame following a group must use the same rectification state.
    reference->send(frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(64)));
    input->send(frame(dai::ImgFrame::Type::GRAY8, source, gray));
    auto single = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(single != nullptr);
    CHECK(std::equal(single->getData().begin(), single->getData().end(), gray.begin(), gray.end()));
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align MessageGroup rejects coloring calibration mismatches", "[align][group]") {
    const bool changeIntrinsics = GENERATE(false, true);
    CAPTURE(changeIntrinsics);
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, extrinsics);
    auto colorK = k;
    auto colorExtrinsics = extrinsics;
    if(changeIntrinsics) {
        colorK[0][0] += 1;
    } else {
        colorExtrinsics.translation.x += 1;
    }
    const dai::ImgTransformation coloring(8, 8, colorK, dai::CameraModel::Perspective, {}, colorExtrinsics);
    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    auto input = align->input.createInputQueue();
    auto reference = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto group = std::make_shared<dai::MessageGroup>();
    group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(std::vector<uint16_t>(64, 1000))));
    group->add("color", frame(dai::ImgFrame::Type::GRAY8, coloring, std::vector<uint8_t>(64, 100)));
    pipeline.start();
    reference->send(frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(64)));
    input->send(group);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(align->isRunning() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const bool rejected = !align->isRunning();
    pipeline.stop();
    pipeline.wait();
    REQUIRE(rejected);
    CHECK(output->getSize() == 0);
}

TEST_CASE("Grouped depth matches standalone depth and shifts coloring with it", "[align][group]") {
    const float baseline = GENERATE(-100.0f, 0.0f, 100.0f);
    const uint16_t staticDepth = GENERATE(0, 1000);
    CAPTURE(baseline, staticDepth);
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
    const dai::ImgTransformation target(8, 8, k, dai::CameraModel::Perspective, {}, targetExtrinsics);
    std::vector<uint16_t> depths(64);
    std::vector<uint8_t> colors(64);
    for(size_t i = 0; i < depths.size(); ++i) {
        depths[i] = i % 3 == 0 ? 0 : (i % 2 == 0 ? 1000 : 2000);
        colors[i] = depths[i] / 100;
    }
    auto depth = frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths));
    auto color = frame(dai::ImgFrame::Type::GRAY8, source, colors);
    auto reference = frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(64));
    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    align->initialConfig->staticDepthPlane = staticDepth;
    auto input = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    pipeline.start();
    targetQueue->send(reference);
    input->send(depth);
    bool timedOut = false;
    auto standalone = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(standalone != nullptr);
    for(bool withColor : {false, true}) {
        CAPTURE(withColor);
        auto group = std::make_shared<dai::MessageGroup>();
        group->add("depth", depth);
        if(withColor) group->add("color", color);
        targetQueue->send(reference);
        input->send(group);
        auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        auto groupedDepth = aligned->get<dai::ImgFrame>("depth");
        REQUIRE(groupedDepth != nullptr);
        CHECK(std::equal(groupedDepth->getData().begin(), groupedDepth->getData().end(), standalone->getData().begin(), standalone->getData().end()));
        CHECK(groupedDepth->transformation.isEqualTransformation(standalone->transformation));
        if(withColor) {
            auto groupedColor = aligned->get<dai::ImgFrame>("color");
            REQUIRE(groupedColor != nullptr);
            for(size_t i = 0; i < groupedColor->getData().size(); ++i) CHECK(groupedColor->getData()[i] == depthAt(*groupedDepth, i) / 100);
        }
    }
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align MessageGroup aligns crops and resizes of the depth sensor", "[align][group]") {
    const float baseline = GENERATE(0.0f, 100.0f);
    const uint16_t staticDepth = GENERATE(0, 1000);
    const auto type = GENERATE(dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::RGB888p);
    CAPTURE(baseline, staticDepth, static_cast<int>(type));
    constexpr size_t size = 16;
    const size_t planes = type == dai::ImgFrame::Type::RGB888p ? 3 : 1;
    const std::array<std::array<float, 3>, 3> k = {{{16, 0, 8}, {0, 16, 8}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(size, size, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
    const dai::ImgTransformation target(size, size, k, dai::CameraModel::Perspective, {}, targetExtrinsics);

    struct Crop {
        std::string name;
        size_t x, y, width, height;
    };
    const std::vector<Crop> crops = {{"left", 0, 2, 8, 10}, {"right", 6, 4, 10, 8}};

    std::vector<uint16_t> depths(size * size);
    std::vector<uint8_t> full(size * size * planes);
    for(size_t i = 0; i < depths.size(); ++i) {
        depths[i] = i % 5 == 0 ? 0 : (i % 2 == 0 ? 800 : 1600);
        for(size_t plane = 0; plane < planes; ++plane) full[plane * size * size + i] = static_cast<uint8_t>(1 + (i * 7 + plane * 31) % 250);
    }
    const auto cropOf = [&](const Crop& crop) {
        std::vector<uint8_t> data(crop.width * crop.height * planes);
        for(size_t plane = 0; plane < planes; ++plane) {
            for(size_t y = 0; y < crop.height; ++y) {
                for(size_t x = 0; x < crop.width; ++x) {
                    data[plane * crop.width * crop.height + y * crop.width + x] = full[plane * size * size + (crop.y + y) * size + crop.x + x];
                }
            }
        }
        auto transform = source;
        transform.addCrop(static_cast<int>(crop.x), static_cast<int>(crop.y), static_cast<int>(crop.width), static_cast<int>(crop.height));
        return frame(type, transform, data);
    };
    const auto maskedBy = [&](const Crop& crop) {
        auto data = full;
        for(size_t plane = 0; plane < planes; ++plane) {
            for(size_t y = 0; y < size; ++y) {
                for(size_t x = 0; x < size; ++x) {
                    const bool inside = x >= crop.x && x < crop.x + crop.width && y >= crop.y && y < crop.y + crop.height;
                    if(!inside) data[plane * size * size + y * size + x] = 0;
                }
            }
        }
        return frame(type, source, data);
    };

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    align->initialConfig->staticDepthPlane = staticDepth;
    auto input = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto reference = frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(size * size));
    auto depth = frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths));

    auto expectedGroup = std::make_shared<dai::MessageGroup>();
    expectedGroup->add("depth", depth);
    for(const auto& crop : crops) expectedGroup->add(crop.name, maskedBy(crop));
    auto cropGroup = std::make_shared<dai::MessageGroup>();
    cropGroup->add("depth", depth);
    cropGroup->add("full", frame(type, source, full));
    for(const auto& crop : crops) cropGroup->add(crop.name, cropOf(crop));

    pipeline.start();
    bool timedOut = false;
    targetQueue->send(reference);
    input->send(expectedGroup);
    auto expected = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(expected != nullptr);

    // The second round takes the maps of the crops from the cache.
    for(int round = 0; round < 2; ++round) {
        CAPTURE(round);
        targetQueue->send(reference);
        input->send(cropGroup);
        auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        CHECK(aligned->get<dai::ImgFrame>("depth")->getData().size() == expected->get<dai::ImgFrame>("depth")->getData().size());
        size_t covered = 0;
        for(const auto& crop : crops) {
            CAPTURE(crop.name);
            auto alignedCrop = aligned->get<dai::ImgFrame>(crop.name);
            auto expectedCrop = expected->get<dai::ImgFrame>(crop.name);
            REQUIRE(alignedCrop != nullptr);
            const size_t width = alignedCrop->getWidth();
            const size_t height = alignedCrop->getHeight();
            const auto targetK = target.getIntrinsicMatrix();
            const auto cropK = alignedCrop->transformation.getIntrinsicMatrix();
            const auto left = static_cast<size_t>(std::lround(targetK[0][2] - cropK[0][2]));
            const auto top = static_cast<size_t>(std::lround(targetK[1][2] - cropK[1][2]));
            CAPTURE(left, top, width, height);
            REQUIRE(left + width <= size);
            REQUIRE(top + height <= size);
            CHECK(width < size);
            CHECK(height < size);
            CHECK(alignedCrop->transformation.getSize() == std::pair<size_t, size_t>(width, height));
            CHECK(alignedCrop->transformation.getExtrinsics().isEqualExtrinsics(target.getExtrinsics()));
            if(baseline == 0.0f) {
                CHECK(left == crop.x);
                CHECK(top == crop.y);
                CHECK(width == crop.width);
                CHECK(height == crop.height);
            }
            const auto alignedData = alignedCrop->getData();
            const auto expectedData = expectedCrop->getData();
            REQUIRE(alignedData.size() == width * height * planes);
            bool sameAsFullFrame = true;
            for(size_t plane = 0; plane < planes; ++plane) {
                for(size_t y = 0; y < height; ++y) {
                    for(size_t x = 0; x < width; ++x) {
                        sameAsFullFrame &=
                            alignedData[plane * width * height + y * width + x] == expectedData[plane * size * size + (top + y) * size + left + x];
                    }
                }
            }
            CHECK(sameAsFullFrame);
            covered += std::count_if(alignedData.begin(), alignedData.end(), [](uint8_t value) { return value != 0; });
        }
        CHECK(covered > 0);
    }
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align MessageGroup aligns a resized view of the depth sensor", "[align][group]") {
    constexpr size_t size = 16;
    const std::array<std::array<float, 3>, 3> k = {{{16, 0, 8}, {0, 16, 8}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(size, size, k, dai::CameraModel::Perspective, {}, extrinsics);
    auto doubled = source;
    doubled.addScale(2.0f, 2.0f);
    REQUIRE(doubled.getSize() == std::pair<size_t, size_t>(2 * size, 2 * size));

    std::vector<uint8_t> pixels(2 * size * 2 * size);
    for(size_t i = 0; i < pixels.size(); ++i) pixels[i] = static_cast<uint8_t>(1 + (i * 13) % 250);

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    auto input = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto group = std::make_shared<dai::MessageGroup>();
    group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(std::vector<uint16_t>(size * size, 1000))));
    group->add("doubled", frame(dai::ImgFrame::Type::GRAY8, doubled, pixels));
    pipeline.start();
    targetQueue->send(frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(size * size)));
    input->send(group);
    bool timedOut = false;
    auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(aligned != nullptr);
    auto resized = aligned->get<dai::ImgFrame>("doubled");
    REQUIRE(resized != nullptr);
    REQUIRE(resized->getWidth() == size);
    REQUIRE(resized->getHeight() == size);
    for(size_t y = 0; y < size; ++y) {
        for(size_t x = 0; x < size; ++x) {
            CAPTURE(x, y);
            CHECK(resized->getData()[y * size + x] == pixels[2 * y * 2 * size + 2 * x]);
        }
    }
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align MessageGroup with depth_guide outputs only the coloring frames", "[align][group]") {
    const float baseline = GENERATE(0.0f, 100.0f);
    CAPTURE(baseline);
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
    const dai::ImgTransformation target(8, 8, k, dai::CameraModel::Perspective, {}, targetExtrinsics);
    std::vector<uint16_t> depths(64);
    std::vector<uint8_t> colors(64);
    for(size_t i = 0; i < depths.size(); ++i) {
        depths[i] = i % 3 == 0 ? 0 : (i % 2 == 0 ? 1000 : 2000);
        colors[i] = static_cast<uint8_t>(1 + i);
    }
    auto depth = frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths));
    auto color = frame(dai::ImgFrame::Type::GRAY8, source, colors);
    auto reference = frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(64));

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    auto input = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    pipeline.start();

    const auto alignedWith = [&](const std::string& depthName) {
        auto group = std::make_shared<dai::MessageGroup>();
        group->add(depthName, depth);
        group->add("color", color);
        targetQueue->send(reference);
        input->send(group);
        bool timedOut = false;
        auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        return aligned;
    };
    const auto withDepth = alignedWith("depth");
    const auto withGuide = alignedWith("depth_guide");
    pipeline.stop();
    pipeline.wait();

    CHECK(withDepth->getMessageNames() == std::vector<std::string>{"color", "depth"});
    CHECK(withGuide->getMessageNames() == std::vector<std::string>{"color"});
    const auto expectedColor = withDepth->get<dai::ImgFrame>("color")->getData();
    const auto guidedColor = withGuide->get<dai::ImgFrame>("color")->getData();
    CHECK(std::equal(guidedColor.begin(), guidedColor.end(), expectedColor.begin(), expectedColor.end()));
    CHECK(std::any_of(guidedColor.begin(), guidedColor.end(), [](uint8_t value) { return value != 0; }));
}

TEST_CASE("Align MessageGroup rejects a group with depth and depth_guide", "[align][group]") {
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, extrinsics);
    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    auto input = align->input.createInputQueue();
    auto reference = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto group = std::make_shared<dai::MessageGroup>();
    group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(std::vector<uint16_t>(64, 1000))));
    group->add("depth_guide", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(std::vector<uint16_t>(64, 1000))));
    group->add("color", frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(64, 100)));
    pipeline.start();
    reference->send(frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(64)));
    input->send(group);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(align->isRunning() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const bool rejected = !align->isRunning();
    pipeline.stop();
    pipeline.wait();
    REQUIRE(rejected);
    CHECK(output->getSize() == 0);
}
