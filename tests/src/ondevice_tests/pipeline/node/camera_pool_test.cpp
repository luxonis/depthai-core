#include <catch2/catch_all.hpp>
#include <chrono>
#include <optional>
#include <vector>

#include "camera_test_utils.hpp"
#include "depthai/depthai.hpp"

using Catch::Matchers::ContainsSubstring;

static nlohmann::json serializedCameraProperties(dai::Pipeline& p) {
    const auto serialized = p.serializeToJson(false);
    std::vector<nlohmann::json> properties;
    for(const auto& node : serialized["pipeline"]["nodes"]) {
        if(node[1]["name"] == "Camera") properties.push_back(node[1]["properties"]);
    }
    REQUIRE(properties.size() == 1);
    return properties.front();
}

TEST_CASE("Camera pool defaults follow the platform and reach the device", "[camera-hil]") {
    const auto count = GENERATE(std::optional<int>{}, std::optional<int>{3});
    CAPTURE(count.value_or(-1));

    dai::Pipeline p;
    const bool rvc2ng = p.getDefaultDevice()->getPlatform() == dai::Platform::RVC2NG;
    // RVC2NG sizes the capture pool by frame size, so its defaults reach the device unresolved; other platforms keep
    // three frames within 10 MiB
    const int expectedCount = count.value_or(rvc2ng ? -1 : 3);
    const int expectedBytes = rvc2ng ? -1 : 10 * 1024 * 1024;

    auto camera = p.create<dai::node::Camera>()->build();
    if(count) camera->setIspNumFramesPool(*count);
    REQUIRE(camera->getIspNumFramesPool() == expectedCount);
    REQUIRE(camera->getMaxSizePoolIsp() == expectedBytes);

    const auto properties = serializedCameraProperties(p);
    REQUIRE(properties["numFramesPoolIsp"] == expectedCount);
    REQUIRE(properties["maxSizePoolIsp"] == expectedBytes);
    REQUIRE(properties["numFramesPoolRaw"] == 3);
    REQUIRE(camera->getRawNumFramesPool() == 3);
    REQUIRE(properties["maxSizePoolRaw"] == 10 * 1024 * 1024);
    REQUIRE(camera->getMaxSizePoolRaw() == 10 * 1024 * 1024);

    auto queue = camera->requestOutput({320, 240}, dai::ImgFrame::Type::GRAY8)->createOutputQueue(1, false);
    p.start();
    camera_test::nextFrame(queue);
    REQUIRE(camera->getIspNumFramesPool() == expectedCount);
    REQUIRE(camera->getMaxSizePoolIsp() == expectedBytes);
}

TEST_CASE("Automatic pools deliver the full-resolution output, and its frame outlives the device", "[camera-hil]") {
    std::vector<camera_test::HeldFrame> held;
    {
        dai::Pipeline p;
        auto camera = p.create<dai::node::Camera>()->build();
        const auto size = camera_test::defaultFullResolution(camera_test::featuresOf(p, *camera));
        CAPTURE(size.first, size.second);
        auto queue = camera->requestFullResolutionOutput()->createOutputQueue(1, false);
        p.start();
        const auto frame = camera_test::nextFrame(queue);
        REQUIRE(frame->getWidth() == size.first);
        REQUIRE(frame->getHeight() == size.second);
        REQUIRE(frame->getData().size() >= static_cast<size_t>(size.first) * size.second);
        held.push_back(camera_test::hold(frame));
        p.stop();
        p.wait();
        camera_test::requireUnchanged(held);
    }
    camera_test::requireUnchanged(held);
}

TEST_CASE("An ISP byte limit below one frame is refused", "[.][isp-byte-limit]") {
    dai::Pipeline p;
    REQUIRE(p.getDefaultDevice()->getPlatform() == dai::Platform::RVC2NG);
    auto camera = p.create<dai::node::Camera>()->build();
    camera->setMaxSizePoolIsp(1);
    camera->requestFullResolutionOutput()->createOutputQueue(1, false);
    REQUIRE_THROWS_WITH(p.start(), ContainsSubstring("Camera frame exceeds the configured pool size limit"));
}

static void requireRawLimits(dai::Pipeline& p, int frames, int bytes) {
    const auto properties = serializedCameraProperties(p);
    REQUIRE(properties.at("numFramesPoolRaw") == frames);
    REQUIRE(properties.at("maxSizePoolRaw") == bytes);
}

TEST_CASE("Explicit RAW limits equal to the defaults survive linking and serialization", "[.][camera-raw]") {
    dai::Pipeline p;
    REQUIRE(p.getDefaultDevice()->getPlatform() == dai::Platform::RVC2NG);
    auto camera = p.create<dai::node::Camera>()->build();
    constexpr int RAW_POOL_BYTES = 10 * 1024 * 1024;
    SECTION("Bulk setters") {
        camera->setNumFramesPools(3, 3, 3)->setMaxSizePools(RAW_POOL_BYTES, RAW_POOL_BYTES, RAW_POOL_BYTES);
    }
    SECTION("Individual setters") {
        camera->setRawNumFramesPool(3)->setMaxSizePoolRaw(RAW_POOL_BYTES);
    }
    SECTION("Public properties") {
        const bool linkFirst = GENERATE(false, true);
        if(linkFirst) camera->raw.createOutputQueue(1, false);
        serializedCameraProperties(p);
        camera->properties.numFramesPoolRaw = 3;
        camera->properties.maxSizePoolRaw = RAW_POOL_BYTES;
    }
    if(!camera->raw.isConnected()) camera->raw.createOutputQueue(1, false);
    REQUIRE(camera->raw.isConnected());
    REQUIRE(camera->getRawNumFramesPool() == 3);
    REQUIRE(camera->getMaxSizePoolRaw() == RAW_POOL_BYTES);
    requireRawLimits(p, 3, RAW_POOL_BYTES);
}

TEST_CASE("Automatic RAW limits follow the remaining connections", "[.][camera-raw]") {
    dai::Pipeline p;
    REQUIRE(p.getDefaultDevice()->getPlatform() == dai::Platform::RVC2NG);
    auto camera = dai::node::Camera::create();
    p.add(camera);
    camera->build();
    camera->setSensorType(dai::CameraSensorType::MONO);
    REQUIRE(camera->getSensorType() == dai::CameraSensorType::MONO);

    auto consumer = p.create<dai::node::ImageManip>();
    camera->raw.link(consumer->inputImage);
    requireRawLimits(p, dai::CameraProperties::AUTO, dai::CameraProperties::AUTO);

    p.remove(consumer);
    requireRawLimits(p, 3, 10 * 1024 * 1024);

    camera->raw.createOutputQueue(1, false);
    requireRawLimits(p, dai::CameraProperties::AUTO, dai::CameraProperties::AUTO);
}

TEST_CASE("Sensor RAW runs alone and alongside ISP and preview outputs", "[.][camera-raw]") {
    const auto mixed = GENERATE(false, true);
    dai::Pipeline p;
    REQUIRE(p.getDefaultDevice()->getPlatform() == dai::Platform::RVC2NG);
    const auto cameras = p.getDefaultDevice()->getConnectedCameraFeatures();
    const dai::CameraFeatures* linear = nullptr;
    size_t modeIndex = 0;
    for(const auto& camera : cameras) {
        // Only the ISP output needs an ISP-aligned width. Prefer small modes for host transfers.
        if(camera.sensorName != "OG01A1B" && camera.sensorName != "IMX378" && camera.sensorName != "OV9282") continue;
        for(size_t i = 0; i < camera.configs.size(); ++i) {
            const auto& config = camera.configs[i];
            if(config.hdr || (mixed && config.width % 32 != 0)) continue;
            if(linear && config.width >= linear->configs[modeIndex].width) continue;
            linear = &camera;
            modeIndex = i;
        }
    }
    if(!linear) SKIP("No supported linear camera");
    const auto& mode = linear->configs[modeIndex];
    const std::pair<uint32_t, uint32_t> size{mode.width, mode.height};
    auto camera = p.create<dai::node::Camera>()->build(linear->socket, size, camera_test::fpsWithin(mode, 10));
    REQUIRE(camera->getRawNumFramesPool() == 3);
    REQUIRE(camera->getMaxSizePoolRaw() == 10 * 1024 * 1024);
    p.serializeToJson(false);
    auto raw = camera->raw.createOutputQueue(3, false);
    REQUIRE(camera->getRawNumFramesPool() == dai::CameraProperties::AUTO);
    REQUIRE(camera->getMaxSizePoolRaw() == dai::CameraProperties::AUTO);
    std::vector<std::shared_ptr<dai::MessageQueue>> processed;
    if(mixed) {
        processed.push_back(camera->requestIspOutput()->createOutputQueue(5, false));
        processed.push_back(camera->requestOutput({320, 240}, dai::ImgFrame::Type::GRAY8)->createOutputQueue(5, false));
    }
    p.start();
    // Nonblocking queues can discard different frames. Advance the lagging
    // streams until they all have one acquisition in common.
    auto frame = camera_test::nextFrame(raw);
    std::vector<std::shared_ptr<dai::ImgFrame>> siblings(processed.size());
    const auto deadline = std::chrono::steady_clock::now() + camera_test::FRAME_TIMEOUT;
    auto advance = [&](const auto& queue) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        REQUIRE(left.count() > 0);
        return camera_test::nextFrame(queue, left);
    };
    for(size_t i = 0; i < processed.size();) {
        auto& sibling = siblings[i];
        while(!sibling || sibling->getSequenceNum() < frame->getSequenceNum()) sibling = advance(processed[i]);
        if(sibling->getSequenceNum() > frame->getSequenceNum()) {
            frame = advance(raw);
            i = 0;
        } else {
            ++i;
        }
    }
    REQUIRE(frame->getType() == dai::ImgFrame::Type::RAW16);
    REQUIRE(frame->getWidth() == size.first);
    REQUIRE(frame->getHeight() == size.second);
    REQUIRE(frame->getStride() == 2 * size.first);
    REQUIRE(frame->getData().size() == size_t(size.first) * size.second * 2);
    REQUIRE(frame->getInstanceNum() == static_cast<unsigned int>(linear->socket));
    REQUIRE(frame->getSensorMode() == static_cast<int>(modeIndex));
    REQUIRE(frame->transformation.getSize() == std::make_pair(size_t(size.first), size_t(size.second)));
    const std::vector<camera_test::HeldFrame> held{camera_test::hold(frame)};
    for(const auto& sibling : siblings) {
        REQUIRE(sibling->getSequenceNum() == frame->getSequenceNum());
        REQUIRE(sibling->getTimestampDevice() == frame->getTimestampDevice());
        REQUIRE(sibling->getTimestamp() == frame->getTimestamp());
        REQUIRE(sibling->getSensorMode() == frame->getSensorMode());
    }
    auto later = camera_test::nextFrame(raw);
    REQUIRE(later->getTimestampDevice() > frame->getTimestampDevice());
    REQUIRE(later->getSequenceNum() > frame->getSequenceNum());
    p.stop();
    p.wait();
    camera_test::requireUnchanged(held);
}
