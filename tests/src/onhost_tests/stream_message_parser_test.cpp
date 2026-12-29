#include <XLink/XLinkMacros.h>
#include <XLink/XLinkPlatform.h>

#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstring>

// Include depthai library
#include <depthai/depthai.hpp>
#include <depthai/pipeline/datatype/ImgDetectionsFilterConfig.hpp>
#include <depthai/pipeline/datatype/StreamMessageParser.hpp>

// TODO(themarpe) - fuzz me instead

constexpr auto MARKER_SIZE = 16;

TEST_CASE("Promoted ImgDetectionsFilterConfig parses without beta dispatch") {
    dai::ImgDetectionsFilterConfig config;
    config.minConfidence = 0.42f;
    config.labelsToKeep = std::vector<uint32_t>{2, 7};
    const auto metadata = dai::StreamMessageParser::serializeMetadata(config);

    auto restored = std::dynamic_pointer_cast<dai::ImgDetectionsFilterConfig>(dai::StreamMessageParser::parseMessage(metadata));
    REQUIRE(restored != nullptr);
    REQUIRE(restored->minConfidence == config.minConfidence);
    REQUIRE(restored->labelsToKeep == config.labelsToKeep);
    REQUIRE(dai::StreamMessageParser::serializeMetadata(restored) == metadata);
}

TEST_CASE("Odometry decodes JSON written before tracking and angular velocity fields") {
    const dai::Odometry pose(1, 2, 3, 0, 0, 0, 1, {4, 5, 6});
    nlohmann::json legacy = pose;
    legacy.erase("angularVelocity");
    legacy.erase("status");
    legacy.erase("mapStatus");

    const auto restored = legacy.get<dai::Odometry>();
    REQUIRE(restored.velocity.x == 4);
    REQUIRE(restored.angularVelocity.x == 0);
    REQUIRE(restored.angularVelocity.y == 0);
    REQUIRE(restored.angularVelocity.z == 0);
    REQUIRE(restored.status == dai::Odometry::TrackingStatus::OK);
    REQUIRE(restored.mapStatus == dai::Odometry::MapStatus::NONE);
}

TEST_CASE("Odometry tracking fields roundtrip through stream metadata") {
    dai::Odometry pose;
    pose.angularVelocity = {0.4, -0.5, 0.6};
    pose.status = dai::Odometry::TrackingStatus::DEGRADED;
    pose.mapStatus = dai::Odometry::MapStatus::LOCALIZED;

    auto restored = std::dynamic_pointer_cast<dai::Odometry>(dai::StreamMessageParser::parseMessage(dai::StreamMessageParser::serializeMetadata(pose)));
    REQUIRE(restored != nullptr);
    REQUIRE(restored->angularVelocity.x == pose.angularVelocity.x);
    REQUIRE(restored->angularVelocity.y == pose.angularVelocity.y);
    REQUIRE(restored->angularVelocity.z == pose.angularVelocity.z);
    REQUIRE(restored->status == pose.status);
    REQUIRE(restored->mapStatus == pose.mapStatus);
}

TEST_CASE("Odometry stream metadata keeps the legacy structure readable") {
    dai::Odometry pose(1, 2, 3, 0, 0, 0, 1, {4, 5, 6});
    const auto legacy = dai::utility::serialize(pose);
    pose.angularVelocity = {0.4, -0.5, 0.6};
    pose.status = dai::Odometry::TrackingStatus::DEGRADED;

    dai::DatatypeEnum datatype;
    std::vector<std::uint8_t> metadata;
    pose.serialize(metadata, datatype);
    REQUIRE(datatype == dai::DatatypeEnum::Odometry);
    REQUIRE(metadata.size() > legacy.size());
    REQUIRE(std::equal(legacy.begin(), legacy.end(), metadata.begin()));

    dai::Odometry restored;
    REQUIRE(dai::utility::deserialize(metadata, restored));
    REQUIRE(restored.velocity.x == 4);
    REQUIRE(restored.status == dai::Odometry::TrackingStatus::OK);
}

TEST_CASE("Odometry serialization replaces previous metadata in a reused buffer") {
    const dai::Odometry first(1, 2, 3, 0, 0, 0, 1, {4, 5, 6});
    dai::Odometry second(7, 8, 9, 0, 0, 0, 1, {10, 11, 12});
    second.status = dai::Odometry::TrackingStatus::DEGRADED;

    dai::DatatypeEnum datatype;
    std::vector<std::uint8_t> reused;
    first.serialize(reused, datatype);
    second.serialize(reused, datatype);

    std::vector<std::uint8_t> expected;
    second.serialize(expected, datatype);
    REQUIRE(reused == expected);
}

TEST_CASE("Correct message") {
    dai::ImgFrame frm;
    auto ser = dai::StreamMessageParser::serializeMetadata(frm);

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    auto des = dai::StreamMessageParser::parseMessage(&packet);
    auto ser2 = dai::StreamMessageParser::serializeMetadata(des);

    REQUIRE(ser == ser2);
}

TEST_CASE("Incorrect message bad size") {
    dai::ImgFrame frm;
    auto ser = dai::StreamMessageParser::serializeMetadata(frm);

    // wreak havoc on serialized data
    ser[ser.size() - 1 - MARKER_SIZE] = 100;

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

TEST_CASE("Incorrect message negative size") {
    dai::ImgFrame frm;
    auto ser = dai::StreamMessageParser::serializeMetadata(frm);

    // wreak havoc on serialized data
    ser[ser.size() - 1 - MARKER_SIZE] = 200;

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

TEST_CASE("Incorrect message too small size") {
    std::vector<uint8_t> ser = {0, 1, 2};

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

TEST_CASE("Incorrect message too small size 2") {
    std::vector<uint8_t> ser = {0, 1, 1};

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

TEST_CASE("Raw - Correct message") {
    dai::ImgFrame frm;
    auto ser = dai::StreamMessageParser::serializeMetadata(frm);

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    auto des = dai::StreamMessageParser::parseMessage(&packet);
    auto ser2 = dai::StreamMessageParser::serializeMetadata(des);

    REQUIRE(ser == ser2);
}

TEST_CASE("Raw - Incorrect message bad size") {
    dai::ImgFrame frm;
    auto ser = dai::StreamMessageParser::serializeMetadata(frm);

    // wreak havoc on serialized data
    ser[ser.size() - 1 - MARKER_SIZE] = 100;

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

TEST_CASE("Raw - Incorrect message negative size") {
    dai::ImgFrame frm;
    auto ser = dai::StreamMessageParser::serializeMetadata(frm);

    // wreak havoc on serialized data
    ser[ser.size() - 1 - MARKER_SIZE] = 200;

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

TEST_CASE("Raw - Incorrect message too small size") {
    std::vector<uint8_t> ser = {0, 1, 2};

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

TEST_CASE("Raw - Incorrect message too small size 2") {
    std::vector<uint8_t> ser = {0, 1, 1};

    streamPacketDesc_t packet{};
    packet.data = ser.data();
    packet.length = ser.size();
    packet.fd = -1;

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(&packet));
}

#ifndef DEPTHAI_HAVE_BETA
TEST_CASE("Beta parser Config has a clear error when beta support is disabled") {
    dai::Buffer buffer;
    auto serialized = dai::StreamMessageParser::serializeMetadata(buffer);

    constexpr std::size_t TRAILER_SIZE = 8 + MARKER_SIZE;
    REQUIRE(serialized.size() >= TRAILER_SIZE);
    const auto datatype = static_cast<std::uint32_t>(dai::DatatypeEnum::FastSAMParserConfig);
    const auto datatypeOffset = serialized.size() - TRAILER_SIZE;
    serialized[datatypeOffset] = static_cast<std::uint8_t>(datatype);
    serialized[datatypeOffset + 1] = static_cast<std::uint8_t>(datatype >> 8U);
    serialized[datatypeOffset + 2] = static_cast<std::uint8_t>(datatype >> 16U);
    serialized[datatypeOffset + 3] = static_cast<std::uint8_t>(datatype >> 24U);

    streamPacketDesc_t packet{};
    packet.data = serialized.data();
    packet.length = serialized.size();
    packet.fd = -1;

    REQUIRE_THROWS_WITH(dai::StreamMessageParser::parseMessage(&packet),
                        Catch::Matchers::ContainsSubstring("Cannot parse beta datatype: depthai-core was built without beta support"));
}
#endif

TEST_CASE("Message parsing retains transferred payload storage", "[copy]") {
    dai::ImgFrame frame;
    frame.setSize(4, 2).setType(dai::ImgFrame::Type::RAW8);
    const std::vector<uint8_t> pixels{1, 2, 3, 4, 5, 6, 7, 8};
    frame.setData(pixels);
    const auto metadata = dai::StreamMessageParser::serializeMetadata(frame);
    auto serialized = pixels;
    serialized.insert(serialized.end(), metadata.begin(), metadata.end());
    auto* original = serialized.data();
    auto message = dai::StreamMessageParser::parseMessage(std::move(serialized));
    REQUIRE(message->data->getData().data() == original);
    REQUIRE(message->data->getSize() == pixels.size());
    REQUIRE(std::equal(pixels.begin(), pixels.end(), message->data->getData().begin()));
    REQUIRE(dai::StreamMessageParser::serializeMetadata(message) == metadata);

    dai::StreamPacketDesc packet;
    packet.length = pixels.size() + metadata.size();
    packet.data = static_cast<uint8_t*>(XLinkPlatformAllocateData(ALIGN_UP_UINT32(packet.length, __CACHE_LINE_SIZE), __CACHE_LINE_SIZE));
    REQUIRE(packet.data != nullptr);
    REQUIRE(reinterpret_cast<std::uintptr_t>(packet.data) % __CACHE_LINE_SIZE == 0);
    std::memcpy(packet.data, pixels.data(), pixels.size());
    std::memcpy(packet.data + pixels.size(), metadata.data(), metadata.size());
    auto* packetStorage = packet.data;
    auto moved = dai::StreamMessageParser::parseMessage(std::move(packet));
    REQUIRE(packet.data == nullptr);
    REQUIRE(moved->data->getData().data() == packetStorage);
    REQUIRE(moved->data->getSize() == pixels.size());
    REQUIRE(std::equal(pixels.begin(), pixels.end(), moved->data->getData().begin()));

    REQUIRE_THROWS(dai::StreamMessageParser::parseMessage(std::vector<uint8_t>{1, 2, 3}));
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
TEMPLATE_TEST_CASE("Parsed detections return an OpenCV mask only when they have one",
                   "[ImgDetections][Segmentation]",
                   dai::ImgDetections,
                   dai::SpatialImgDetections) {
    TestType detections;
    detections.detections.resize(1);
    detections.detections[0].label = 3;
    const std::vector<uint8_t> mask{0, 255, 255, 0, 0, 255};
    const bool hasMask = GENERATE(false, true);
    if(hasMask) {
        detections.setSegmentationMask(mask, 3, 2);
    }
    const auto metadata = dai::StreamMessageParser::serializeMetadata(detections);
    std::vector<uint8_t> serialized = hasMask ? mask : std::vector<uint8_t>{};
    serialized.insert(serialized.end(), metadata.begin(), metadata.end());

    std::shared_ptr<dai::ADatatype> message;
    SECTION("XLink packet") {
        dai::StreamPacketDesc packet;
        packet.length = serialized.size();
        packet.data = static_cast<uint8_t*>(XLinkPlatformAllocateData(ALIGN_UP_UINT32(packet.length, __CACHE_LINE_SIZE), __CACHE_LINE_SIZE));
        REQUIRE(packet.data != nullptr);
        std::memcpy(packet.data, serialized.data(), serialized.size());
        message = dai::StreamMessageParser::parseMessage(std::move(packet));
    }
    SECTION("Byte vector") {
        message = dai::StreamMessageParser::parseMessage(serialized);
    }

    auto parsed = std::dynamic_pointer_cast<TestType>(message);
    REQUIRE(parsed != nullptr);
    REQUIRE(parsed->detections.size() == 1);
    if(hasMask) {
        auto cvMask = parsed->getCvSegmentationMask();
        REQUIRE(cvMask.has_value());
        REQUIRE(cvMask->rows == 2);
        REQUIRE(cvMask->cols == 3);
        REQUIRE(std::equal(mask.begin(), mask.end(), cvMask->datastart));
        REQUIRE(parsed->getSegmentationMask().has_value());
    } else {
        REQUIRE(parsed->data->getSize() == 0);
        REQUIRE_FALSE(parsed->getSegmentationMask().has_value());
        REQUIRE_FALSE(parsed->getCvSegmentationMask().has_value());
        REQUIRE_FALSE(parsed->getCvSegmentationMaskByIndex(0).has_value());
        REQUIRE_FALSE(parsed->getCvSegmentationMaskByClass(3).has_value());
    }
}
#endif

TEST_CASE("AprilTagConfig serialization roundtrip preserves all fields") {
    dai::AprilTagConfig config;
    config.setSequenceNum(123);
    const auto now = std::chrono::steady_clock::now();
    const auto sysNow = std::chrono::system_clock::now();
    config.setTimestamp(now);
    config.setTimestampDevice(now + std::chrono::milliseconds(5));
    config.setTimestampSystem(sysNow);
    config.setFamily(dai::AprilTagConfig::Family::TAG_25H9);
    config.quadDecimate = 2;
    config.quadSigma = 0.8f;
    config.refineEdges = false;
    config.decodeSharpening = 0.75f;
    config.maxHammingDistance = 2;
    config.quadThresholds.minClusterPixels = 12;
    config.quadThresholds.maxNmaxima = 7;
    config.quadThresholds.criticalDegree = 15.5f;
    config.quadThresholds.maxLineFitMse = 8.25f;
    config.quadThresholds.minWhiteBlackDiff = 18;
    config.quadThresholds.deglitch = true;

    const auto metadata = dai::StreamMessageParser::serializeMetadata(config);
    auto restored = std::dynamic_pointer_cast<dai::AprilTagConfig>(dai::StreamMessageParser::parseMessage(metadata));
    REQUIRE(restored != nullptr);
    REQUIRE(restored->getSequenceNum() == 123);
    REQUIRE(restored->getTimestamp() == config.getTimestamp());
    REQUIRE(restored->getTimestampDevice() == config.getTimestampDevice());
    REQUIRE(restored->getTimestampSystem() == config.getTimestampSystem());
    REQUIRE(restored->family == dai::AprilTagConfig::Family::TAG_25H9);
    REQUIRE(restored->quadDecimate == 2);
    REQUIRE(restored->quadSigma == Catch::Approx(0.8f));
    REQUIRE(restored->refineEdges == false);
    REQUIRE(restored->decodeSharpening == Catch::Approx(0.75f));
    REQUIRE(restored->maxHammingDistance == 2);
    REQUIRE(restored->quadThresholds.minClusterPixels == 12);
    REQUIRE(restored->quadThresholds.maxNmaxima == 7);
    REQUIRE(restored->quadThresholds.criticalDegree == Catch::Approx(15.5f));
    REQUIRE(restored->quadThresholds.maxLineFitMse == Catch::Approx(8.25f));
    REQUIRE(restored->quadThresholds.minWhiteBlackDiff == 18);
    REQUIRE(restored->quadThresholds.deglitch == true);
    REQUIRE(dai::StreamMessageParser::serializeMetadata(restored) == metadata);
}

TEST_CASE("StreamPacketDesc move semantics deallocate overwritten data and reset moved-from fd") {
    static constexpr std::uint32_t kLen = 64;
    auto makePacket = [](long fdVal, uint8_t fill) {
        dai::StreamPacketDesc p;
        p.length = kLen;
        p.data = static_cast<uint8_t*>(XLinkPlatformAllocateData(ALIGN_UP_UINT32(kLen, __CACHE_LINE_SIZE), __CACHE_LINE_SIZE));
        REQUIRE(p.data != nullptr);
        std::memset(p.data, fill, kLen);
        p.fd = fdVal;
        return p;
    };

    dai::StreamPacketDesc first = makePacket(42, 0xAA);
    uint8_t* firstPtr = first.data;
    dai::StreamPacketDesc moved(std::move(first));
    REQUIRE(first.data == nullptr);
    REQUIRE(first.length == 0);
    REQUIRE(first.fd == -1);
    REQUIRE(moved.data == firstPtr);
    REQUIRE(moved.length == kLen);
    REQUIRE(moved.fd == 42);

    dai::StreamPacketDesc target = makePacket(99, 0xBB);
    target = std::move(moved);
    REQUIRE(moved.data == nullptr);
    REQUIRE(moved.length == 0);
    REQUIRE(moved.fd == -1);
    REQUIRE(target.data == firstPtr);
    REQUIRE(target.length == kLen);
    REQUIRE(target.fd == 42);
    REQUIRE(target.data[0] == 0xAA);
}
