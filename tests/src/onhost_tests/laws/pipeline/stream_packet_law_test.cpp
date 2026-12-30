#include <XLink/XLinkMacros.h>
#include <XLink/XLinkPlatform.h>

#include "../../../helpers/law_test.hpp"
#include "depthai/pipeline/datatype/GateControl.hpp"
#include "depthai/pipeline/datatype/ImgAnnotations.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"
#include "pipeline/datatype/PacketizedData.hpp"
using dai::DatatypeEnum;
using dai::StreamMessageParser;
using Bytes = std::vector<uint8_t>;
using Message = std::shared_ptr<dai::ADatatype>;

static Bytes packetOf(const Message& m) {  // Data, then metadata, type, size and end marker
    Bytes bytes;
    if(const auto buffer = std::dynamic_pointer_cast<dai::Buffer>(m)) bytes.assign(buffer->getData().begin(), buffer->getData().end());
    const auto meta = StreamMessageParser::serializeMetadata(m);
    bytes.insert(bytes.end(), meta.begin(), meta.end());
    return bytes;
}
static dai::StreamPacketDesc streamPacket(const Bytes& bytes) {
    dai::StreamPacketDesc packet;
    packet.length = static_cast<uint32_t>(bytes.size());
    packet.data = static_cast<uint8_t*>(XLinkPlatformAllocateData(packet.length + 1, __CACHE_LINE_SIZE));
    std::copy(bytes.begin(), bytes.end(), packet.data);
    packet.fd = -1;
    return packet;
}
template <class T>
static std::shared_ptr<T> filled(Rand& r) {
    auto m = std::make_shared<T>();
    Bytes data(static_cast<size_t>(r.integer(0, 64)));
    for(auto& b : data) b = static_cast<uint8_t>(r.integer(0, 255));
    m->setData(data);
    m->setSequenceNum(r.integer(1, 1 << 30));
    m->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(r.g())));
    return m;
}
static Message anyMessage(Rand& r) {
    switch(r.integer(0, 3)) {
        case 0: {
            auto m = filled<dai::ImgFrame>(r);
            m->setSize(static_cast<unsigned>(r.integer(1, 4000)), static_cast<unsigned>(r.integer(1, 4000)));
            return m;
        }
        case 1: {
            auto m = filled<dai::ImgDetections>(r);
            m->detections.resize(static_cast<size_t>(r.integer(0, 5)));
            return m;
        }
        case 2:
            return filled<dai::NNData>(r);
        default: {
            auto m = filled<dai::MessageGroup>(r);
            m->add("a", filled<dai::Buffer>(r));
            return m;
        }
    }
}
// The three entry points of the parser must agree. Empty: the packet was refused
static std::optional<Bytes> parse(const Bytes& bytes) {
    std::vector<std::optional<Bytes>> results(3);
    for(int i = 0; i < 3; ++i) {
        auto packet = streamPacket(bytes);
        try {
            const auto m = i == 0   ? StreamMessageParser::parseMessage(&packet)
                           : i == 1 ? StreamMessageParser::parseMessage(std::move(packet))
                                    : StreamMessageParser::parseMessage(bytes);
            REQUIRE(m != nullptr);
            results[static_cast<size_t>(i)] = packetOf(m);
        } catch(const std::runtime_error&) {  // Another type of exception or a crash is a failure
        }
    }
    REQUIRE(results[0] == results[1]);
    REQUIRE(results[1] == results[2]);
    return results[0];
}
static Bytes withInt(Bytes packet, size_t fromEnd, int64_t value) {
    for(size_t i = 0; i < 4; ++i) packet[packet.size() - fromEnd + i] = static_cast<uint8_t>(value >> (8 * i));
    return packet;
}

TEST_CASE("a packet gives its message again, and a cut or damaged packet gives a value or a runtime_error") {
    Rand r(seeds(20));
    const auto packet = packetOf(anyMessage(r));
    REQUIRE(parse(packet) == packet);
    REQUIRE_THROWS_AS(StreamMessageParser::parseMessage(static_cast<streamPacketDesc_t*>(nullptr)), std::runtime_error);
    REQUIRE(StreamMessageParser::serializeMetadata(std::shared_ptr<const dai::ADatatype>()).empty());
    for(size_t n = 0; n < 24; ++n) REQUIRE_FALSE(parse(Bytes(packet.begin(), packet.begin() + long(n))));
    for(size_t n = 24; n < packet.size(); ++n) parse(Bytes(packet.begin(), packet.begin() + static_cast<long>(n)));

    const int64_t space = static_cast<int64_t>(packet.size()) - 24;  // The type, the size and the end marker have 24 bytes
    for(const int64_t size : {static_cast<int64_t>(INT32_MIN),
                              static_cast<int64_t>(-1),
                              space + 1,
                              space + 24,
                              static_cast<int64_t>(1) << 16,
                              static_cast<int64_t>(1) << 24,
                              static_cast<int64_t>(INT32_MAX)}) {
        REQUIRE_FALSE(parse(withInt(packet, 20, size)));
        REQUIRE_FALSE(parse(withInt(withInt(packet, 20, size), 24, 0)));  // ADatatype has no metadata: only the check of the size can refuse it
    }
    parse(withInt(packet, 20, 0));
    for(const int64_t type :
        {static_cast<int64_t>(-1), static_cast<int64_t>(DatatypeEnum::COUNT), static_cast<int64_t>(65535), static_cast<int64_t>(INT32_MAX)})
        REQUIRE_FALSE(parse(withInt(packet, 24, type)));

    int accepted = 0;
    for(int i = 0; i < 100; ++i) {
        auto bad = packet;
        bad[static_cast<size_t>(r.integer(0, static_cast<int>(bad.size()) - 1))] ^= static_cast<uint8_t>(1 << r.integer(0, 7));
        const auto once = parse(bad);
        if(!once) continue;
        ++accepted;
        REQUIRE(parse(*once) == once);  // The second pass changes nothing
    }
    CHECK(accepted > 0);
}

template <class... T>
static std::vector<Message> each() {
    std::vector<Message> messages;
    (messages.push_back(std::make_shared<T>()), ...);
    return messages;
}
static std::vector<Message> allMessages() {
    namespace beta = dai::beta;
    // clang-format off
    return each<
        dai::Buffer, dai::ImgFrame, dai::EncodedFrame, dai::SegmentationMask, dai::GateControl, dai::NNData, dai::ImageManipConfig, dai::CameraControl,
        dai::ImgDetections, dai::SpatialImgDetections, dai::SystemInformation, dai::SystemInformationRVC4, dai::SpatialLocationCalculatorConfig,
        dai::SpatialLocationCalculatorData, dai::EdgeDetectorConfig, dai::AprilTagConfig, dai::AprilTags, dai::Tracklets, dai::IMUData,
        dai::StereoDepthConfig, dai::NeuralDepthConfig, dai::GPUStereoConfig, dai::FeatureTrackerConfig, dai::ThermalConfig, dai::ToFConfig,
        dai::TrackedFeatures, dai::BenchmarkReport, dai::MessageGroup, dai::MapData, dai::TransformData, dai::PointCloudConfig, dai::PointCloudData,
        dai::RGBDData, dai::ImageAlignConfig, dai::ImgAnnotations, dai::ImageFiltersConfig, dai::ToFDepthConfidenceFilterConfig, dai::ObjectTrackerConfig,
#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
        dai::DynamicCalibrationControl, dai::DynamicCalibrationResult, dai::AutoCalibrationConfig, dai::AutoCalibrationResult, dai::CalibrationQuality,
        dai::CalibrationMetrics, dai::CoverageData,
#endif
        dai::SegmentationParserConfig, dai::PipelineEvent, dai::PipelineState,
        dai::PipelineEventAggregationConfig, dai::VppConfig, dai::PacketizedData, dai::AlignConfig, dai::ImgDetectionsFilterConfig, beta::Classifications,
        beta::Keypoints, beta::Clusters, beta::Map2D, beta::Lines, beta::Predictions, beta::FastSAMParserConfig, beta::HRNetParserConfig,
        beta::MLSDParserConfig, beta::MPPalmDetectionParserConfig, beta::PPTextDetectionParserConfig, beta::RFDETRParserConfig, beta::SCRFDParserConfig,
        beta::SuperAnimalParserConfig, beta::YuNetParserConfig, beta::ClassificationSequenceParserConfig, beta::MapOutputParserConfig,
        beta::XFeatMonoParserConfig, beta::XFeatStereoParserConfig, dai::DetectionParserConfig, dai::Odometry, beta::MultiDeviceCalibrationControl,
        beta::MultiDeviceCalibrationResult, dai::SyncConfig, dai::RecordControl, dai::RecordStatus>();
    // clang-format on
}
static DatatypeEnum typeOf(const Message& m) {  // The type that goes into the packet
    Bytes metadata;
    DatatypeEnum type;
    m->serialize(metadata, type);
    return type;
}
static Bytes packetWithNumber(const Message& m, int64_t number) {
    std::static_pointer_cast<dai::Buffer>(m)->setSequenceNum(number);
    return packetOf(m);
}
static int64_t numberOf(const Message& m) {
    return std::static_pointer_cast<dai::Buffer>(m)->getSequenceNum();
}

TEST_CASE("each message type goes through the parser and comes back with its class and its bytes") {
    std::set<DatatypeEnum> withoutClass;
    for(int type = 0; type < static_cast<int>(DatatypeEnum::COUNT); ++type) withoutClass.insert(DatatypeEnum(type));
    for(const auto& message : allMessages()) {
        const auto& object = *message;
        CAPTURE(typeid(object).name());
        REQUIRE(withoutClass.erase(typeOf(message)) == 1);  // No two classes with one value
        std::static_pointer_cast<dai::Buffer>(message)->setData(Bytes{1, 2, 3});
        const auto packet = packetWithNumber(message, 7);
        const auto parsed = StreamMessageParser::parseMessage(packet);
        const auto& result = *parsed;
        CHECK(typeid(result) == typeid(object));
        if(packetWithNumber(message, 8) != packet) CHECK(numberOf(parsed) == 7);  // Not all types put their number in the packet
        CHECK(packetOf(parsed) == packet);
    }
    const auto config = std::make_shared<dai::ImgDetectionsFilterConfig>();  // Also with values that are not the default
    config->minConfidence = 0.42f, config->labelsToKeep = std::vector<uint32_t>{2, 7};
    const auto got = std::dynamic_pointer_cast<dai::ImgDetectionsFilterConfig>(StreamMessageParser::parseMessage(packetOf(config)));
    REQUIRE(got != nullptr);
    CHECK((got->minConfidence == config->minConfidence && got->labelsToKeep == config->labelsToKeep));
    // ADatatype has no content. Transformable is only a base class: no object of it is sent
    std::set<DatatypeEnum> expected{DatatypeEnum::ADatatype, DatatypeEnum::Transformable};
#ifndef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
    expected.insert({DatatypeEnum::DynamicCalibrationControl,
                     DatatypeEnum::DynamicCalibrationResult,
                     DatatypeEnum::AutoCalibrationConfig,
                     DatatypeEnum::AutoCalibrationResult,
                     DatatypeEnum::CalibrationQuality,
                     DatatypeEnum::CalibrationMetrics,
                     DatatypeEnum::CoverageData});
#endif
    CHECK(withoutClass == expected);
    CHECK(typeOf(StreamMessageParser::parseMessage(packetOf(std::make_shared<dai::ADatatype>()))) == DatatypeEnum::ADatatype);
}
