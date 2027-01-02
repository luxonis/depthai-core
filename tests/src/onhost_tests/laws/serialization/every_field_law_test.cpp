#include "depthai/device/BoardConfig.hpp"
#include "depthai/device/CrashDump.hpp"
#include "depthai/pipeline/PipelineSchema.hpp"
#include "depthai/properties/CastProperties.hpp"
#include "depthai/properties/internal/PipelineEventAggregationProperties.hpp"
#include "depthai/properties/internal/XLinkInProperties.hpp"
#include "depthai/properties/internal/XLinkOutProperties.hpp"
#include "messages.hpp"
using dai::SerializationType;
using Bytes = std::vector<uint8_t>;
using Json = nlohmann::json;

namespace {
// clang-format off
using CoreProperties = Types<
    dai::AlignProperties, dai::AprilTagProperties, dai::BenchmarkInProperties, dai::BenchmarkOutProperties, dai::CameraProperties,
    dai::CastProperties, dai::ColorCameraProperties, dai::DetectionParserProperties, dai::DeviceNodeGroupProperties, dai::DeviceProperties,
    dai::EdgeDetectorProperties, dai::FeatureTrackerProperties, dai::GPUStereoProperties, dai::GateProperties, dai::GlobalProperties,
    dai::IMUProperties, dai::ImageAlignProperties, dai::ImageManipProperties, dai::ImgDetectionsFilterProperties, dai::MessageDemuxProperties,
    dai::MonoCameraProperties, dai::NeuralDepthProperties, dai::NeuralNetworkProperties, dai::ObjectTrackerProperties,
    dai::PipelineEventAggregationProperties, dai::PointCloudProperties, dai::RecordVideoProperties, dai::RectificationProperties,
    dai::ReplayMetadataOnlyProperties, dai::ReplayVideoProperties, dai::SPIInProperties, dai::SPIOutProperties, dai::ScriptProperties,
    dai::SegmentationParserProperties, dai::SpatialDetectionNetworkProperties, dai::SpatialLocationCalculatorProperties, dai::StereoDepthProperties,
    dai::StitchingProperties, dai::SyncProperties, dai::SystemLoggerProperties, dai::ThermalProperties, dai::ToFProperties, dai::UVCProperties,
    dai::VideoEncoderProperties, dai::VppProperties, dai::WarpProperties, dai::internal::XLinkInProperties, dai::internal::XLinkOutProperties,
    dai::ImageFiltersProperties, dai::ToFDepthConfidenceFilterProperties, dai::AutoCalibrationProperties, dai::DynamicCalibrationProperties>;
using BetaProperties = Types<
    beta::ToFStereoFusionProperties, beta::ClassificationParserProperties, beta::ClassificationSequenceParserProperties,
    beta::EmbeddingsParserProperties, beta::FastSAMParserProperties, beta::HRNetParserProperties, beta::ImageOutputParserProperties,
    beta::KeypointParserProperties, beta::LaneDetectionParserProperties, beta::MLSDParserProperties, beta::MPPalmDetectionParserProperties,
    beta::MapOutputParserProperties, beta::PPTextDetectionParserProperties, beta::RFDETRParserProperties, beta::RegressionParserProperties,
    beta::SCRFDParserProperties, beta::SuperAnimalParserProperties, beta::XFeatMonoParserProperties, beta::XFeatStereoParserProperties,
    beta::YuNetParserProperties>;
using OtherTypes = Types<
    dai::BoardConfig, dai::EepromData, dai::CalibrationHandler, dai::CameraFeatures, dai::LogMessage, dai::PipelineSchema, dai::Assets,
    dai::CrashDumpRVC2::CrashReportCollection, dai::MarkerObservationSet, dai::ImuNoiseParameters, dai::ImgFrameCapability,
    dai::Point3fRGBA, dai::Quaterniond, dai::StereoPair, dai::IMUReport, dai::ImgDetection, dai::SpatialImgDetection,
    dai::nn_archive::v1::Head, dai::nn_archive::v1::Metadata, std::vector<dai::LogMessage>>;
// clang-format on

struct Formats {
    virtual ~Formats() = default;
    virtual std::string name() const = 0;
    virtual void fillSent(Filler& fill) = 0;
    virtual void fillGot(Filler& fill) = 0;
    virtual Bytes pack(bool sent, SerializationType format) const = 0;
    virtual void unpack(const Bytes& data, size_t size, SerializationType format) = 0;
    virtual Json json(bool sent) const = 0;
    virtual std::optional<Bytes> properties(SerializationType format) const = 0;
    bool withoutInitialValues = false, bytesDiffer = false;
};
template <class T>
struct FormatsOf : Formats {
    T sent{}, got{};
    FormatsOf() {
        withoutInitialValues = std::is_same_v<T, dai::TransformData>;
        bytesDiffer = std::is_same_v<T, dai::nn_archive::v1::Head> || std::is_same_v<T, dai::nn_archive::v1::Metadata>;
    }
    std::string name() const override {
        return typeid(T).name();
    }
    void fillSent(Filler& fill) override {
        fill(sent);
    }
    void fillGot(Filler& fill) override {
        fill(got);
    }
    Bytes pack(bool ofSent, SerializationType format) const override {
        return dai::utility::serialize(ofSent ? sent : got, format);
    }
    void unpack(const Bytes& data, size_t size, SerializationType format) override {
        if(format == SerializationType::LIBNOP)
            dai::utility::deserialize(data, got);
        else
            dai::utility::deserialize(data.data(), size, got, format);
    }
    Json json(bool ofSent) const override {
        return ofSent ? sent : got;
    }
    std::optional<Bytes> properties(SerializationType format) const override {
        Bytes packed;
        if constexpr(!std::is_base_of_v<dai::Properties, T>)
            return std::nullopt;
        else
            static_cast<const dai::Properties&>(sent).serialize(packed, format);
        return packed;
    }
};

int checkEachFormat(Formats& type, Rand& r, unsigned row) {
    INFO(type.name());
    Filler fill{r, row % 11 != 10, false, row};
    if(row > 0 || type.withoutInitialValues) type.fillSent(fill);
    for(const auto format : {SerializationType::LIBNOP, SerializationType::JSON, SerializationType::JSON_MSGPACK}) {
        CAPTURE(static_cast<int>(format));
        const auto packed = type.pack(true, format);
        Filler old{r};
        type.fillGot(old);
        type.unpack(packed, packed.size(), format);
        CHECK(Json::diff(type.json(true), type.json(false)) == Json::array());
        if(!type.bytesDiffer) CHECK((type.pack(false, SerializationType::LIBNOP) == type.pack(true, SerializationType::LIBNOP)));
        if(format != SerializationType::LIBNOP) CHECK_THROWS_AS(type.unpack(packed, r.g() % packed.size(), format), std::exception);
        CHECK((type.properties(format).value_or(packed) == packed));
    }
    return fill.scalars;
}
template <class List>
void checkEachType(List types) {
    const auto row = seeds(11);
    Rand r(row);
    int values = 0;
    forEachType(types, [&](auto* type) {
        FormatsOf<std::remove_pointer_t<decltype(type)>> formats;
        values += checkEachFormat(formats, r, row);
    });
    CHECK((row == 0 || values > 1000));
}

struct TwoMembers {
    int a = 1, b = 2;
    DEPTHAI_SERIALIZE(TwoMembers, a, b);
};
struct ThreeMembers {
    int a = 3, b = 4, c = 5;
    DEPTHAI_SERIALIZE(ThreeMembers, a, b, c);
};
}  // namespace

TEST_CASE("the serialization code, compiled in this test, gives each listed field of each message again in each format, and refuses a cut text") {
    checkEachType(Messages{});
}
TEST_CASE("the serialization code, compiled in this test, gives each listed field of each node setting, calibration, board config and other type again") {
    checkEachType(CoreProperties{} + BetaProperties{} + OtherTypes{});
}

TEST_CASE("data with one member more or one member less is refused") {
    TwoMembers two;
    ThreeMembers three;
    CHECK_THROWS_AS(dai::utility::deserialize(dai::utility::serialize(two), three), std::runtime_error);
    CHECK_THROWS_AS(dai::utility::deserialize(dai::utility::serialize(three), two), std::runtime_error);
}

TEST_CASE("the settings of a node are in the pipeline schema and in the packed properties") {
    dai::Pipeline pipeline(false);
    const auto manip = pipeline.create<dai::node::ImageManip>();
    CHECK(manip->id == 0);
    manip->setRunOnHost(true);
    manip->setMaxOutputFrameSize(1234);
    manip->setNumFramesPool(5);
    manip->initialConfig->addCrop(1, 2, 30, 40);
    const auto format = GENERATE(SerializationType::LIBNOP, SerializationType::JSON, SerializationType::JSON_MSGPACK);
    dai::ImageManipProperties arrived;
    dai::utility::deserialize(pipeline.getPipelineSchema(format).nodes.at(manip->id).properties, arrived, format);
    CHECK(arrived.outputFrameSize == 1234);
    CHECK(arrived.numFramesPool == 5);
    CHECK(Json(arrived.initialConfig) == Json(*manip->initialConfig));

    const auto stereo = dai::node::StereoDepth::create(std::shared_ptr<dai::Device>{});
    stereo->setInputResolution(0xa0a0a0a0, 0xa0a0a0a1);
    stereo->setOutputSize(0x55555555, 0x55555556);
    stereo->setNumFramesPool(42);
    dai::StereoDepthProperties packed;
    dai::utility::deserialize(dai::utility::serialize(stereo->properties, format), packed, format);
    CHECK((packed.width == static_cast<int>(0xa0a0a0a0) && packed.height == static_cast<int>(0xa0a0a0a1)));
    CHECK((packed.outWidth == 0x55555555 && packed.outHeight == 0x55555556 && packed.numFramesPool == 42));
}

TEST_CASE("the memory and the temperatures of a new system information are 0") {
    constexpr dai::MemoryInfo memory;
    constexpr dai::ChipTemperature temperature;
    constexpr dai::ChipTemperatureRVC4 temperatureRvc4;
    for(const auto& values : {Json(memory), Json(temperature), Json(temperatureRvc4)})
        for(const auto& value : values) CHECK(value == 0);
}
TEST_CASE("a new system information has -1 for each activity and power that was not measured") {
    const auto values = Json(dai::SystemInformationRVC4{});
    std::set<std::string> notMeasured;
    for(const auto& [name, value] : values.items())
        if(value == -1) notMeasured.insert(name);
    CHECK(notMeasured
          == std::set<std::string>{"gpuUtilizationPercent",
                                   "dspHvxActivityPercent",
                                   "dspHmxActivityPercent",
                                   "dspQ6LoadKcps",
                                   "powerSystemWatts",
                                   "powerProcessorWatts",
                                   "powerPoeWatts",
                                   "powerTofWatts"});
}

TEST_CASE("the text of a message has one line for each value, with four spaces for each level and without the name of the class") {
    dai::Buffer message;
    message.setSequenceNum(5);
    message.ts.sec = 1;
    message.ts.nsec = 2;
    CHECK(message.str() == "\nsequenceNum: 5\nts: \n    nsec: 2\n    sec: 1\ntsDevice: \n    nsec: 0\n    sec: 0\ntsSystem: null\n");
}
