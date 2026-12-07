#include <catch2/catch_all.hpp>

// Include depthai library
#include <depthai/depthai.hpp>
#include <depthai/pipeline/datatype/StreamMessageParser.hpp>

TEST_CASE("Roundtrip") {
    dai::Pipeline p;
    auto stereo = p.create<dai::node::StereoDepth>();

    // Create ground truth properties
    stereo->setInputResolution(0xa0a0a0a0, 0xa0a0a0a0);
    stereo->setOutputSize(0x55555555, 0x55555555);
    stereo->setExtendedDisparity(true);
    stereo->properties.numFramesPool = 42;

    // Round trip
    {
        auto ser = dai::utility::serialize(stereo->properties);
        dai::node::StereoDepth::Properties des;
        dai::utility::deserialize(ser, des);
        for(uint8_t b : ser) {
            printf("%02X ", b);
        }
        printf("\n");

        REQUIRE(des.width.value() == (int)0xa0a0a0a0);
        REQUIRE(des.height.value() == (int)0xa0a0a0a0);
        REQUIRE(des.outWidth.value() == (int)0x55555555);
        REQUIRE(des.outHeight.value() == (int)0x55555555);
        REQUIRE(des.numFramesPool == 42);
    }

    // Round trip through pipeline
    {
        auto ser = p.getPipelineSchema().nodes[0].properties;
        dai::node::StereoDepth::Properties des;
        dai::utility::deserialize(ser, des);
        for(uint8_t b : ser) {
            printf("%02X ", b);
        }
        printf("\n");

        REQUIRE(des.width.value() == (int)0xa0a0a0a0);
        REQUIRE(des.height.value() == (int)0xa0a0a0a0);
        REQUIRE(des.outWidth.value() == (int)0x55555555);
        REQUIRE(des.outHeight.value() == (int)0x55555555);
        REQUIRE(des.numFramesPool == 42);
    }
}

template <typename NodeType>
void checkRecoveryConfigRoundtrip() {
    dai::Pipeline p;
    auto camera = p.create<NodeType>();

    // Defaults
    auto defaults = camera->getRecoveryConfig();
    REQUIRE(defaults.fullRecoveryLimit == 3);
    REQUIRE(defaults.gaveUpFirstRetryMs == 10000);
    REQUIRE(defaults.gaveUpRetryMs == 60000);
    REQUIRE(defaults.phaseCorrectionLimit == 3);
    REQUIRE(defaults.deferralLimit == 10);
    REQUIRE(defaults.rateSustainMs == 2000);

    dai::CameraRecoveryConfig config;
    config.fullRecoveryLimit = 5;
    config.gaveUpFirstRetryMs = 2500;
    config.gaveUpRetryMs = 30000;
    config.phaseCorrectionLimit = 1;
    config.deferralLimit = 20;
    config.rateSustainMs = 4000;
    camera->setRecoveryConfig(config);

    auto check = [](const dai::CameraRecoveryConfig& c) {
        REQUIRE(c.fullRecoveryLimit == 5);
        REQUIRE(c.gaveUpFirstRetryMs == 2500);
        REQUIRE(c.gaveUpRetryMs == 30000);
        REQUIRE(c.phaseCorrectionLimit == 1);
        REQUIRE(c.deferralLimit == 20);
        REQUIRE(c.rateSustainMs == 4000);
    };
    check(camera->getRecoveryConfig());

    {
        auto ser = dai::utility::serialize<dai::SerializationType::LIBNOP>(camera->properties);
        typename NodeType::Properties des;
        REQUIRE(dai::utility::deserialize<dai::SerializationType::LIBNOP>(ser, des));
        check(des.recoveryConfig);
    }
    {
        auto ser = dai::utility::serialize<dai::SerializationType::JSON>(camera->properties);
        typename NodeType::Properties des;
        REQUIRE(dai::utility::deserialize<dai::SerializationType::JSON>(ser, des));
        check(des.recoveryConfig);
    }
}

TEST_CASE("Camera recovery config roundtrip") {
    checkRecoveryConfigRoundtrip<dai::node::MonoCamera>();
    checkRecoveryConfigRoundtrip<dai::node::ColorCamera>();
    checkRecoveryConfigRoundtrip<dai::node::Camera>();
}

TEST_CASE("Camera recovery enable command") {
    using Command = dai::RawCameraControl::Command;
    dai::CameraControl control;
    control.setRecoveryEnabled(false);
    auto raw = control.get();
    REQUIRE(raw.getCommand(Command::RECOVERY_DISABLE));
    REQUIRE(!raw.getCommand(Command::RECOVERY_ENABLE));
    control.setRecoveryEnabled(true);
    raw = control.get();
    REQUIRE(raw.getCommand(Command::RECOVERY_ENABLE));
    REQUIRE(!raw.getCommand(Command::RECOVERY_DISABLE));
    // Two command bits: the message layout does not change.
    auto ser = dai::utility::serialize<dai::SerializationType::LIBNOP>(raw);
    dai::RawCameraControl des;
    REQUIRE(dai::utility::deserialize<dai::SerializationType::LIBNOP>(ser, des));
    REQUIRE(des.cmdMask == raw.cmdMask);
}

TEST_CASE("Camera recovery event") {
    dai::RawCameraRecoveryEvent raw;
    raw.socket = dai::CameraBoardSocket::CAM_C;
    raw.type = dai::RawCameraRecoveryEvent::Type::GAVE_UP;
    raw.incident = 7;
    raw.lastFrameAgeMs = 31234;
    raw.attempts = 5;
    raw.failures = 5;
    raw.level = 2;
    raw.error = 5;
    raw.outcome = dai::RawCameraRecoveryEvent::Outcome::EXHAUSTED;
    raw.recoveryEnabled = true;
    raw.startedAgeMs = 31000;
    raw.firstFrameDelayMs = 0;
    raw.durationMs = 0;
    raw.operationMs = 812;
    raw.deferred = 2;
    raw.corrections = 1;
    raw.totalIncidents = 9;
    raw.totalRecovered = 7;
    raw.totalCancelled = 1;
    raw.droppedEvents = 3;
    raw.sequenceNum = 42;
    raw.ts.sec = 100;
    raw.ts.nsec = 5;

    REQUIRE(dai::isDatatypeSubclassOf(dai::DatatypeEnum::Buffer, dai::DatatypeEnum::CameraRecoveryEvent));

    // Same path as a message from the device: serialized stream packet, then the stream parser.
    dai::CameraRecoveryEvent sent(std::make_shared<dai::RawCameraRecoveryEvent>(raw));
    auto ser = dai::StreamMessageParser::serializeMessage(sent);
    streamPacketDesc_t packet;
    packet.data = ser.data();
    packet.length = ser.size();
    auto parsed = dai::StreamMessageParser::parseMessageToADatatype(&packet);
    auto received = std::dynamic_pointer_cast<dai::CameraRecoveryEvent>(parsed);
    REQUIRE(received != nullptr);
    auto& event = *received;
    REQUIRE(event.socket == dai::CameraBoardSocket::CAM_C);
    REQUIRE(event.type == dai::CameraRecoveryEvent::Type::GAVE_UP);
    REQUIRE(event.incident == 7);
    REQUIRE(event.lastFrameAgeMs == 31234);
    REQUIRE(event.attempts == 5);
    REQUIRE(event.failures == 5);
    REQUIRE(event.level == 2);
    REQUIRE(event.error == 5);
    REQUIRE(event.outcome == dai::CameraRecoveryEvent::Outcome::EXHAUSTED);
    REQUIRE(event.recoveryEnabled);
    REQUIRE(event.startedAgeMs == 31000);
    REQUIRE(event.operationMs == 812);
    REQUIRE(event.deferred == 2);
    REQUIRE(event.corrections == 1);
    REQUIRE(event.totalIncidents == 9);
    REQUIRE(event.totalRecovered == 7);
    REQUIRE(event.totalCancelled == 1);
    REQUIRE(event.droppedEvents == 3);
    REQUIRE(event.getSequenceNum() == 42);

    // The status request is the misc control that the camera answers with SUMMARY and HISTORY.
    dai::CameraControl status;
    status.requestRecoveryStatus();
    auto misc = status.getMiscControls();
    REQUIRE(misc.size() == 1);
    REQUIRE(misc[0].first == "recovery-status");

    // The camera nodes have the output.
    dai::Pipeline p;
    auto mono = p.create<dai::node::MonoCamera>();
    auto color = p.create<dai::node::ColorCamera>();
    auto cam = p.create<dai::node::Camera>();
    for(auto* out : {&mono->recoveryEvents, &color->recoveryEvents, &cam->recoveryEvents}) {
        REQUIRE(out->name == "recoveryEvents");
    }
}
