#include <catch2/catch_all.hpp>

// Include depthai library
#include <depthai/depthai.hpp>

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
