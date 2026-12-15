#include <array>
#include <catch2/catch_all.hpp>
#include <memory>
#include <utility>

#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"

using ResizeMode = dai::ImageManipConfig::ResizeMode;

TEST_CASE("ImageManipConfig getters return the defaults") {
    dai::ImageManipConfig config;
    REQUIRE(config.getOutputSize() == std::pair<uint32_t, uint32_t>{0, 0});
    REQUIRE(config.getResizeMode() == ResizeMode::NONE);
    REQUIRE(config.getOutputCenter());
    REQUIRE(config.getColormap() == dai::Colormap::NONE);
    REQUIRE(config.getBackgroundColor() == std::array<uint32_t, 3>{0, 0, 0});
    REQUIRE(config.getFrameType() == dai::ImgFrame::Type::NONE);
    REQUIRE_FALSE(config.getUndistort());
    REQUIRE_FALSE(config.getReusePreviousImage());
    REQUIRE_FALSE(config.getSkipCurrentImage());
}

TEST_CASE("ImageManipConfig getters return the values of the setters") {
    dai::ImageManipConfig config;
    config.setOutputSize(300, 200, ResizeMode::LETTERBOX)
        .setColormap(dai::Colormap::JET)
        .setBackgroundColor(10, 20, 30)
        .setFrameType(dai::ImgFrame::Type::RGB888p)
        .setUndistort(true)
        .setReusePreviousImage(true)
        .setSkipCurrentImage(true);

    REQUIRE(config.getOutputSize() == std::pair<uint32_t, uint32_t>{300, 200});
    REQUIRE(config.getResizeMode() == ResizeMode::LETTERBOX);
    REQUIRE(config.getOutputCenter());
    REQUIRE(config.getColormap() == dai::Colormap::JET);
    REQUIRE(config.getBackgroundColor() == std::array<uint32_t, 3>{10, 20, 30});
    REQUIRE(config.getFrameType() == dai::ImgFrame::Type::RGB888p);
    REQUIRE(config.getUndistort());
    REQUIRE(config.getReusePreviousImage());
    REQUIRE(config.getSkipCurrentImage());

    config.setBackgroundColor(7);
    REQUIRE(config.getBackgroundColor() == std::array<uint32_t, 3>{7, 7, 7});

    // setOutputCenter() clears the output size and the resize mode.
    config.setOutputCenter(false);
    REQUIRE(config.getOutputSize() == std::pair<uint32_t, uint32_t>{0, 0});
    REQUIRE(config.getResizeMode() == ResizeMode::NONE);
    REQUIRE_FALSE(config.getOutputCenter());
}

TEST_CASE("ImageManipConfig getters read a deserialized message") {
    dai::ImageManipConfig config;
    config.setOutputSize(640, 480, ResizeMode::CENTER_CROP)
        .setColormap(dai::Colormap::TURBO)
        .setBackgroundColor(1, 2, 3)
        .setFrameType(dai::ImgFrame::Type::NV12);

    const auto metadata = dai::StreamMessageParser::serializeMetadata(config);
    auto restored = std::dynamic_pointer_cast<dai::ImageManipConfig>(dai::StreamMessageParser::parseMessage(metadata));
    REQUIRE(restored != nullptr);
    REQUIRE(restored->getOutputSize() == std::pair<uint32_t, uint32_t>{640, 480});
    REQUIRE(restored->getResizeMode() == ResizeMode::CENTER_CROP);
    REQUIRE(restored->getColormap() == dai::Colormap::TURBO);
    REQUIRE(restored->getBackgroundColor() == std::array<uint32_t, 3>{1, 2, 3});
    REQUIRE(restored->getFrameType() == dai::ImgFrame::Type::NV12);
}
