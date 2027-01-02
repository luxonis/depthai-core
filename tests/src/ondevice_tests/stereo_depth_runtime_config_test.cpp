#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"
#include "stereo_depth_host_frames.hpp"

namespace {

using Config = dai::StereoDepthConfig;
using Align = Config::AlgorithmControl::DepthAlign;
using Filter = Config::PostProcessing::Filter;
namespace hf = stereo_host_frames;

struct Change {
    std::string name;
    std::function<void(Config&)> apply;
    std::function<bool(const Config&)> applied;
};

std::vector<Change> changes() {
    return {
        {"spatial filter",
         [](Config& c) { c.postProcessing.spatialFilter.enable = true; },
         [](const Config& c) { return c.postProcessing.spatialFilter.enable; }},
        {"speckle filter",
         [](Config& c) { c.postProcessing.speckleFilter.enable = true; },
         [](const Config& c) { return c.postProcessing.speckleFilter.enable; }},
        {"median 3x3",
         [](Config& c) { c.setMedianFilter(Config::MedianFilter::KERNEL_3x3); },
         [](const Config& c) { return c.postProcessing.median == Config::MedianFilter::KERNEL_3x3; }},
        {"decimation 2",
         [](Config& c) { c.postProcessing.decimationFilter.decimationFactor = 2; },
         [](const Config& c) { return c.postProcessing.decimationFilter.decimationFactor == 2; }},
        {"brightness filter",
         [](Config& c) { c.postProcessing.brightnessFilter.minBrightness = 60; },
         [](const Config& c) { return c.postProcessing.brightnessFilter.minBrightness == 60; }},
        {"filtering order",
         [](Config& c) {
             c.postProcessing.spatialFilter.enable = true;
             c.postProcessing.decimationFilter.decimationFactor = 2;
             c.postProcessing.filteringOrder = {Filter::SPATIAL, Filter::DECIMATION, Filter::MEDIAN, Filter::SPECKLE, Filter::TEMPORAL};
         },
         [](const Config& c) { return c.postProcessing.filteringOrder[0] == Filter::SPATIAL; }},
        {"confidence threshold", [](Config& c) { c.setConfidenceThreshold(120); }, [](const Config& c) { return c.costMatching.confidenceThreshold == 120; }},
        {"left-right check threshold",
         [](Config& c) { c.setLeftRightCheckThreshold(2); },
         [](const Config& c) { return c.algorithmControl.leftRightCheckThreshold == 2; }},
        {"subpixel fractional bits",
         [](Config& c) { c.setSubpixelFractionalBits(3); },
         [](const Config& c) { return c.algorithmControl.subpixelFractionalBits == 3; }},
    };
}

void softwareChecks(Config& c) {
    c.algorithmControl.enableSwLeftRightCheck = true;
    c.costMatching.enableSwConfidenceThresholding = true;
    c.setLeftRightCheck(true);
    c.setConfidenceThreshold(200);
}

std::size_t nonZero(const std::vector<std::uint16_t>& v) {
    std::size_t n = 0;
    for(const auto x : v) n += x != 0;
    return n;
}

}  // namespace

TEST_CASE("StereoDepth gives the first output again when a runtime config returns to the first settings") {
    const auto all = changes();
    const auto index = GENERATE_COPY(range(std::size_t{0}, all.size()));
    const auto& change = all[index];
    INFO(change.name);
    hf::HostStereo host;
    softwareChecks(*host.stereo->initialConfig);
    host.start();
    const auto pair = hf::shiftedPair(12, 32, 0x2468ACE1u);
    const auto first = host.send(pair);
    Config a = *host.stereo->initialConfig, b = a;
    change.apply(b);
    const auto changed = host.apply(b, pair, change.applied);
    const auto back = host.apply(a, pair, [&](const Config& c) { return !change.applied(c); });
    host.stop();

    CHECK(hf::values(*back.disparity) == hf::values(*first.disparity));
    CHECK(hf::values(*back.depth) == hf::values(*first.depth));
    CHECK(back.disparity->getWidth() == first.disparity->getWidth());
    CHECK(nonZero(hf::values(*changed.disparity)) > 0);
}

TEST_CASE("StereoDepth decimation gives the aligned output size and a transformation of that size") {
    const int factor = GENERATE(1, 2, 3, 4);
    const auto mode = GENERATE(Config::PostProcessing::DecimationFilter::DecimationMode::PIXEL_SKIPPING,
                               Config::PostProcessing::DecimationFilter::DecimationMode::NON_ZERO_MEDIAN,
                               Config::PostProcessing::DecimationFilter::DecimationMode::NON_ZERO_MEAN);
    CAPTURE(factor, mode);
    hf::HostStereo host;
    host.stereo->initialConfig->postProcessing.decimationFilter.decimationFactor = factor;
    host.stereo->initialConfig->postProcessing.decimationFilter.decimationMode = mode;
    host.start();
    const auto out = host.send(hf::shiftedPair(12, 32, 0x2468ACE1u));
    host.stop();

    const auto width = static_cast<unsigned>((hf::width / factor + 15) / 16 * 16), height = static_cast<unsigned>((hf::height / factor + 1) / 2 * 2);
    for(const auto& frame : {out.disparity, out.depth}) {
        CHECK(frame->getWidth() == width);
        CHECK(frame->getHeight() == height);
        CHECK(frame->transformation.getSize() == std::pair<std::size_t, std::size_t>(width, height));
        CHECK(frame->validateTransformations());
    }
}

TEST_CASE("StereoDepth depth is the rectified focal times the baseline over the disparity") {
    const bool filtered = GENERATE(false, true);
    const auto unit = GENERATE(dai::DepthUnit::MILLIMETER, dai::DepthUnit::CENTIMETER);
    CAPTURE(filtered, static_cast<int>(unit));
    hf::HostStereo host;
    host.stereo->initialConfig->setDepthUnit(unit);
    host.stereo->initialConfig->postProcessing.spatialFilter.enable = filtered;
    host.start();
    const auto out = host.send(hf::shiftedPair(12, 32, 0x2468ACE1u));
    host.stop();

    const float focal = out.disparity->transformation.getIntrinsicMatrix()[0][0];
    const double numerator = 0.075 * dai::getLengthUnitMultiplier(unit) * focal * 16.0 * (filtered ? 8.0 : 1.0);
    const auto disparity = hf::values(*out.disparity), depth = hf::values(*out.depth);
    REQUIRE(disparity.size() == depth.size());
    std::size_t checked = 0;
    for(std::size_t i = 0; i < disparity.size(); ++i) {
        if(disparity[i] == 0) {
            REQUIRE(depth[i] == 0);
            continue;
        }
        const double z = numerator / disparity[i];
        if(z >= 65535.0) continue;
        INFO("pixel " << i << ": disparity " << disparity[i] << ", depth " << depth[i] << ", expected " << z);
        REQUIRE(std::abs(depth[i] - z) <= 1.0 + z * 1e-5);
        ++checked;
    }
    CHECK(checked > disparity.size() / 4);
}

TEST_CASE("StereoDepth DSP filters give the CPU output for both alignments, with and without extended disparity") {
    const auto align = GENERATE(Align::RECTIFIED_LEFT, Align::RECTIFIED_RIGHT);
    const bool extended = GENERATE(false, true);
    const bool filtered = GENERATE(false, true);
    CAPTURE(static_cast<int>(align), extended, filtered);
    const auto run = [&](dai::ProcessorType backend) {
        hf::HostStereo host;
        auto& config = *host.stereo->initialConfig;
        softwareChecks(config);
        config.setDepthAlign(align);
        config.setExtendedDisparity(extended);
        config.postProcessing.spatialFilter.enable = filtered;
        config.setFiltersComputeBackend(backend);
        host.start();
        const auto out = host.send(hf::shiftedPair(12, 32, 0x2468ACE1u));
        host.stop();
        return std::make_pair(hf::values(*out.disparity), hf::values(*out.depth));
    };
    const auto cpu = run(dai::ProcessorType::CPU);
    const auto dsp = run(dai::ProcessorType::DSP);
    REQUIRE(nonZero(cpu.second) > 0);
    CHECK(dsp.first == cpu.first);
    CHECK(dsp.second == cpu.second);
}

TEST_CASE("StereoDepth rectified and disparity outputs carry the transformation of the aligned rectified camera") {
    const auto align = GENERATE(Align::RECTIFIED_LEFT, Align::RECTIFIED_RIGHT);
    CAPTURE(static_cast<int>(align));
    hf::HostStereo host;
    host.stereo->initialConfig->setDepthAlign(align);
    auto rectifiedRight = host.stereo->rectifiedRight.createOutputQueue();
    host.start();
    const auto out = host.send(hf::shiftedPair(12, 32, 0x2468ACE1u));
    const auto right = rectifiedRight->get<dai::ImgFrame>();
    host.stop();

    const auto& reference = align == Align::RECTIFIED_LEFT ? out.rectifiedLeft : right;
    CHECK(out.disparity->getInstanceNum() == reference->getInstanceNum());
    CHECK(out.disparity->transformation.getIntrinsicMatrix() == reference->transformation.getIntrinsicMatrix());
    CHECK(out.depth->transformation.getSize() == std::pair<std::size_t, std::size_t>(out.depth->getWidth(), out.depth->getHeight()));
    CHECK(out.rectifiedLeft->transformation.getDistortionCoefficients() == std::vector<float>{});
}
