#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/LensHealthConfig.hpp"
#include "depthai/pipeline/datatype/LensHealthReport.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"
#include "depthai/pipeline/datatype/TrackedFeatures.hpp"
#include "depthai/pipeline/node/LensHealth.hpp"

namespace {

using namespace std::chrono_literals;

std::vector<uint8_t> makeTexturedPixels(std::size_t w, std::size_t h, int shiftX = 0) {
    std::vector<uint8_t> buf(w * h);
    for(std::size_t y = 0; y < h; ++y) {
        for(std::size_t x = 0; x < w; ++x) {
            const int sx = static_cast<int>(x) + shiftX;
            const int checker = (((sx / 4) + static_cast<int>(y / 4)) & 1) ? 210 : 40;
            const int wave = static_cast<int>(25.0 * std::sin(0.35 * static_cast<double>(sx)));
            buf[y * w + x] = static_cast<uint8_t>(std::clamp(checker + wave, 0, 255));
        }
    }
    return buf;
}

std::vector<uint8_t> boxBlur(const std::vector<uint8_t>& src, std::size_t w, std::size_t h, int passes) {
    std::vector<uint8_t> cur = src;
    std::vector<uint8_t> next(w * h);
    for(int p = 0; p < passes; ++p) {
        for(std::size_t y = 0; y < h; ++y) {
            for(std::size_t x = 0; x < w; ++x) {
                int sum = 0;
                int count = 0;
                for(int dy = -2; dy <= 2; ++dy) {
                    const int ny = static_cast<int>(y) + dy;
                    if(ny < 0 || ny >= static_cast<int>(h)) continue;
                    for(int dx = -2; dx <= 2; ++dx) {
                        const int nx = static_cast<int>(x) + dx;
                        if(nx < 0 || nx >= static_cast<int>(w)) continue;
                        sum += cur[static_cast<std::size_t>(ny) * w + static_cast<std::size_t>(nx)];
                        ++count;
                    }
                }
                next[y * w + x] = static_cast<uint8_t>(sum / count);
            }
        }
        cur.swap(next);
    }
    return cur;
}

std::shared_ptr<dai::ImgFrame> makeGrayFrame(std::size_t w,
                                             std::size_t h,
                                             const std::vector<uint8_t>& pixels,
                                             dai::ImgFrame::Type type = dai::ImgFrame::Type::GRAY8,
                                             std::uint32_t seq = 1,
                                             bool padded = false) {
    auto frame = std::make_shared<dai::ImgFrame>();
    const std::size_t stride = padded ? (w + 17) : w;
    const std::size_t offset = padded ? 13 : 0;
    frame->setSize(static_cast<unsigned int>(w), static_cast<unsigned int>(h)).setType(type).setStride(static_cast<unsigned int>(stride));
    frame->fb.p1Offset = static_cast<unsigned int>(offset);
    std::vector<uint8_t> storage(offset + stride * h, 0x5A);
    for(std::size_t y = 0; y < h; ++y) {
        std::memcpy(storage.data() + offset + y * stride, pixels.data() + y * w, w);
    }
    frame->setData(std::move(storage));
    frame->setSequenceNum(seq);
    return frame;
}

std::shared_ptr<dai::ImgFrame> makeDepthFrame(std::size_t w, std::size_t h, float validFraction, bool padded = false) {
    auto frame = std::make_shared<dai::ImgFrame>();
    const std::size_t stride = padded ? (w * 2 + 11) : (w * 2);
    const std::size_t offset = padded ? 7 : 0;
    frame->setSize(static_cast<unsigned int>(w), static_cast<unsigned int>(h)).setType(dai::ImgFrame::Type::RAW16).setStride(static_cast<unsigned int>(stride));
    frame->fb.p1Offset = static_cast<unsigned int>(offset);
    std::vector<uint8_t> storage(offset + stride * h, 0);
    const std::size_t validRows = static_cast<std::size_t>(std::round(static_cast<double>(h) * validFraction));
    for(std::size_t y = 0; y < validRows; ++y) {
        uint8_t* row = storage.data() + offset + y * stride;
        for(std::size_t x = 0; x < w; ++x) {
            const uint16_t depthMm = 1500;
            std::memcpy(row + x * sizeof(uint16_t), &depthMm, sizeof(depthMm));
        }
    }
    frame->setData(std::move(storage));
    return frame;
}

std::shared_ptr<dai::TrackedFeatures> makeFeatures(int offsetX, uint32_t age = 5) {
    auto msg = std::make_shared<dai::TrackedFeatures>();
    for(uint32_t id = 0; id < 12; ++id) {
        dai::TrackedFeature f;
        f.id = id;
        f.age = age;
        f.position = dai::Point2f(static_cast<float>(20 + id * 10 + offsetX), 40.0f);
        msg->trackedFeatures.push_back(f);
    }
    return msg;
}

std::shared_ptr<dai::LensHealthReport> runSingleFrame(const std::shared_ptr<dai::ImgFrame>& frame, const dai::LensHealthConfig& cfg = dai::LensHealthConfig{}) {
    dai::Pipeline pipeline(false);
    auto node = pipeline.create<dai::node::LensHealth>();
    *node->initialConfig = cfg;
    auto inImg = node->inputImage.createInputQueue();
    auto out = node->out.createOutputQueue();
    pipeline.start();
    inImg->send(frame);
    bool timedOut = false;
    auto report = out->get<dai::LensHealthReport>(3s, timedOut);
    pipeline.stop();
    pipeline.wait();
    REQUIRE_FALSE(timedOut);
    REQUIRE(report != nullptr);
    return report;
}

void stampSmudge(std::vector<uint8_t>& pixels, std::size_t w, std::size_t h, std::size_t tileX, std::size_t tileY) {
    const std::size_t x0 = (tileX * w) / 8;
    const std::size_t x1 = ((tileX + 1) * w) / 8;
    const std::size_t y0 = (tileY * h) / 8;
    const std::size_t y1 = ((tileY + 1) * h) / 8;
    for(std::size_t y = y0; y < y1; ++y) {
        for(std::size_t x = x0; x < x1; ++x) {
            pixels[y * w + x] = 128;
        }
    }
}

}  // namespace

TEST_CASE("LensHealth classifies sharp, blurry, glare, dark, and occluded frames", "[LensHealth][onhost]") {
    constexpr std::size_t W = 160;
    constexpr std::size_t H = 120;
    const auto sharpPixels = makeTexturedPixels(W, H);

    auto sharp = runSingleFrame(makeGrayFrame(W, H, sharpPixels, dai::ImgFrame::Type::GRAY8, 7));
    REQUIRE(sharp->getSequenceNum() == 7);
    REQUIRE(sharp->status == dai::LensHealthReport::Status::OK);
    REQUIRE_FALSE(sharp->isBlurry);
    REQUIRE_FALSE(sharp->hasGlare);
    REQUIRE_FALSE(sharp->isDark);
    REQUIRE_FALSE(sharp->isOccluded);
    REQUIRE_FALSE(sharp->hasDirt);
    REQUIRE_FALSE(sharp->stereoDegraded);
    REQUIRE_FALSE(sharp->stereoValidFraction.has_value());
    REQUIRE_FALSE(sharp->stereoMeanConfidence.has_value());

    const auto blurredPixels = boxBlur(sharpPixels, W, H, 6);
    auto blurry = runSingleFrame(makeGrayFrame(W, H, blurredPixels));
    REQUIRE(blurry->isBlurry);
    REQUIRE(blurry->sharpnessScore < sharp->sharpnessScore);
    REQUIRE(blurry->status == dai::LensHealthReport::Status::WARNING);

    std::vector<uint8_t> white(W * H, 255);
    auto glare = runSingleFrame(makeGrayFrame(W, H, white));
    REQUIRE(glare->hasGlare);
    REQUIRE(glare->glareFraction == Catch::Approx(1.0f));
    REQUIRE(glare->isOccluded);
    REQUIRE(glare->status == dai::LensHealthReport::Status::DEGRADED);

    std::vector<uint8_t> black(W * H, 0);
    auto dark = runSingleFrame(makeGrayFrame(W, H, black));
    REQUIRE(dark->isDark);
    REQUIRE(dark->darkFraction == Catch::Approx(1.0f));
    REQUIRE(dark->isOccluded);
    REQUIRE(dark->status == dai::LensHealthReport::Status::DEGRADED);

    std::vector<uint8_t> flat(W * H, 128);
    auto occluded = runSingleFrame(makeGrayFrame(W, H, flat));
    REQUIRE_FALSE(occluded->isDark);
    REQUIRE_FALSE(occluded->hasGlare);
    REQUIRE(occluded->isOccluded);
    REQUIRE(occluded->status == dai::LensHealthReport::Status::DEGRADED);
}

TEST_CASE("LensHealth handles padded NV12 Y-plane identically to packed GRAY8", "[LensHealth][onhost]") {
    constexpr std::size_t W = 160;
    constexpr std::size_t H = 120;
    const auto pixels = makeTexturedPixels(W, H);
    auto packed = runSingleFrame(makeGrayFrame(W, H, pixels, dai::ImgFrame::Type::GRAY8, 1, false));
    auto paddedNv12 = runSingleFrame(makeGrayFrame(W, H, pixels, dai::ImgFrame::Type::NV12, 1, true));
    REQUIRE(paddedNv12->sharpnessScore == Catch::Approx(packed->sharpnessScore));
    REQUIRE(paddedNv12->intensityStdDev == Catch::Approx(packed->intensityStdDev));
    REQUIRE(paddedNv12->glareFraction == Catch::Approx(packed->glareFraction));
    REQUIRE(paddedNv12->darkFraction == Catch::Approx(packed->darkFraction));
}

TEST_CASE("LensHealth detects persistent dirt only during ego-motion", "[LensHealth][onhost]") {
    constexpr std::size_t W = 160;
    constexpr std::size_t H = 120;
    constexpr std::uint32_t persistence = 5;

    auto runSequence = [&](bool connectFeatures, int motionStep) {
        dai::Pipeline pipeline(false);
        auto node = pipeline.create<dai::node::LensHealth>();
        node->initialConfig->dirtPersistenceFrames = persistence;
        node->initialConfig->minEgoMotionPx = 1.5f;
        node->initialConfig->blurThreshold = 1.0f;
        auto inImg = node->inputImage.createInputQueue();
        auto inFeat = connectFeatures ? node->inputFeatures.createInputQueue() : nullptr;
        auto out = node->out.createOutputQueue();
        pipeline.start();

        std::shared_ptr<dai::LensHealthReport> last;
        const int frames = static_cast<int>(persistence) + 6;
        for(int i = 0; i < frames; ++i) {
            auto pixels = makeTexturedPixels(W, H, i * motionStep);
            stampSmudge(pixels, W, H, 2, 2);
            if(inFeat) inFeat->send(makeFeatures(i * motionStep));
            inImg->send(makeGrayFrame(W, H, pixels, dai::ImgFrame::Type::GRAY8, static_cast<uint32_t>(i)));
            bool timedOut = false;
            last = out->get<dai::LensHealthReport>(3s, timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(last != nullptr);
        }
        pipeline.stop();
        pipeline.wait();
        return last;
    };

    auto movingWithFeatures = runSequence(true, 6);
    REQUIRE(movingWithFeatures->hasDirt);
    REQUIRE(movingWithFeatures->dirtScore == Catch::Approx(1.0f));
    REQUIRE(movingWithFeatures->dirtTileX.has_value());
    REQUIRE(movingWithFeatures->dirtTileY.has_value());
    REQUIRE(*movingWithFeatures->dirtTileX == 2);
    REQUIRE(*movingWithFeatures->dirtTileY == 2);
    REQUIRE(movingWithFeatures->processingTimeMs >= 0.0f);
    REQUIRE(std::isfinite(movingWithFeatures->processingTimeMs));
    REQUIRE(movingWithFeatures->status == dai::LensHealthReport::Status::DEGRADED);

    auto stationaryWithFeatures = runSequence(true, 0);
    REQUIRE_FALSE(stationaryWithFeatures->hasDirt);
    REQUIRE(stationaryWithFeatures->dirtScore == Catch::Approx(0.0f));
    REQUIRE_FALSE(stationaryWithFeatures->dirtTileX.has_value());
    REQUIRE_FALSE(stationaryWithFeatures->dirtTileY.has_value());

    auto movingWithoutFeatures = runSequence(false, 6);
    REQUIRE_FALSE(movingWithoutFeatures->hasDirt);
    REQUIRE(movingWithoutFeatures->dirtScore == Catch::Approx(0.0f));
}

TEST_CASE("LensHealth monitors stereo depth valid fraction and confidence", "[LensHealth][onhost]") {
    constexpr std::size_t W = 160;
    constexpr std::size_t H = 120;
    const auto sharpPixels = makeTexturedPixels(W, H);

    dai::Pipeline pipeline(false);
    auto node = pipeline.create<dai::node::LensHealth>();
    node->initialConfig->minStereoValidFraction = 0.25f;
    node->initialConfig->minStereoMeanConfidence = 0.30f;
    auto inImg = node->inputImage.createInputQueue();
    auto inDepth = node->inputDepth.createInputQueue();
    auto inConf = node->inputConfidence.createInputQueue();
    auto out = node->out.createOutputQueue();
    pipeline.start();

    // Low valid fraction & low confidence with padded RAW16 storage.
    inDepth->send(makeDepthFrame(W, H, 0.05f, true));
    inConf->send(makeGrayFrame(W, H, std::vector<uint8_t>(W * H, 20), dai::ImgFrame::Type::RAW8));
    inImg->send(makeGrayFrame(W, H, sharpPixels));
    bool timedOut = false;
    auto bad = out->get<dai::LensHealthReport>(3s, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(bad->stereoValidFraction.has_value());
    REQUIRE(*bad->stereoValidFraction < 0.25f);
    REQUIRE(bad->stereoMeanConfidence.has_value());
    REQUIRE(*bad->stereoMeanConfidence < 0.30f);
    REQUIRE(bad->stereoDegraded);
    REQUIRE(bad->status == dai::LensHealthReport::Status::DEGRADED);

    // Healthy depth & confidence.
    inDepth->send(makeDepthFrame(W, H, 0.85f, false));
    inConf->send(makeGrayFrame(W, H, std::vector<uint8_t>(W * H, 200), dai::ImgFrame::Type::RAW8));
    inImg->send(makeGrayFrame(W, H, sharpPixels, dai::ImgFrame::Type::GRAY8, 2));
    auto good = out->get<dai::LensHealthReport>(3s, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(*good->stereoValidFraction > 0.7f);
    REQUIRE(*good->stereoMeanConfidence > 0.7f);
    REQUIRE_FALSE(good->stereoDegraded);
    REQUIRE(good->status == dai::LensHealthReport::Status::OK);

    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("LensHealth respects processEveryNFrames while forwarding passthrough", "[LensHealth][onhost]") {
    constexpr std::size_t W = 80;
    constexpr std::size_t H = 60;
    const auto sharpPixels = makeTexturedPixels(W, H);

    dai::Pipeline pipeline(false);
    auto node = pipeline.create<dai::node::LensHealth>();
    node->initialConfig->processEveryNFrames = 3;
    auto inImg = node->inputImage.createInputQueue();
    auto out = node->out.createOutputQueue();
    auto pass = node->passthrough.createOutputQueue();
    pipeline.start();

    int passCount = 0;
    for(uint32_t i = 0; i < 6; ++i) {
        inImg->send(makeGrayFrame(W, H, sharpPixels, dai::ImgFrame::Type::GRAY8, i));
        bool timedOut = false;
        auto frame = pass->get<dai::ImgFrame>(3s, timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(frame != nullptr);
        ++passCount;
    }
    REQUIRE(passCount == 6);

    bool timedOut = false;
    auto r0 = out->get<dai::LensHealthReport>(3s, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(r0->getSequenceNum() == 0);
    auto r3 = out->get<dai::LensHealthReport>(3s, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(r3->getSequenceNum() == 3);
    REQUIRE_FALSE(out->has());

    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("LensHealth datatypes roundtrip through StreamMessageParser and validate config", "[LensHealth][onhost]") {
    dai::LensHealthConfig cfg;
    cfg.analysisWidth = 256;
    cfg.processEveryNFrames = 4;
    cfg.blurThreshold = 55.5f;
    cfg.minStereoMeanConfidence = 0.4f;
    REQUIRE(cfg.validate());

    auto cfgMeta = dai::StreamMessageParser::serializeMetadata(cfg);
    auto cfgRestored = std::dynamic_pointer_cast<dai::LensHealthConfig>(dai::StreamMessageParser::parseMessage(cfgMeta));
    REQUIRE(cfgRestored != nullptr);
    REQUIRE(cfgRestored->analysisWidth == 256);
    REQUIRE(cfgRestored->processEveryNFrames == 4);
    REQUIRE(cfgRestored->blurThreshold == Catch::Approx(55.5f));
    REQUIRE(cfgRestored->minStereoMeanConfidence == Catch::Approx(0.4f));

    dai::LensHealthConfig bad;
    bad.analysisWidth = 0;
    REQUIRE_FALSE(bad.validate());
    bad = dai::LensHealthConfig{};
    bad.darkPixelThreshold = 200;
    bad.glarePixelThreshold = 100;
    REQUIRE_FALSE(bad.validate());
    bad = dai::LensHealthConfig{};
    bad.glareFractionThreshold = 1.5f;
    REQUIRE_FALSE(bad.validate());
    bad = dai::LensHealthConfig{};
    bad.blurThreshold = std::numeric_limits<float>::quiet_NaN();
    REQUIRE_FALSE(bad.validate());

    dai::LensHealthReport report;
    report.sharpnessScore = 123.4f;
    report.stereoValidFraction = 0.65f;
    report.stereoMeanConfidence = std::nullopt;
    report.hasDirt = true;
    report.dirtTileX = 2;
    report.dirtTileY = 3;
    report.processingTimeMs = 0.37f;
    report.status = dai::LensHealthReport::Status::DEGRADED;
    auto repMeta = dai::StreamMessageParser::serializeMetadata(report);
    auto repRestored = std::dynamic_pointer_cast<dai::LensHealthReport>(dai::StreamMessageParser::parseMessage(repMeta));
    REQUIRE(repRestored != nullptr);
    REQUIRE(repRestored->sharpnessScore == Catch::Approx(123.4f));
    REQUIRE(repRestored->stereoValidFraction.has_value());
    REQUIRE(*repRestored->stereoValidFraction == Catch::Approx(0.65f));
    REQUIRE_FALSE(repRestored->stereoMeanConfidence.has_value());
    REQUIRE(repRestored->hasDirt);
    REQUIRE(repRestored->dirtTileX.has_value());
    REQUIRE(*repRestored->dirtTileX == 2);
    REQUIRE(repRestored->dirtTileY.has_value());
    REQUIRE(*repRestored->dirtTileY == 3);
    REQUIRE(repRestored->processingTimeMs == Catch::Approx(0.37f));
    REQUIRE(repRestored->status == dai::LensHealthReport::Status::DEGRADED);
}
