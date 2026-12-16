#include <chrono>
#include <cstdlib>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "../../../helpers/replay_test_support.hpp"

namespace {

constexpr int kRpcReadTimeoutMs = 2000;  // Every RPC of this process: a device prepare that takes longer must still start

const bool kShortRpcTimeout = [] {
    ::setenv("DEPTHAI_RPC_READ_TIMEOUT", std::to_string(kRpcReadTimeoutMs).c_str(), 1);
    return true;
}();

std::filesystem::path noisyPngFrames(const std::filesystem::path& dir, int count) {
    std::filesystem::create_directories(dir);
    cv::RNG random(12345);
    for(int index = 0; index < count; ++index) {
        cv::Mat image(1080, 1920, CV_8UC3);
        random.fill(image, cv::RNG::UNIFORM, 0, 256);
        REQUIRE(cv::imwrite((dir / ("cam_" + std::to_string(index) + ".png")).string(), image));
    }
    return dir;
}

double startSeconds(dai::Pipeline& pipeline) {
    const auto started = std::chrono::steady_clock::now();
    pipeline.start();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
}

std::shared_ptr<dai::MessageQueue> addReplay(dai::Pipeline& pipeline, const std::filesystem::path& source, replay_test::DecodeMode mode) {
    auto node = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*node);
    replay_test::setSource(*node, source);
    replay_test::setLoop(*node, false);
    replay_test::setStopPipelineAtEnd(*node, false);
    replay_test::setFps(*node, 0.f);
    replay_test::setDecodeMode(*node, mode);
    replay_test::setSize(*node, 640, 360);
    return node->out.createOutputQueue(8, true);
}
}  // namespace

TEST_CASE("VD2 a device prepare longer than the RPC read timeout still starts", "[replay][device]") {
    REQUIRE(kShortRpcTimeout);
    replay_test::DeviceReplay fx;
    const auto dir = noisyPngFrames(fx.dir.path / "src", 30);
    {
        auto& pipeline = fx.begin();  // Uploads the source, so the timed start below is the device prepare alone
        auto out = addReplay(pipeline, dir, replay_test::DecodeMode::STREAM);
        UNSCOPED_INFO("stream start " << startSeconds(pipeline) << " s");
        CHECK(replay_test::takeFrames(out, 30).size() == 30);
        fx.stop();
    }
    auto& pipeline = fx.begin();
    auto out = addReplay(pipeline, dir, replay_test::DecodeMode::PRE_DECODE);
    const double prepare = startSeconds(pipeline);
    UNSCOPED_INFO("pre-decode start " << prepare << " s, RPC read timeout " << kRpcReadTimeoutMs << " ms");
    CHECK(replay_test::takeFrames(out, 30).size() == 30);
    fx.stop();
    CHECK(prepare * 1000.0 > kRpcReadTimeoutMs);
}
