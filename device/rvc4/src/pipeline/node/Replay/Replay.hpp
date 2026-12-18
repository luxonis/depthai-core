#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <tuple>

#include "depthai/pipeline/node/host/Replay.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

namespace dai {
namespace gate {

class ReplayVideo : public ::dai::node::ReplayVideo {
   public:
    constexpr static const char* NAME = ::dai::node::ReplayVideo::NAME;

    ReplayVideo();
    explicit ReplayVideo(std::unique_ptr<Properties> props);
    ~ReplayVideo() override;

    bool runOnHost() const override {
        return true;
    }
    void buildStage1() override;
    void run() override;
    void stop() override;

   private:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;
    struct State;
    friend void readMetadata(const std::filesystem::path& path, State& state, int frameCount);
    friend void alignToFrames(State& state, int frameCount);
    friend std::string decodedIdentity(const State& state);
    friend void ensureContentHash(State& state);
    friend void copyDaiFrames(State& state, std::uint64_t nodeId, std::uint64_t token, bool persistent, const std::shared_ptr<spdlog::async_logger>& logger);
    std::unique_ptr<State> state;
};

class ReplayMetadataOnly : public ::dai::node::ReplayMetadataOnly {
   public:
    constexpr static const char* NAME = ::dai::node::ReplayMetadataOnly::NAME;

    ReplayMetadataOnly();
    explicit ReplayMetadataOnly(std::unique_ptr<Properties> props);
    ~ReplayMetadataOnly() override;

    bool runOnHost() const override {
        return true;
    }
    void buildStage1() override;
    void run() override;

   private:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;
    struct State;
    std::unique_ptr<State> state;
};

std::tuple<int, int, double> replayCacheSourceSize(const std::string& absolutePath);

}  // namespace gate
}  // namespace dai
