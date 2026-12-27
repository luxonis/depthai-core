#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "depthai/pipeline/node/Rectification.hpp"
#include "imgproc/Gpu.hpp"
#include "imgproc/Remap.hpp"
#include "pipeline/Pool.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/node/RectificationRemapFrame.hpp"
#include "pipeline/node/Warp/rvc4/WarpDispatcherRvc4.hpp"
#include "utilities/AcceleratorMemory.hpp"
#include "utilities/DmaHeapMemory.hpp"

namespace dai {
namespace gate {

class Rectification : public dai::node::Rectification {
    class WarpState {
       public:
        ~WarpState();
        int wait();
        void reset();
        static bool supports(const RemapFrame& frame);
        bool matches(const RemapFrame& frame) const;
        void prepare(const RemapFrame& frame, size_t inputIndex);
        std::shared_ptr<ImgFrame> prepareBuffers(const RemapFrame& frame, size_t inputIndex);
        void runAsync(const RemapFrame& frame, const std::shared_ptr<ImgFrame>& input, size_t inputIndex);
        static void packRows(ImgFrame& output);

       private:
        std::unique_ptr<WarpDispatcher> warp;
        std::array<std::shared_ptr<Pool<ImgFrame>>, 2> outputPools;
        std::array<std::shared_ptr<AcceleratorMemory>, 2> inputStaging;
        uint32_t width = 0, height = 0;  // Input and output size of the initialized warp
        bool pending = false;
        std::array<bool, 2> meshesLoaded{};
    };

    struct GpuState {
        struct Inputs {
            std::array<std::shared_ptr<ImgFrame>, 2> frames;
            std::array<bool, 2> color{};
            std::array<bool, 2> converted{};
        };

        bool ready = false;
        uint64_t mapVersion = 1;
        uint64_t mapsVersion = 0;
        std::array<imgproc::FixedMap, 2> maps;
        std::array<imgproc::gpu::MapCopy, 2> mapCopies;
        imgproc::gpu::ImportCache imports;
        std::array<std::shared_ptr<DmaHeapMemory>, 2> inputBgr, outputBgr;

        std::optional<Inputs> convertInputs(const RemapFrame& left, const RemapFrame& right);
        bool remap(const RemapFrame& left, const RemapFrame& right, const Inputs& inputs);
        void convertOutputs(const RemapFrame& left, const RemapFrame& right, const Inputs& inputs);
    };

    WarpState warp;
    GpuState gpu;
    bool hardwareUnavailable = false;
    bool gpuUnavailable = false;
    bool gpuInputWarned = false;
    static bool hardwareSupportsPair(const RemapFrame& left, const RemapFrame& right);
    void markHardwareUnavailable(const std::string& reason);
    void markGpuUnavailable(const std::string& reason);
    bool gpuReady();

    void remapPairHardware(const RemapFrame& left, const RemapFrame& right);
    bool tryRemapPairHardware(const RemapFrame& left, const RemapFrame& right);
    bool tryRemapPairGpu(const RemapFrame& left, const RemapFrame& right);
    void remapPair(const RemapFrame& left, const RemapFrame& right, bool mapsChanged) override;

   public:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

    constexpr static const char* NAME = node::Rectification::NAME;
    Rectification() : Rectification(std::make_unique<dai::node::Rectification::Properties>()) {}
    Rectification(std::unique_ptr<Properties> props) : dai::node::Rectification(std::move(props)) {}
    bool runOnHost() const override {
        return true;
    }
    void run() override;
};

}  // namespace gate
}  // namespace dai
