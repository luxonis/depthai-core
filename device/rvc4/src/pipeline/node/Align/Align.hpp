#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/pipeline/datatype/AlignConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/node/Align.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Remap.hpp"
#include "pipeline/Pool.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/utilities/Alignment/FrameRemap.hpp"
#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"

namespace dai {
namespace gate {

class Align : public ::dai::node::Align {
   public:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

    constexpr static const char* NAME = node::Align::NAME;
    Align() : Align(std::make_unique<dai::node::Align::Properties>()) {}
    Align(std::unique_ptr<Properties> props) : dai::node::Align(std::move(props)) {
        initialConfig = std::make_shared<AlignConfig>(properties.initialConfig);  // Keeps deserialized settings: getProperties() serializes initialConfig again
    }
    bool runOnHost() const override {
        return true;
    }
    void run() override;

   private:
    static const bool PRINT_DEBUG;

    struct FramePools {
        std::shared_ptr<Pool<ImgFrame>> intermediate, output;
        uint32_t intermediateFrameSize = 0;
        uint32_t outputFrameSize = 0;
    };

    using FloatMaps = std::array<imgproc::Image, 4>;

    struct RemapMaps {
        imgproc::Interp interp;
        imgproc::BorderValue border;
        FloatMaps floats;
        detail::FrameMap rectify, align;
    };

    struct ComposedGather {
        imgproc::Size source;
        int pitch;
        int channels;
        bool chroma;
        imgproc::GatherMap map;
    };

    std::shared_ptr<ImgFrame> alignImgFrame(std::shared_ptr<ImgFrame> inputImg,
                                            const imgproc::BorderValue& borderColor = {},
                                            imgproc::Interp interpolation = imgproc::Interp::Nearest,
                                            FramePools* depthFollowerPools = nullptr);
    std::shared_ptr<MessageGroup> alignGroup(MessageGroup& group, const std::shared_ptr<ImgFrame>& depth, bool& warnedAboutDistortion);
    FramePools& groupEntryPools(const std::string& name, ImgFrame::Type type);
    bool gathersThroughGroupDepth(ImgFrame::Type type, imgproc::Interp interpolation) const;
    const std::vector<int32_t>& groupRectifiedFrameOffsets(std::ptrdiff_t frameStride);
    const std::vector<int32_t>& groupSourceOffsets(const detail::ShiftedSourceLookup<int32_t>& lookup, std::ptrdiff_t frameStride);
    void gatherShiftedFrame(ImgFrame& input, ImgFrame& output);
    void shiftRectifiedFrame(ImgFrame& input, ImgFrame& output, const imgproc::BorderValue& border);
    FloatMaps& floatMaps();
    RemapMaps& frameMaps(imgproc::Interp interpolation, const imgproc::BorderValue& border);
    imgproc::GatherMapView composedGather(const imgproc::ConstImageView& source, bool chroma);
    void gatherComposed(ImgFrame& input, ImgFrame& output, const imgproc::BorderValue& border);
    imgproc::Interp frameInterpolation(ImgFrame::Type type) const;

    std::pair<bool, std::string> allocatePools(int width, int height, int alignWidth, int alignHeight, ImgFrame::Type inputFrameType);
    void extractCalibrationData(const dai::ImgTransformation& inputTransformation,
                                const dai::ImgTransformation& alignToTransformation,
                                int inputWidth,
                                int inputHeight);
    ImgTransformation extractTransformationFromBuffer(const std::shared_ptr<Buffer>& buffer);

    std::shared_ptr<Buffer> alignInputMsg(const std::shared_ptr<Buffer>& inputMsg, bool& warnedAboutDistortion);

    std::pair<int, int> alignOutputSize() const;
    void updateMaps();
    void setupRemappingParameters(std::shared_ptr<Buffer>& inputMsg);

    void refreshTransformations(std::shared_ptr<Buffer> inputMsg, std::shared_ptr<Buffer> alignToMsg, bool inputFromGroup);

    bool calibrationSet = false;
    bool mapsBuilt = false;  // Maps were built at least once; later rebuilds are logged.

    std::array<std::array<float, 3>, 3> depthSourceIntrinsics;
    std::array<std::array<float, 3>, 3> alignSourceIntrinsics;
    std::array<std::array<float, 4>, 4> depthToAlignExtrinsics;

    dai::ImgTransformation currentInputTransformation;
    dai::ImgTransformation currentAlignToTransformation;

    bool allocated = false;
    uint32_t allocatedIntermediateFrameSize = 0;
    uint32_t allocatedOutputFrameSize = 0;

    ImgFrame::Type inputFrameType = ImgFrame::Type::NONE;

    std::shared_ptr<Pool<ImgFrame>> up_plgWarpPool1, up_plgWarpPool2;

    imgproc::Size rectifiedSize;
    std::function<FloatMaps()> makeFloatMaps;
    FloatMaps messageFloatMaps;
    std::vector<RemapMaps> remapMaps;
    std::vector<ComposedGather> composedGathers;

    std::vector<float> rectifiedRayZ;
    std::vector<float> alignedDepthScales;
    float alignedDepthOffset = 0.0f;
    bool degenerateStereoTransform = false;

    uint16_t staticDepthPlane = 0;

    std::array<float, detail::kDepthShiftLutSize> depthShiftLut{};  // Class member, so it lives on the heap with the node.
    imgproc::GatherMap rectifiedOffsets, alignedOffsets;
    imgproc::Image shiftedDepth;
    std::int64_t cachedInputStride = -1;
    bool depthCachesDirty = true;

    bool inputIsGroup = false;
    bool groupDepthShifted = false;
    imgproc::Image groupDepthShiftSources;
    imgproc::Image groupShiftOffsets3;
    bool groupShiftOffsets3Valid = false;
    std::unordered_map<std::ptrdiff_t, std::vector<int32_t>> rectifiedFrameOffsetsByStride;
    size_t groupGatheredFrames = 0;
    std::vector<int32_t> groupOffsets;
    std::optional<std::ptrdiff_t> groupSourceStride;
    std::unordered_map<std::string, FramePools> groupPools;
};

}  // namespace gate
}  // namespace dai
