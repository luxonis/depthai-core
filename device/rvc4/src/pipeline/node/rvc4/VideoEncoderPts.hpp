#pragma once

#include <cstdint>
#include <optional>

#include "depthai/common/Timestamp.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {
namespace gate {

class VideoEncoderPts {
   public:
    explicit VideoEncoderPts(float frameRate);

    std::uint64_t next(const Buffer& frame);

    std::uint64_t getFrameIntervalNs() const;

   private:
    std::uint64_t frameIntervalNs;
    std::optional<std::uint64_t> lastPtsNs;
    Timestamp lastTsDevice;
};

}  // namespace gate
}  // namespace dai
