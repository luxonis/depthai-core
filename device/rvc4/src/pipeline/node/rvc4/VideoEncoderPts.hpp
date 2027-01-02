#pragma once

#include <cstdint>
#include <optional>

#include "depthai/common/Timestamp.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {
namespace gate {

class VideoEncoderPts {
   public:
    explicit VideoEncoderPts(float requestedFrameRate);

    static bool isValidFrameRate(float frameRate);

    std::uint64_t next(const Buffer& frame);

    double getFrameRate() const;

    std::uint64_t getFrameIntervalNs() const;

   private:
    double frameRate;
    std::uint64_t frameIntervalNs;
    std::optional<std::uint64_t> lastPtsNs;
    Timestamp lastTsDevice;
};

}  // namespace gate
}  // namespace dai
