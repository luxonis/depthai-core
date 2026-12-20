#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "depthai/utility/span.hpp"

namespace dai {
namespace utility {

struct H264ParameterSets {
    std::vector<std::uint8_t> sps;
    std::vector<std::uint8_t> pps;
};

class EncodedVideoRecorder {
   public:
    EncodedVideoRecorder();
    ~EncodedVideoRecorder();
    void init(const std::string& filePath, unsigned int width, unsigned int height, double fps, bool mjpeg);
    void setH264ParameterSets(span<const std::uint8_t> sps, span<const std::uint8_t> pps);
    H264ParameterSets copyH264ParameterSets() const;
    static H264ParameterSets peekH264ParameterSets(span<const std::uint8_t> data);
    static bool containsIdr(span<const std::uint8_t> data);
    bool write(span<const uint8_t> data);
    void close();

   private:
    struct State;
    std::unique_ptr<State> state;
};

}  // namespace utility
}  // namespace dai
