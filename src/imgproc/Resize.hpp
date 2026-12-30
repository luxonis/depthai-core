#pragma once

#include <cstdint>
#include <vector>

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
class ResizePlan {
   public:
    void prepare(Size src, Size dst, Elem elem, int channels, Interp interp);
    void prepare(Size src, double fx, double fy, Elem elem, int channels, Interp interp);
    void prepare(Size src, Size dst, double fx, double fy, double startX, double startY, Elem elem, int channels);
    bool empty() const {
        return words.empty();
    }
    bool sameConfig(const ResizePlan& other) const {
        return !words.empty() && words.size() == other.words.size() && src == other.src && asked == other.asked && dst == other.dst && fx == other.fx
               && fy == other.fy && ox == other.ox && oy == other.oy && elem == other.elem && channels == other.channels && interp == other.interp;
    }
    Size dstSize() const {
        return dst;
    }
    const std::uint32_t* data() const {
        return words.data();
    }
    std::uint32_t size() const {
        return static_cast<std::uint32_t>(words.size());
    }

   private:
    void build(Size srcSize, Size dstSize, double scaleX, double scaleY, double startX, double startY, Elem elemType, int channelCount, Interp interpolation);

    Size src{}, asked{}, dst{};
    Elem elem = Elem::U8;
    int channels = 0;
    Interp interp = Interp::Linear;
    double fx = 0, fy = 0, ox = 0, oy = 0;
    std::vector<std::uint32_t> words;
};

void resize(const ConstImageView& src, const ImageView& dst, Interp interp = Interp::Linear);
void resize(const ResizePlan& plan, const ConstImageView& src, const ImageView& dst);
void paintMask(const ResizePlan& plan, const ConstImageView& prob, const ImageView& mask, std::uint8_t unassigned, std::uint8_t value);
}  // namespace imgproc
}  // namespace dai
