#include "imgproc/ImageView.hpp"

#include <limits>
#include <stdexcept>
#include <string>

namespace dai {
namespace imgproc {

std::size_t elemSize(Elem elem) {
    switch(elem) {
        case Elem::U8:
        case Elem::S8:
            return 1;
        case Elem::U16:
        case Elem::S16:
        case Elem::F16:
            return 2;
        case Elem::S32:
        case Elem::F32:
            return 4;
        case Elem::F64:
            return 8;
    }
    throw std::runtime_error("imgproc: unknown element type " + std::to_string(static_cast<int>(elem)));
}

std::size_t ConstImageView::rowBytes() const {
    return static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.channels) * elemSize(elem());
}

std::size_t ConstImageView::spanBytes() const {
    return img.height <= 0 ? 0 : static_cast<std::size_t>(img.stride) * static_cast<std::size_t>(img.height - 1) + rowBytes();
}

ConstImageView ConstImageView::wrap(const void* data, std::size_t bytes, int width, int height, std::int64_t stride, Elem elem, int channels) {
    if(data == nullptr) throw std::runtime_error("ImageView: no data");
    if(width <= 0 || height <= 0 || channels <= 0 || channels > std::numeric_limits<std::uint8_t>::max()) {
        throw std::runtime_error("ImageView: invalid size " + std::to_string(width) + "x" + std::to_string(height) + "x" + std::to_string(channels));
    }
    ConstImageView v;
    v.img.data = static_cast<std::uint8_t*>(const_cast<void*>(data));
    v.img.width = width;
    v.img.height = height;
    v.img.stride = stride;
    v.img.elem = static_cast<std::uint8_t>(elem);
    v.img.channels = static_cast<std::uint8_t>(channels);
    if(stride < 0 || (height > 1 && static_cast<std::size_t>(stride) < v.rowBytes())) {
        throw std::runtime_error("ImageView: stride " + std::to_string(stride) + " is smaller than a row of " + std::to_string(v.rowBytes()) + " bytes");
    }
    const std::size_t row = v.rowBytes();
    if(row > bytes || (height > 1 && static_cast<std::size_t>(stride) > (bytes - row) / static_cast<std::size_t>(height - 1))) {
        throw std::runtime_error("ImageView: a buffer of " + std::to_string(bytes) + " bytes is too small for " + std::to_string(height) + " rows of "
                                 + std::to_string(row) + " bytes with stride " + std::to_string(stride));
    }
    return v;
}

ConstImageView ConstImageView::roi(const RectI& rect) const {
    if(rect.empty() || rect.x < 0 || rect.y < 0 || rect.x > img.width - rect.width || rect.y > img.height - rect.height) {
        throw std::runtime_error("ImageView: ROI " + std::to_string(rect.x) + "," + std::to_string(rect.y) + " " + std::to_string(rect.width) + "x"
                                 + std::to_string(rect.height) + " is not inside " + std::to_string(img.width) + "x" + std::to_string(img.height));
    }
    ConstImageView v = *this;
    v.img.data +=
        static_cast<std::int64_t>(rect.y) * img.stride + static_cast<std::int64_t>(rect.x) * img.channels * static_cast<std::int64_t>(elemSize(elem()));
    v.img.width = rect.width;
    v.img.height = rect.height;
    return v;
}

ImageView ImageView::wrap(void* data, std::size_t bytes, int width, int height, std::int64_t stride, Elem elem, int channels) {
    ImageView v;
    static_cast<ConstImageView&>(v) = ConstImageView::wrap(data, bytes, width, height, stride, elem, channels);
    return v;
}

ImageView ImageView::roi(const RectI& rect) const {
    ImageView v;
    static_cast<ConstImageView&>(v) = ConstImageView::roi(rect);
    return v;
}

}  // namespace imgproc
}  // namespace dai
