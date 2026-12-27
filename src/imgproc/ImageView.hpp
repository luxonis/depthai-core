#pragma once

#include <dai_imgproc.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

#include "imgproc/Geometry.hpp"

namespace dai {
namespace imgproc {
enum class Elem : std::uint8_t {
    U8 = DAI_ELEM_U8,
    S8 = DAI_ELEM_S8,
    U16 = DAI_ELEM_U16,
    S16 = DAI_ELEM_S16,
    F16 = DAI_ELEM_F16,
    S32 = DAI_ELEM_S32,
    F32 = DAI_ELEM_F32,
    F64 = DAI_ELEM_F64,
};

std::size_t elemSize(Elem elem);

class ConstImageView {
   public:
    ConstImageView() = default;

    static ConstImageView wrap(const void* data, std::size_t bytes, int width, int height, std::int64_t stride, Elem elem, int channels);

    int width() const {
        return img.width;
    }
    int height() const {
        return img.height;
    }
    Size size() const {
        return {img.width, img.height};
    }
    std::int64_t stride() const {
        return img.stride;
    }
    Elem elem() const {
        return static_cast<Elem>(img.elem);
    }
    int channels() const {
        return img.channels;
    }
    bool empty() const {
        return img.data == nullptr;
    }
    std::size_t rowBytes() const;
    std::size_t spanBytes() const;
    const std::uint8_t* data() const {
        return img.data;
    }
    template <typename T>
    const T* row(int y) const {
        return reinterpret_cast<const T*>(img.data + static_cast<std::int64_t>(y) * img.stride);
    }
    ConstImageView roi(const RectI& rect) const;
    const DaiImage* abi() const {
        return &img;
    }
    void hold(std::shared_ptr<const void> owner) {
        memory = std::move(owner);
    }

   protected:
    DaiImage img{};

   private:
    std::shared_ptr<const void> memory;
};

class ImageView : public ConstImageView {
   public:
    ImageView() = default;

    static ImageView wrap(void* data, std::size_t bytes, int width, int height, std::int64_t stride, Elem elem, int channels);

    std::uint8_t* data() const {
        return img.data;
    }
    template <typename T>
    T* row(int y) const {
        return reinterpret_cast<T*>(img.data + static_cast<std::int64_t>(y) * img.stride);
    }
    ImageView roi(const RectI& rect) const;
};
}  // namespace imgproc
}  // namespace dai
