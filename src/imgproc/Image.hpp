#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

#include "depthai/utility/Memory.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
std::unique_ptr<std::uint8_t[]> allocateUninitialized(std::size_t bytes);

class Image {
   public:
    Image() = default;
    Image(int width, int height, Elem elem, int channels);
    ~Image() = default;
    Image(const Image&) = delete;
    Image& operator=(const Image&) = delete;
    Image(Image&& other) noexcept : buffer(std::move(other.buffer)), v(std::exchange(other.v, {})) {}
    Image& operator=(Image&& other) noexcept {
        if(this != &other) {
            buffer = std::move(other.buffer);
            v = std::exchange(other.v, {});
        }
        return *this;
    }

    ImageView view() {
        return v;
    }
    ConstImageView view() const {
        return v;
    }
    int width() const {
        return v.width();
    }
    int height() const {
        return v.height();
    }

   private:
    std::unique_ptr<std::uint8_t[]> buffer;
    ImageView v;
};

ImageView ensureImage(Image& image, int width, int height, Elem elem, int channels);

ConstImageView alignedView(const ConstImageView& view, Image& copy);

class AlignedTarget {
   public:
    explicit AlignedTarget(const ImageView& target);
    const ImageView& view() const {
        return out;
    }
    void commit() const;

   private:
    ImageView target;
    Image copy;
    ImageView out;
};

class UninitMemory : public Memory {
   public:
    explicit UninitMemory(std::size_t size);
    ~UninitMemory() override;
    span<std::uint8_t> getData() override;
    span<const std::uint8_t> getData() const override;
    std::size_t getMaxSize() const override;
    std::size_t getOffset() const override;
    void setSize(std::size_t size) override;

   private:
    std::unique_ptr<std::uint8_t[]> buffer;
    std::size_t size;
    std::size_t capacity;
};
}  // namespace imgproc
}  // namespace dai
