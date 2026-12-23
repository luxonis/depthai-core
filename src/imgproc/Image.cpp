#include "imgproc/Image.hpp"

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace dai {
namespace imgproc {
std::unique_ptr<std::uint8_t[]> allocateUninitialized(std::size_t bytes) {
    return std::unique_ptr<std::uint8_t[]>(new std::uint8_t[bytes]);
}

Image::Image(int width, int height, Elem elem, int channels) {
    if(width <= 0 || height <= 0 || channels <= 0) throw std::runtime_error("Image: invalid size " + std::to_string(width) + "x" + std::to_string(height));
    const auto rowBytes = static_cast<std::size_t>(width) * static_cast<std::size_t>(channels) * elemSize(elem);
    if(rowBytes > std::numeric_limits<std::size_t>::max() / static_cast<std::size_t>(height)) throw std::runtime_error("Image: the size is too large");
    const auto bytes = rowBytes * static_cast<std::size_t>(height);
    buffer = allocateUninitialized(bytes);
    v = ImageView::wrap(buffer.get(), bytes, width, height, static_cast<std::int64_t>(rowBytes), elem, channels);
}

namespace {
bool needsCopy(const ConstImageView& view) {
    return !view.empty() && (reinterpret_cast<std::uintptr_t>(view.data()) | static_cast<std::uintptr_t>(view.stride())) % elemSize(view.elem()) != 0;
}

void copyRows(const ConstImageView& src, const ImageView& dst) {
    for(int y = 0; y < src.height(); ++y) std::memcpy(dst.row<std::uint8_t>(y), src.row<std::uint8_t>(y), src.rowBytes());
}
}  // namespace

ImageView ensureImage(Image& image, int width, int height, Elem elem, int channels) {
    const auto view = image.view();
    if(view.empty() || view.width() != width || view.height() != height || view.elem() != elem || view.channels() != channels) {
        image = Image(width, height, elem, channels);
    }
    return image.view();
}

ConstImageView alignedView(const ConstImageView& view, Image& copy) {
    if(!needsCopy(view)) return view;
    const auto aligned = ensureImage(copy, view.width(), view.height(), view.elem(), view.channels());
    copyRows(view, aligned);
    return aligned;
}

AlignedTarget::AlignedTarget(const ImageView& target) : target(target), out(target) {
    if(!needsCopy(target)) return;
    copy = Image(target.width(), target.height(), target.elem(), target.channels());
    out = copy.view();
    copyRows(target, out);
}

void AlignedTarget::commit() const {
    if(out.data() != target.data()) copyRows(out, target);
}

UninitMemory::UninitMemory(std::size_t size) : buffer(allocateUninitialized(size)), size(size), capacity(size) {}

UninitMemory::~UninitMemory() = default;

span<std::uint8_t> UninitMemory::getData() {
    return {buffer.get(), size};
}

span<const std::uint8_t> UninitMemory::getData() const {
    return {buffer.get(), size};
}

std::size_t UninitMemory::getMaxSize() const {
    return capacity;
}

std::size_t UninitMemory::getOffset() const {
    return 0;
}

void UninitMemory::setSize(std::size_t newSize) {
    if(newSize > capacity) {
        auto grown = allocateUninitialized(newSize);
        if(size != 0) std::memcpy(grown.get(), buffer.get(), size);
        std::memset(grown.get() + size, 0, newSize - size);
        buffer = std::move(grown);
        capacity = newSize;
    }
    size = newSize;
}
}  // namespace imgproc
}  // namespace dai
