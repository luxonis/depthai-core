#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "imgproc/Geometry.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Remap.hpp"
#include "imgproc/Resize.hpp"
#include "imgproc/Warp.hpp"

namespace dai {
namespace imgproc {
namespace gpu {
bool available();
bool warmupPlanes();

class Buffer {
   public:
    Buffer() = default;
    static Buffer import(int fd, void* data, std::size_t bytes);
    Buffer(Buffer&& other) noexcept;
    Buffer& operator=(Buffer&& other) noexcept;
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;
    ~Buffer();
    bool empty() const {
        return id == 0;
    }
    std::uint64_t handle() const {
        return id;
    }

   private:
    friend class MapCopy;
    friend class AffineTables;
    friend class ResizeTables;
    friend class DepthTable;
    static Buffer copyOf(const void* data, std::size_t bytes);
    void reset() noexcept;
    std::uint64_t id = 0;
};

class ImportCache {
   public:
    std::shared_ptr<const Buffer> get(const std::shared_ptr<const void>& owner, int fd, void* data, std::size_t bytes);
    std::size_t size() const;

   private:
    struct Entry {
        std::shared_ptr<const Buffer> buffer;
        std::weak_ptr<const void> owner;
        const void* data = nullptr;
        std::size_t bytes = 0;
        int fd = -1;
    };
    mutable std::mutex mutex;
    std::vector<Entry> entries;
};

class MapCopy {
   public:
    MapCopy() = default;
    explicit MapCopy(const FixedMapView& map);
    MapCopy(const FixedMapView& map, std::shared_ptr<const Buffer> memory) : mapView(map), shared(std::move(memory)) {}
    FixedMapView view() const {
        return mapView;
    }
    std::array<const Buffer*, 2> buffers() const {
        if(shared) return {shared.get(), shared.get()};
        return {&xyCopy, &fracCopy};
    }

   private:
    FixedMapView mapView{};
    Buffer xyCopy, fracCopy;
    std::shared_ptr<const Buffer> shared;
};

class AffineTables {
   public:
    AffineTables() = default;
    AffineTables(const Affine& m, Size dst);
    bool fits(const Affine& m, Size dst) const {
        return matrix == m && size.width == dst.width && size.height == dst.height && !tab.empty();
    }
    const Affine& affine() const {
        return matrix;
    }
    const std::vector<std::int32_t>& values() const {
        return tab;
    }
    const Buffer& buffer() const {
        return copy;
    }

   private:
    std::vector<std::int32_t> tab;
    Buffer copy;
    Affine matrix{};
    Size size{};
};

class ResizeTables {
   public:
    ResizeTables() = default;
    explicit ResizeTables(const ResizePlan& source);
    bool fits(const ResizePlan& other) const {
        return !plan.empty() && plan.size() == other.size() && std::equal(other.data(), other.data() + other.size(), plan.data());
    }
    const ResizePlan& resizePlan() const {
        return plan;
    }
    const Buffer& buffer() const {
        return copy;
    }

   private:
    ResizePlan plan;
    Buffer copy;
};

struct In {
    ConstImageView view;
    const Buffer* buffer = nullptr;
    In(const ConstImageView& v, const Buffer* b = nullptr) : view(v), buffer(b) {}  // NOLINT(google-explicit-constructor)
};

struct Out {
    ImageView view;
    const Buffer* buffer = nullptr;
    Out(const ImageView& v, const Buffer* b = nullptr) : view(v), buffer(b) {}  // NOLINT(google-explicit-constructor)
};

struct PlaneJob {
    ConstImageView src;
    const Buffer* srcBuffer = nullptr;
    ImageView dst;
    const Buffer* dstBuffer = nullptr;
    BorderValue value{};
    const AffineTables* warp = nullptr;
    const MapCopy* remap = nullptr;
    const ResizeTables* resize = nullptr;
};
bool planes(const PlaneJob* jobs, std::size_t count);

bool medianBlur(const In& src, const Out& dst, int ksize);

struct DepthChainParams {
    std::int32_t brightMin = 0;
    std::int32_t brightMax = 255;
    std::int32_t scale = 1;
    std::array<std::int32_t, 5> order{};
    std::int32_t median = 0;
    std::int32_t decFactor = 1;
    std::int32_t decMode = 0;
    std::int32_t decWidth = 0;
    std::int32_t decHeight = 0;
    std::int32_t speckleOn = 0;
    std::int32_t speckleRange = 0;
    std::int32_t speckleDiff = 0;
    std::int32_t spatialOn = 0;
    float spatialAlpha = 0.5f;
    std::int32_t spatialDelta = 0;
    std::int32_t spatialIterations = 1;
    std::int32_t spatialRadius = 0;
    std::int32_t temporalOn = 0;
    float temporalAlpha = 0.4f;
    std::int32_t temporalDelta = 0;
    std::int32_t temporalMode = 0;
    std::int32_t temporalIndex = 0;
    std::int32_t rangeMin = 0;
    std::int32_t rangeMax = 65535;
};
static_assert(sizeof(DepthChainParams) == 28 * 4, "DepthChainParams must be the 28 words of DaiDepthChain");

class DepthTable {
   public:
    explicit DepthTable(const std::uint16_t* table);
    const std::uint16_t* values() const {
        return table.data();
    }
    const Buffer& buffer() const {
        return copy;
    }

   private:
    std::vector<std::uint16_t> table;
    Buffer copy;
};

struct DepthState {
    In accumulated;
    In history;
};
struct DepthStateOut {
    Out accumulated;
    Out history;
};

bool depthChain(const DepthChainParams& p,
                const In& disparity,
                const In* reference,
                const Out* disparityOut,
                const Out* depthOut,
                const DepthState& stateIn,
                const DepthStateOut& stateOut,
                const DepthTable* table);

bool vppMask(const In& image, const In* confidence, const Out& mask, int ksize, double textureThreshold, double confidenceThreshold, int morphologyIterations);
}  // namespace gpu
}  // namespace imgproc
}  // namespace dai
