#include "imgproc/Gpu.hpp"

#include <dai_imgproc.h>

#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

#include "imgproc/Arith.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Depth.hpp"
#include "imgproc/Filter.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Region.hpp"
#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {
namespace gpu {
namespace {
std::uint64_t idOf(const Buffer* b) {
    return b != nullptr ? b->handle() : 0;
}

DaiImage none() {
    return {};
}
}  // namespace

bool available() {
    std::int32_t ok = 0;
    check(dai_gpu_available(&ok), "available");
    return ok != 0;
}

bool warmupPlanes() {
    std::int32_t ok = 0;
    check(dai_gpu_warmup_planes(&ok), "warmupPlanes");
    return ok != 0;
}

Buffer Buffer::import(int fd, void* data, std::size_t bytes) {
    Buffer b;
    if(dai_gpu_import(fd, static_cast<std::uint8_t*>(data), bytes, 0, &b.id) != 0) return Buffer();
    return b;
}

Buffer Buffer::copyOf(const void* data, std::size_t bytes) {
    Buffer b;
    if(dai_gpu_import(-1, static_cast<std::uint8_t*>(const_cast<void*>(data)), bytes, 1, &b.id) != 0) return Buffer();
    return b;
}

Buffer::Buffer(Buffer&& other) noexcept : id(std::exchange(other.id, 0)) {}

Buffer& Buffer::operator=(Buffer&& other) noexcept {
    if(this != &other) {
        reset();
        id = std::exchange(other.id, 0);
    }
    return *this;
}

Buffer::~Buffer() {
    reset();
}

void Buffer::reset() noexcept {
    if(id != 0) dai_gpu_release(id);
    id = 0;
}

std::shared_ptr<const Buffer> ImportCache::get(const std::shared_ptr<const void>& owner, int fd, void* data, std::size_t bytes) {
    std::lock_guard<std::mutex> lock(mutex);
    entries.erase(std::remove_if(entries.begin(), entries.end(), [](const Entry& e) { return e.owner.expired(); }), entries.end());
    for(const auto& e : entries) {
        if(!e.owner.owner_before(owner) && !owner.owner_before(e.owner) && e.data == data && e.bytes == bytes && e.fd == fd) return e.buffer;
    }
    auto b = std::make_shared<const Buffer>(Buffer::import(fd, data, bytes));
    if(!b->empty()) entries.push_back({b, owner, data, bytes, fd});
    return b;
}

std::size_t ImportCache::size() const {
    std::lock_guard<std::mutex> lock(mutex);
    return entries.size();
}

MapCopy::MapCopy(const FixedMapView& map)
    : mapView(map), xyCopy(Buffer::copyOf(map.xy.data(), map.xy.spanBytes())), fracCopy(Buffer::copyOf(map.frac.data(), map.frac.spanBytes())) {}

AffineTables::AffineTables(const Affine& m, Size dst)
    : tab(2 * static_cast<std::size_t>(std::max(dst.width, 0)) + 2 * static_cast<std::size_t>(std::max(dst.height, 0))), matrix(m), size(dst) {
    check(dai_gpu_affine_tables(m.data(), dst.width, dst.height, tab.data()), "AffineTables");
    copy = Buffer::copyOf(tab.data(), tab.size() * sizeof(std::int32_t));
}

ResizeTables::ResizeTables(const ResizePlan& source)
    : plan(source), copy(plan.size() > 12 ? Buffer::copyOf(plan.data(), plan.size() * sizeof(std::uint32_t)) : Buffer()) {}

DepthTable::DepthTable(const std::uint16_t* values)
    : table(values, values + depthTableSize), copy(Buffer::copyOf(table.data(), table.size() * sizeof(std::uint16_t))) {}

bool planes(const PlaneJob* jobs, std::size_t count) {
    const auto onGpu = [&]() {
        constexpr std::size_t STACK = 4;
        std::array<std::int32_t, STACK> kindsStack{};
        std::array<DaiImage, STACK> srcsStack{}, dstsStack{};
        std::array<DaiImage, 2 * STACK> mapsStack{};
        std::array<std::uint64_t, STACK> sbStack{}, dbStack{}, auxStack{}, auxBufsStack{};
        std::array<std::uint64_t, 2 * STACK> mbStack{};
        std::array<std::uint32_t, STACK> auxLensStack{};
        std::array<double, 4 * STACK> valuesStack{};
        std::array<std::int32_t, 2 * STACK> offsetsStack{};

        std::vector<std::int32_t> kindsVec, offsetsVec;
        std::vector<DaiImage> srcsVec, dstsVec, mapsVec;
        std::vector<std::uint64_t> sbVec, dbVec, mbVec, auxVec, auxBufsVec;
        std::vector<std::uint32_t> auxLensVec;
        std::vector<double> valuesVec;

        std::int32_t* kinds = kindsStack.data();
        DaiImage* srcs = srcsStack.data();
        DaiImage* dsts = dstsStack.data();
        DaiImage* maps = mapsStack.data();
        std::uint64_t* sb = sbStack.data();
        std::uint64_t* db = dbStack.data();
        std::uint64_t* mb = mbStack.data();
        std::uint64_t* aux = auxStack.data();
        std::uint32_t* auxLens = auxLensStack.data();
        std::uint64_t* auxBufs = auxBufsStack.data();
        double* values = valuesStack.data();
        std::int32_t* offsets = offsetsStack.data();

        if(count > STACK) {
            kindsVec.resize(count);
            srcsVec.resize(count);
            dstsVec.resize(count);
            mapsVec.resize(2 * count);
            sbVec.resize(count);
            dbVec.resize(count);
            mbVec.resize(2 * count);
            auxVec.resize(count);
            auxLensVec.resize(count);
            auxBufsVec.resize(count);
            valuesVec.resize(4 * count);
            offsetsVec.resize(2 * count);
            kinds = kindsVec.data();
            srcs = srcsVec.data();
            dsts = dstsVec.data();
            maps = mapsVec.data();
            sb = sbVec.data();
            db = dbVec.data();
            mb = mbVec.data();
            aux = auxVec.data();
            auxLens = auxLensVec.data();
            auxBufs = auxBufsVec.data();
            values = valuesVec.data();
            offsets = offsetsVec.data();
        }
        for(std::size_t i = 0; i < count; ++i) {
            const auto& j = jobs[i];
            srcs[i] = *j.src.abi();
            dsts[i] = *j.dst.abi();
            sb[i] = idOf(j.srcBuffer);
            db[i] = idOf(j.dstBuffer);
            std::copy(j.value.begin(), j.value.end(), values + 4 * i);
            offsets[2 * i] = j.dstOffsetX;
            offsets[2 * i + 1] = j.dstOffsetY;
            if(j.warp != nullptr) {
                kinds[i] = 0;
                aux[i] = reinterpret_cast<std::uintptr_t>(j.warp->values().data());
                auxLens[i] = static_cast<std::uint32_t>(j.warp->values().size());
                auxBufs[i] = j.warp->buffer().handle();
            } else if(j.remap != nullptr) {
                kinds[i] = 1;
                maps[2 * i] = *j.remap->view().xy.abi();
                maps[2 * i + 1] = *j.remap->view().frac.abi();
                mb[2 * i] = idOf(j.remap->buffers()[0]);
                mb[2 * i + 1] = idOf(j.remap->buffers()[1]);
            } else if(j.resize != nullptr) {
                kinds[i] = 2;
                aux[i] = reinterpret_cast<std::uintptr_t>(j.resize->resizePlan().data());
                auxLens[i] = j.resize->resizePlan().size();
                auxBufs[i] = j.resize->buffer().handle();
            } else {
                throw std::runtime_error("dai::imgproc::gpu::planes: a plane without warp, remap or resize");
            }
        }
        return dai_gpu_planes(static_cast<std::int32_t>(count), kinds, srcs, sb, dsts, db, maps, mb, aux, auxLens, auxBufs, values, offsets);
    };
    if(count > 0 && onGpu() == 0) return true;
    for(std::size_t i = 0; i < count; ++i) {
        const auto& j = jobs[i];
        if(j.warp != nullptr) {
            remapLinear(j.src, j.dst, warpAffineMap(j.dst.size(), j.warp->affine()).view(), Border::Constant, j.value);
        } else if(j.resize != nullptr) {
            const auto& plan = j.resize->resizePlan();
            const auto cw = plan.dstSize().width;
            const auto ch = plan.dstSize().height;
            const bool hasBorder = j.dstOffsetX != 0 || j.dstOffsetY != 0 || cw != j.dst.width() || ch != j.dst.height();
            if(hasBorder) {
                const auto roi = j.dst.roi({j.dstOffsetX, j.dstOffsetY, cw, ch});
                const int w = j.dst.width();
                const int h = j.dst.height();
                const int cn = j.dst.channels();
                const auto fillSpan = [&](int y, int x0, int x1) {
                    if(x1 <= x0) return;
                    if(j.dst.elem() == Elem::U16) {
                        const auto v = static_cast<std::uint16_t>(std::clamp(j.value[0], 0.0, 65535.0));
                        std::fill(j.dst.row<std::uint16_t>(y) + x0, j.dst.row<std::uint16_t>(y) + x1, v);
                    } else {
                        std::array<std::uint8_t, 4> px{};
                        const int maxCn = std::min(cn, 4);
                        for(int c = 0; c < maxCn; ++c) {
                            const auto idx = static_cast<std::size_t>(c);
                            px[idx] = static_cast<std::uint8_t>(std::clamp(j.value[idx], 0.0, 255.0));
                        }
                        auto* row = j.dst.row<std::uint8_t>(y);
                        for(int x = x0; x < x1; ++x) {
                            for(int c = 0; c < maxCn; ++c) row[x * cn + c] = px[static_cast<std::size_t>(c)];
                        }
                    }
                };
                for(int y = 0; y < j.dstOffsetY; ++y) fillSpan(y, 0, w);
                for(int y = j.dstOffsetY; y < j.dstOffsetY + ch; ++y) {
                    fillSpan(y, 0, j.dstOffsetX);
                    fillSpan(y, j.dstOffsetX + cw, w);
                }
                for(int y = j.dstOffsetY + ch; y < h; ++y) fillSpan(y, 0, w);
                resize(plan, j.src, roi);
            } else {
                resize(plan, j.src, j.dst);
            }
        } else {
            remapLinear(j.src, j.dst, j.remap->view(), Border::Constant, j.value);
        }
    }
    return false;
}

bool medianBlur(const In& src, const Out& dst, int ksize) {
    if(dai_gpu_median(src.view.abi(), idOf(src.buffer), dst.view.abi(), idOf(dst.buffer), ksize) == 0) return true;
    imgproc::medianBlur(src.view, dst.view, ksize);
    return false;
}

namespace {
bool on(const DepthChainParams& p, int filter) {
    switch(filter) {
        case 1:
            return p.decFactor > 1;
        case 2:
            return p.speckleOn != 0;
        case 3:
            return p.median != 0;
        case 4:
            return p.spatialOn != 0;
        case 5:
            return p.temporalOn != 0;
        default:
            return false;
    }
}

void depthChainOnCpu(const DepthChainParams& p,
                     const ConstImageView& disparity,
                     const In* reference,
                     const Out* disparityOut,
                     const Out* depthOut,
                     const DepthState& stateIn,
                     const DepthStateOut& stateOut,
                     const std::uint16_t* table) {
    Image cur(disparity.width(), disparity.height(), Elem::U16, 1);
    copy(disparity, cur.view());
    if(reference != nullptr) brightnessMask(reference->view, cur.view(), p.brightMin, p.brightMax);
    if(p.scale != 1) scaleDisparity(cur.view(), p.scale);
    for(const int f : p.order) {
        if(!on(p, f)) continue;
        if(f == 3) {
            Image next(cur.width(), cur.height(), Elem::U16, 1);
            imgproc::medianBlur(cur.view(), next.view(), p.median);
            cur = std::move(next);
        } else if(f == 1) {
            Image next(p.decWidth, p.decHeight, Elem::U16, 1);
            const auto mode = p.decMode == 0 ? DecimationMode::Skip : p.decMode == 1 ? DecimationMode::NonZeroMedian : DecimationMode::NonZeroMean;
            decimate(cur.view(), next.view(), p.decFactor, mode);
            cur = std::move(next);
        } else if(f == 2) {
            WorkMemory work;
            const auto v = cur.view();
            filterSpeckles(ImageView::wrap(v.data(), static_cast<std::size_t>(v.stride()) * v.height(), v.width(), v.height(), v.stride(), Elem::S16, 1),
                           p.speckleRange,
                           p.speckleDiff,
                           work);
        } else if(f == 4) {
            spatialFilter(
                cur.view(), p.spatialAlpha, static_cast<std::uint8_t>(p.spatialDelta), p.spatialIterations, static_cast<std::uint8_t>(p.spatialRadius));
        } else {
            if(stateOut.accumulated.view.data() != stateIn.accumulated.view.data()) copy(stateIn.accumulated.view, stateOut.accumulated.view);
            if(stateOut.history.view.data() != stateIn.history.view.data()) copy(stateIn.history.view, stateOut.history.view);
            temporalFilter(cur.view(),
                           stateOut.accumulated.view,
                           stateOut.history.view,
                           p.temporalAlpha,
                           static_cast<std::uint8_t>(p.temporalDelta),
                           static_cast<std::uint8_t>(p.temporalMode),
                           p.temporalIndex);
        }
    }
    if(disparityOut != nullptr) copy(cur.view(), disparityOut->view);
    if(depthOut != nullptr) {
        disparityToDepth(cur.view(), depthOut->view, table);
        rangeMask(depthOut->view, p.rangeMin, p.rangeMax);
    }
}

void vppMaskOnCpu(const ConstImageView& image,
                  const ConstImageView* confidence,
                  const ImageView& mask,
                  int ksize,
                  double textureThreshold,
                  double confidenceThreshold,
                  int morphologyIterations) {
    Image energy(image.width(), image.height(), Elem::F32, 1);
    sobelMagnitude(image, energy.view(), ksize);
    Image combined(image.width(), image.height(), Elem::U8, 1);
    if(confidence != nullptr) {
        Image texture(image.width(), image.height(), Elem::U8, 1), low(image.width(), image.height(), Elem::U8, 1);
        compare(energy.view(), texture.view(), CmpOp::Le, textureThreshold);
        compare(*confidence, low.view(), CmpOp::Gt, confidenceThreshold);
        bitwise(texture.view(), low.view(), combined.view(), BitwiseOp::And);
    } else {
        compare(energy.view(), combined.view(), CmpOp::Le, textureThreshold);
    }
    if(morphologyIterations < 0) {
        copy(combined.view(), mask);
        return;
    }
    Image closed(image.width(), image.height(), Elem::U8, 1);
    morphologyEx(combined.view(), closed.view(), MorphOp::Close, MorphShape::Ellipse, morphologyIterations);
    morphologyEx(closed.view(), mask, MorphOp::Open, MorphShape::Ellipse, std::max(1, morphologyIterations / 2));
}
}  // namespace

bool depthChain(const DepthChainParams& p,
                const In& disparity,
                const In* reference,
                const Out* disparityOut,
                const Out* depthOut,
                const DepthState& stateIn,
                const DepthStateOut& stateOut,
                const DepthTable* table) {
    if(depthOut != nullptr && table == nullptr) throw std::runtime_error("depthChain: a depth output needs the table");
    const auto onGpu = [&]() {
        const bool temporal = p.temporalOn != 0;
        const std::array<DaiImage, 8> images = {*disparity.view.abi(),
                                                reference != nullptr ? *reference->view.abi() : none(),
                                                disparityOut != nullptr ? *disparityOut->view.abi() : none(),
                                                depthOut != nullptr ? *depthOut->view.abi() : none(),
                                                temporal ? *stateIn.accumulated.view.abi() : none(),
                                                temporal ? *stateIn.history.view.abi() : none(),
                                                temporal ? *stateOut.accumulated.view.abi() : none(),
                                                temporal ? *stateOut.history.view.abi() : none()};
        const std::array<std::uint64_t, 8> buffers = {idOf(disparity.buffer),
                                                      reference != nullptr ? idOf(reference->buffer) : 0,
                                                      disparityOut != nullptr ? idOf(disparityOut->buffer) : 0,
                                                      depthOut != nullptr ? idOf(depthOut->buffer) : 0,
                                                      idOf(stateIn.accumulated.buffer),
                                                      idOf(stateIn.history.buffer),
                                                      idOf(stateOut.accumulated.buffer),
                                                      idOf(stateOut.history.buffer)};
        return dai_gpu_depth_chain(reinterpret_cast<const std::int32_t*>(&p),
                                   28,
                                   images.data(),
                                   buffers.data(),
                                   table != nullptr ? table->values() : nullptr,
                                   table != nullptr ? table->buffer().handle() : 0);
    };
    if(onGpu() == 0) return true;
    depthChainOnCpu(p, disparity.view, reference, disparityOut, depthOut, stateIn, stateOut, table != nullptr ? table->values() : nullptr);
    return false;
}

bool vppMask(const In& image, const In* confidence, const Out& mask, int ksize, double textureThreshold, double confidenceThreshold, int morphologyIterations) {
    const auto onGpu = [&]() {
        return dai_gpu_vpp_mask(image.view.abi(),
                                idOf(image.buffer),
                                confidence != nullptr ? confidence->view.abi() : nullptr,
                                confidence != nullptr ? idOf(confidence->buffer) : 0,
                                mask.view.abi(),
                                idOf(mask.buffer),
                                ksize,
                                textureThreshold,
                                confidenceThreshold,
                                morphologyIterations);
    };
    if(onGpu() == 0) return true;
    vppMaskOnCpu(
        image.view, confidence != nullptr ? &confidence->view : nullptr, mask.view, ksize, textureThreshold, confidenceThreshold, morphologyIterations);
    return false;
}
}  // namespace gpu
}  // namespace imgproc
}  // namespace dai
