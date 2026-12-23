// Ported from OpenCV 4.11.0 modules/stitching/src/stitcher.cpp, modules/stitching/src/seam_finders.cpp, modules/stitching/src/exposure_compensate.cpp,
// modules/stitching/src/blenders.cpp, license: notices/opencv-derived-LICENSE

#include "imgproc/Stitch.hpp"

#include <dai_imgproc.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include "imgproc/Arith.hpp"
#include "imgproc/Convert.hpp"
#include "imgproc/Filter.hpp"
#include "imgproc/Region.hpp"
#include "imgproc/Remap.hpp"
#include "imgproc/Resize.hpp"
#include "imgproc/Runtime.hpp"
#include "utility/SmallMatrix.hpp"

namespace dai {
namespace imgproc {
namespace {
std::array<std::int32_t, 4> resultRoi(WarpKind kind, float scale, const Mat3f& K, const Mat3f& R, Size src, const char* name) {
    std::array<std::int32_t, 4> roi{};
    check(dai_stitch_warp_roi(static_cast<std::int32_t>(kind), scale, K.data(), R.data(), src.width, src.height, roi.data()), name);
    return roi;
}

Size mapSize(const std::array<std::int32_t, 4>& roi) {
    const std::int64_t w = std::int64_t{roi[2]} - roi[0] + 1, h = std::int64_t{roi[3]} - roi[1] + 1;
    if(w > std::numeric_limits<int>::max() || h > std::numeric_limits<int>::max())
        throw std::runtime_error("dai::imgproc::buildMaps: the warped image is too large");
    return {static_cast<int>(w), static_cast<int>(h)};
}
}  // namespace

RectI warpRoi(WarpKind kind, float scale, const Mat3f& K, const Mat3f& R, Size src) {
    const auto r = resultRoi(kind, scale, K, R, src, "warpRoi");
    const Size s = mapSize(r);
    return {r[0], r[1], s.width, s.height};
}

void buildMaps(WarpKind kind, float scale, const Mat3f& K, const Mat3f& R, Size src, Image& xmap, Image& ymap) {
    const auto r = resultRoi(kind, scale, K, R, src, "buildMaps");
    const Size s = mapSize(r);
    xmap = Image(s.width, s.height, Elem::F32, 1);
    ymap = Image(s.width, s.height, Elem::F32, 1);
    check(dai_stitch_build_maps(static_cast<std::int32_t>(kind), scale, K.data(), R.data(), r[0], r[1], xmap.view().abi(), ymap.view().abi()), "buildMaps");
}

namespace {
enum class SeamCost : int { Color = 0, ColorGrad = 1 };

class BlocksGainCompensator {
   public:
    void feed(const std::vector<PointI>& corners, const std::vector<ConstImageView>& images, const std::vector<ConstImageView>& masks);
    void apply(std::size_t index, const ImageView& image) const;

   private:
    std::vector<Image> gainMaps;
};

void graphCutSeams(const std::vector<ConstImageView>& images, const std::vector<PointI>& corners, const std::vector<ImageView>& masks, SeamCost cost) {
    const bool grad = cost == SeamCost::ColorGrad;
    std::vector<Image> dx(images.size()), dy(images.size());
    std::vector<ConstImageView> dxView(images.size()), dyView(images.size());
    for(std::size_t i = 0; grad && i < images.size(); ++i) {
        dx[i] = Image(images[i].width(), images[i].height(), Elem::F32, 1);
        dy[i] = Image(images[i].width(), images[i].height(), Elem::F32, 1);
        check(dai_stitch_seam_gradients(images[i].abi(), dx[i].view().abi(), dy[i].view().abi()), "graphCutSeams");
        dxView[i] = dx[i].view();
        dyView[i] = dy[i].view();
    }
    const auto view = [grad](const ConstImageView& g) { return grad ? g.abi() : nullptr; };
    for(std::size_t i = 0; i + 1 < images.size(); ++i) {
        for(std::size_t j = i + 1; j < images.size(); ++j) {
            const std::int32_t tl[4] = {corners[i].x, corners[i].y, corners[j].x, corners[j].y};
            check(dai_stitch_graphcut_pair(images[i].abi(),
                                           view(dxView[i]),
                                           view(dyView[i]),
                                           masks[i].abi(),
                                           images[j].abi(),
                                           view(dxView[j]),
                                           view(dyView[j]),
                                           masks[j].abi(),
                                           tl,
                                           static_cast<std::int32_t>(cost)),
                  "graphCutSeams");
        }
    }
}

void dpSeams(const std::vector<ConstImageView>& images, const std::vector<PointI>& corners, const std::vector<ImageView>& masks, SeamCost cost) {
    std::vector<std::pair<std::size_t, std::size_t>> pairs;
    for(std::size_t i = 0; i + 1 < images.size(); ++i)
        for(std::size_t j = i + 1; j < images.size(); ++j) pairs.emplace_back(i, j);
    const auto distance = [&](const std::pair<std::size_t, std::size_t>& p) {
        const int dx = corners[p.first].x + images[p.first].width() / 2 - (corners[p.second].x + images[p.second].width() / 2);
        const int dy = corners[p.first].y + images[p.first].height() / 2 - (corners[p.second].y + images[p.second].height() / 2);
        return dx * dx + dy * dy;
    };
    std::sort(pairs.begin(), pairs.end(), [&](const auto& l, const auto& r) { return distance(l) < distance(r); });
    std::reverse(pairs.begin(), pairs.end());
    for(const auto& [i, j] : pairs) {
        const std::int32_t tl[4] = {corners[i].x, corners[i].y, corners[j].x, corners[j].y};
        check(dai_stitch_dp_pair(images[i].abi(), masks[i].abi(), images[j].abi(), masks[j].abi(), tl, static_cast<std::int32_t>(cost)), "dpSeams");
    }
}

void BlocksGainCompensator::feed(const std::vector<PointI>& corners, const std::vector<ConstImageView>& images, const std::vector<ConstImageView>& masks) {
    constexpr int BLOCK = 32;
    std::vector<DaiImage> imageViews, maskViews;
    std::vector<std::int32_t> tl;
    std::vector<Size> blocks;
    std::size_t total = 0;
    for(std::size_t i = 0; i < images.size(); ++i) {
        imageViews.push_back(*images[i].abi());
        maskViews.push_back(*masks[i].abi());
        tl.push_back(corners[i].x);
        tl.push_back(corners[i].y);
        blocks.push_back({(images[i].width() + BLOCK - 1) / BLOCK, (images[i].height() + BLOCK - 1) / BLOCK});
        total += static_cast<std::size_t>(blocks.back().width) * static_cast<std::size_t>(blocks.back().height);
    }
    std::vector<double> gains(total);
    check(dai_stitch_block_gains(imageViews.data(),
                                 maskViews.data(),
                                 tl.data(),
                                 static_cast<std::int32_t>(images.size()),
                                 BLOCK,
                                 BLOCK,
                                 gains.data(),
                                 static_cast<std::int32_t>(total)),
          "BlocksGainCompensator::feed");
    gainMaps.clear();
    std::size_t next = 0;
    for(const auto& size : blocks) {
        Image map(size.width, size.height, Elem::F32, 1), tmp(size.width, size.height, Elem::F32, 1);
        for(int y = 0; y < size.height; ++y)
            for(int x = 0; x < size.width; ++x) map.view().row<float>(y)[x] = static_cast<float>(gains[next++]);
        for(int pass = 0; pass < 2; ++pass) {
            smooth121(map.view(), tmp.view());
            std::swap(map, tmp);
        }
        gainMaps.push_back(std::move(map));
    }
}

void BlocksGainCompensator::apply(std::size_t index, const ImageView& image) const {
    const Image& map = gainMaps.at(index);
    if(map.width() == image.width() && map.height() == image.height()) {
        check(dai_stitch_apply_gain(image.abi(), map.view().abi()), "BlocksGainCompensator::apply");
        return;
    }
    Image resized(image.width(), image.height(), Elem::F32, 1);
    resize(map.view(), resized.view(), Interp::Linear);
    check(dai_stitch_apply_gain(image.abi(), resized.view().abi()), "BlocksGainCompensator::apply");
}

Size halfUp(Size s) {
    return {(s.width + 1) / 2, (s.height + 1) / 2};
}

Image zeros(Size s, Elem elem, int channels) {
    Image img(s.width, s.height, elem, channels);
    const auto v = img.view();
    for(int y = 0; y < s.height; ++y) std::fill(v.row<std::uint8_t>(y), v.row<std::uint8_t>(y) + v.rowBytes(), std::uint8_t{0});
    return img;
}

void voronoiSeams(const std::vector<ConstImageView>& images, const std::vector<PointI>& corners, const std::vector<ImageView>& masks) {
    constexpr int GAP = 10;
    for(std::size_t i = 0; i + 1 < images.size(); ++i) {
        for(std::size_t j = i + 1; j < images.size(); ++j) {
            const RectI roi = RectI{corners[i].x, corners[i].y, images[i].width(), images[i].height()}.intersect(
                {corners[j].x, corners[j].y, images[j].width(), images[j].height()});
            if(roi.empty()) continue;
            const std::int32_t tl[4] = {corners[i].x, corners[i].y, corners[j].x, corners[j].y};
            const Size s{roi.width + 2 * GAP, roi.height + 2 * GAP};
            Image zero1(s.width, s.height, Elem::U8, 1), zero2(s.width, s.height, Elem::U8, 1);
            Image dist1(s.width, s.height, Elem::F32, 1), dist2(s.width, s.height, Elem::F32, 1);
            check(dai_stitch_voronoi_sources(masks[i].abi(), masks[j].abi(), tl, zero1.view().abi(), zero2.view().abi()), "voronoiSeams");
            distanceL1(zero1.view(), dist1.view());
            distanceL1(zero2.view(), dist2.view());
            check(dai_stitch_voronoi_cut(dist1.view().abi(), dist2.view().abi(), masks[i].abi(), masks[j].abi(), tl), "voronoiSeams");
        }
    }
}

class PlainBlender {
   public:
    void prepare(RectI dstRoi);
    void feed(const ConstImageView& image, const ConstImageView& mask, PointI tl);
    void blend(const ImageView& pano, const ImageView& mask);

   private:
    RectI roi;
    Image dst, dstMask;
};

class MultiBandBlender {
   public:
    explicit MultiBandBlender(int numBands) : actualBands(numBands) {}
    void prepare(RectI dstRoi);
    void feed(const ConstImageView& image, const ConstImageView& mask, PointI tl);
    void blend(const ImageView& pano, const ImageView& mask);

   private:
    int actualBands, bands = 0;
    RectI roiFinal, roi;
    std::vector<Image> laplace, weights;
};

void PlainBlender::prepare(RectI dstRoi) {
    roi = dstRoi;
    dst = zeros(roi.size(), Elem::S16, 3);
    dstMask = zeros(roi.size(), Elem::U8, 1);
}

void PlainBlender::feed(const ConstImageView& image, const ConstImageView& mask, PointI tl) {
    const RectI placed{tl.x - roi.x, tl.y - roi.y, image.width(), image.height()};
    check(dai_stitch_plain_feed(image.abi(), mask.abi(), dst.view().roi(placed).abi(), dstMask.view().roi(placed).abi()), "PlainBlender::feed");
}

void PlainBlender::blend(const ImageView& pano, const ImageView& mask) {
    check(dai_stitch_finish(dst.view().abi(), dstMask.view().abi(), nullptr, pano.abi(), mask.abi()), "PlainBlender::blend");
}

void MultiBandBlender::prepare(RectI dstRoi) {
    roiFinal = dstRoi;
    const double maxLen = static_cast<double>(std::max(dstRoi.width, dstRoi.height));
    bands = std::min(actualBands, static_cast<int>(std::ceil(std::log(maxLen) / std::log(2.0))));
    const int unit = 1 << bands;
    dstRoi.width += (unit - dstRoi.width % unit) % unit;
    dstRoi.height += (unit - dstRoi.height % unit) % unit;
    roi = dstRoi;
    laplace.clear();
    weights.clear();
    Size s = roi.size();
    for(int i = 0; i <= bands; ++i) {
        laplace.push_back(zeros(s, Elem::S16, 3));
        weights.push_back(zeros(s, Elem::F32, 1));
        s = halfUp(s);
    }
}

void MultiBandBlender::feed(const ConstImageView& image, const ConstImageView& mask, PointI tl) {
    const int gap = 3 * (1 << bands), unit = 1 << bands;
    PointI tlNew{std::max(roi.x, tl.x - gap), std::max(roi.y, tl.y - gap)};
    PointI brNew{std::min(roi.x + roi.width, tl.x + image.width() + gap), std::min(roi.y + roi.height, tl.y + image.height() + gap)};
    tlNew.x = roi.x + (((tlNew.x - roi.x) >> bands) << bands);
    tlNew.y = roi.y + (((tlNew.y - roi.y) >> bands) << bands);
    int width = brNew.x - tlNew.x, height = brNew.y - tlNew.y;
    width += (unit - width % unit) % unit;
    height += (unit - height % unit) % unit;
    brNew = {tlNew.x + width, tlNew.y + height};
    const int dy = std::max(brNew.y - (roi.y + roi.height), 0), dx = std::max(brNew.x - (roi.x + roi.width), 0);
    tlNew = {tlNew.x - dx, tlNew.y - dy};
    brNew = {brNew.x - dx, brNew.y - dy};
    const int top = tl.y - tlNew.y, left = tl.x - tlNew.x;

    std::vector<Image> src, weight;
    src.emplace_back(width, height, Elem::S16, 3);
    copyMakeBorder(image, src[0].view(), top, left, Border::Reflect);
    weight.emplace_back(width, height, Elem::F32, 1);
    setTo(weight[0].view(), {0, 0, 0, 0});
    convertScale(mask, weight[0].view().roi({left, top, mask.width(), mask.height()}), 1.0 / 255.0);
    for(int i = 0; i < bands; ++i) {
        const Size next = halfUp(src[i].view().size());
        src.emplace_back(next.width, next.height, Elem::S16, 3);
        pyrDown(src[i].view(), src[i + 1].view());
        weight.emplace_back(next.width, next.height, Elem::F32, 1);
        pyrDown(weight[i].view(), weight[i + 1].view());
    }
    int xTl = tlNew.x - roi.x, yTl = tlNew.y - roi.y, xBr = brNew.x - roi.x, yBr = brNew.y - roi.y;
    for(int i = 0; i <= bands; ++i) {
        const RectI rc{xTl, yTl, xBr - xTl, yBr - yTl};
        Image up;
        if(i < bands) {
            up = Image(src[i].width(), src[i].height(), Elem::S16, 3);
            pyrUp(src[i + 1].view(), up.view());
        }
        check(dai_stitch_band_feed(src[i].view().abi(),
                                   i < bands ? up.view().abi() : nullptr,
                                   weight[i].view().abi(),
                                   laplace[i].view().roi(rc).abi(),
                                   weights[i].view().roi(rc).abi()),
              "MultiBandBlender::feed");
        xTl /= 2;
        yTl /= 2;
        xBr /= 2;
        yBr /= 2;
    }
}

void MultiBandBlender::blend(const ImageView& pano, const ImageView& mask) {
    const RectI rc{0, 0, roiFinal.width, roiFinal.height};
    check(dai_stitch_normalize(weights[bands].view().abi(), laplace[bands].view().abi()), "MultiBandBlender::blend");
    if(bands == 0) {
        check(dai_stitch_finish(laplace[0].view().roi(rc).abi(), nullptr, weights[0].view().roi(rc).abi(), pano.abi(), mask.abi()), "MultiBandBlender::blend");
        return;
    }
    for(int i = bands; i > 0; --i) {
        Image upImage(laplace[i - 1].width(), laplace[i - 1].height(), Elem::S16, 3);
        const ImageView up = upImage.view();
        pyrUp(laplace[i].view(), up);
        if(i > 1)
            check(dai_stitch_normalize_add(weights[i - 1].view().abi(), laplace[i - 1].view().abi(), up.abi()), "MultiBandBlender::blend");
        else
            check(dai_stitch_finish_bands(laplace[0].view().roi(rc).abi(), weights[0].view().roi(rc).abi(), up.roi(rc).abi(), pano.abi(), mask.abi()),
                  "MultiBandBlender::blend");
    }
}
}  // namespace

void findSeams(SeamMethod method, const std::vector<ConstImageView>& images, const std::vector<PointI>& corners, const std::vector<ImageView>& masks) {
    switch(method) {
        case SeamMethod::None:
            return;
        case SeamMethod::Voronoi:
            return voronoiSeams(images, corners, masks);
        case SeamMethod::DpColor:
        case SeamMethod::DpColorGrad:
            return dpSeams(images, corners, masks, method == SeamMethod::DpColor ? SeamCost::Color : SeamCost::ColorGrad);
        case SeamMethod::GraphCutColor:
        case SeamMethod::GraphCutColorGrad:
            return graphCutSeams(images, corners, masks, method == SeamMethod::GraphCutColor ? SeamCost::Color : SeamCost::ColorGrad);
    }
}

namespace {
struct Warped {
    PointI corner;
    Image image, mask;
};

Warped warpImage(WarpKind kind, float scale, const Mat3f& K, const Mat3f& R, const ConstImageView& image) {
    const auto r = resultRoi(kind, scale, K, R, image.size(), "composePanorama");
    const Size s = mapSize(r);
    constexpr int limit = std::numeric_limits<std::int16_t>::max();
    if(s.width >= limit || s.height >= limit || image.width() >= limit || image.height() >= limit)
        throw std::runtime_error("dai::imgproc::composePanorama: the image sizes must be below 32767 (cv::remap)");
    Warped w;
    w.corner = {r[0], r[1]};
    FixedMap map(s);
    w.mask = Image(s.width, s.height, Elem::U8, 1);
    check(dai_stitch_warp_maps(static_cast<std::int32_t>(kind),
                               scale,
                               K.data(),
                               R.data(),
                               r[0],
                               r[1],
                               image.width(),
                               image.height(),
                               map.xy().abi(),
                               map.frac().abi(),
                               w.mask.view().abi()),
          "composePanorama");
    w.image = Image(s.width, s.height, Elem::U8, 3);
    remapLinear(image, w.image.view(), map.view(), Border::Reflect);
    return w;
}

struct SeamStage {
    std::vector<Warped> warped;
    std::vector<PointI> corners;
    BlocksGainCompensator gains;
};

SeamStage seamStage(const std::vector<ConstImageView>& images, const std::vector<CameraParams>& cameras, const ComposeSettings& settings) {
    const double seamWorkAspect = settings.seamScale / settings.workScale;
    const float seamWarpScale = static_cast<float>(settings.warpedImageScale * seamWorkAspect);
    SeamStage st;
    for(std::size_t i = 0; i < images.size(); ++i) {
        ResizePlan plan;
        plan.prepare(images[i].size(), settings.seamScale, settings.seamScale, Elem::U8, 3, Interp::LinearExact);
        Image small(plan.dstSize().width, plan.dstSize().height, Elem::U8, 3);
        resize(plan, images[i], small.view());
        Mat3f K = detail::toMat3f(cameras[i].K());
        for(int k : {0, 2, 4, 5}) K[static_cast<std::size_t>(k)] *= static_cast<float>(seamWorkAspect);
        st.warped.push_back(warpImage(settings.warper, seamWarpScale, K, detail::toMat3f(cameras[i].R), small.view()));
        st.corners.push_back(st.warped.back().corner);
    }
    std::vector<ConstImageView> imgs, masks;
    std::vector<ImageView> seamMasks;
    for(auto& w : st.warped) {
        imgs.push_back(w.image.view());
        masks.push_back(w.mask.view());
        seamMasks.push_back(w.mask.view());
    }
    st.gains.feed(st.corners, imgs, masks);
    for(std::size_t i = 0; i < st.warped.size(); ++i) st.gains.apply(i, st.warped[i].image.view());
    findSeams(settings.seam, imgs, st.corners, seamMasks);
    return st;
}
}  // namespace

Image composePanorama(const std::vector<ConstImageView>& images, const std::vector<CameraParams>& cameras, const ComposeSettings& settings) {
    const SeamStage seams = seamStage(images, cameras, settings);
    const double composeWorkAspect = 1.0 / settings.workScale;
    const float warpScale = static_cast<float>(settings.warpedImageScale * composeWorkAspect);
    std::vector<CameraParams> scaled(cameras);
    std::vector<PointI> composeCorners;
    RectI dstRoi;
    for(std::size_t i = 0; i < images.size(); ++i) {
        scaled[i].ppx *= composeWorkAspect;
        scaled[i].ppy *= composeWorkAspect;
        scaled[i].focal *= composeWorkAspect;
        const RectI r = warpRoi(settings.warper, warpScale, detail::toMat3f(scaled[i].K()), detail::toMat3f(scaled[i].R), images[i].size());
        composeCorners.push_back({r.x, r.y});
        dstRoi = i == 0 ? r : dstRoi.unite(r);
    }
    PlainBlender plain;
    MultiBandBlender multiBand(settings.bands);
    if(settings.bands > 0)
        multiBand.prepare(dstRoi);
    else
        plain.prepare(dstRoi);
    for(std::size_t i = 0; i < images.size(); ++i) {
        Warped w = warpImage(settings.warper, warpScale, detail::toMat3f(scaled[i].K()), detail::toMat3f(cameras[i].R), images[i]);
        seams.gains.apply(i, w.image.view());
        const Image& seam = seams.warped[i].mask;
        Image dilated(seam.width(), seam.height(), Elem::U8, 1), seamMask(w.mask.width(), w.mask.height(), Elem::U8, 1);
        Image mask(w.mask.width(), w.mask.height(), Elem::U8, 1);
        morphologyEx(seam.view(), dilated.view(), MorphOp::Dilate, MorphShape::Rect, 1);
        resize(dilated.view(), seamMask.view(), Interp::LinearExact);
        bitwise(seamMask.view(), w.mask.view(), mask.view(), BitwiseOp::And);
        w.mask = std::move(mask);
        if(settings.bands > 0) {
            Image wide(w.image.width(), w.image.height(), Elem::S16, 3);
            check(dai_stitch_widen(w.image.view().abi(), wide.view().abi()), "composePanorama");
            w.image = Image();
            multiBand.feed(wide.view(), w.mask.view(), composeCorners[i]);
        } else {
            plain.feed(w.image.view(), w.mask.view(), composeCorners[i]);
        }
    }
    Image pano(dstRoi.width, dstRoi.height, Elem::U8, 3), mask(dstRoi.width, dstRoi.height, Elem::U8, 1);
    if(settings.bands > 0)
        multiBand.blend(pano.view(), mask.view());
    else
        plain.blend(pano.view(), mask.view());
    return pano;
}
}  // namespace imgproc
}  // namespace dai
