#include "FixedBlender.hpp"

#include <algorithm>
#include <cmath>

#include "StitchingCompositing.hpp"
#include "imgproc/Arith.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Convert.hpp"
#include "imgproc/Filter.hpp"
#include "imgproc/Region.hpp"
#include "imgproc/Resize.hpp"
#include "imgproc/Runtime.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/SmallMatrix.hpp"

namespace dai {
namespace utilities {

namespace {

using detail::Vec3;
using imgproc::ConstImageView;
using imgproc::Elem;
using imgproc::Image;
using imgproc::ImageView;
using imgproc::PointI;
using imgproc::RectI;

constexpr float MIN_WEIGHT = 1.0f / 256.0f;
constexpr int STRIP_ROWS = 32;
constexpr int MIN_PIECE_GAP = 32;
constexpr double BLEND_NS_PER_PIXEL = 12.0;

struct Range {
    int start;
    int end;
};

std::vector<Range> pieceColumns(const ConstImageView& used) {
    Image columns(used.width(), 1, Elem::U8, 1);
    imgproc::reduceMaxRows(used, columns.view());
    const auto* column = columns.view().row<std::uint8_t>(0);
    std::vector<Range> ranges;
    int begin = -1;
    int lastUsed = -1;
    for(int x = 0; x < used.width(); ++x) {
        if(column[x] == 0) continue;
        if(begin < 0) {
            begin = x;
        } else if(x - lastUsed > MIN_PIECE_GAP) {
            ranges.push_back({begin, lastUsed + 1});
            begin = x;
        }
        lastUsed = x;
    }
    if(begin >= 0) ranges.push_back({begin, lastUsed + 1});
    return ranges;
}

constexpr int OVERLAP_SAMPLES = 4096;
constexpr int MIN_OVERLAP_SAMPLES = 16;
constexpr int SATURATED = 250;
constexpr double GAIN_UPDATE_RATE = 0.1;

struct Overlap {
    std::size_t i;
    std::size_t j;
    double pixels;
    Vec3 meanI;
    Vec3 meanJ;
};

std::vector<FixedBlender::Gain> solveChannelGains(const std::vector<Overlap>& overlaps, int count) {
    constexpr double PRIOR = 1e-3;
    const int rows = static_cast<int>(overlaps.size());
    double total = 1.0;
    for(const auto& overlap : overlaps) total += std::sqrt(overlap.pixels);
    std::vector<FixedBlender::Gain> gains(count, FixedBlender::Gain{1.0, 1.0, 1.0, 1.0});
    const int aRows = rows + count + 1;
    for(int channel = 0; channel < 3; ++channel) {
        std::vector<double> A(static_cast<std::size_t>(aRows) * count, 0.0);
        std::vector<double> b(static_cast<std::size_t>(aRows), 0.0);
        std::vector<double> solution(static_cast<std::size_t>(count), 0.0);
        const auto at = [&](int r, int c) -> double& { return A[static_cast<std::size_t>(r) * count + c]; };
        for(int r = 0; r < rows; ++r) {
            const auto& overlap = overlaps[r];
            const double weight = std::sqrt(overlap.pixels) / std::max(1.0, 0.5 * (overlap.meanI[channel] + overlap.meanJ[channel]));
            at(r, static_cast<int>(overlap.i)) = weight * overlap.meanI[channel];
            at(r, static_cast<int>(overlap.j)) = -weight * overlap.meanJ[channel];
        }
        for(int i = 0; i < count; ++i) {
            at(rows + i, i) = PRIOR * total;
            b[rows + i] = PRIOR * total;
        }
        for(int i = 0; i < count; ++i) at(aRows - 1, i) = total;
        b[aRows - 1] = total * count;
        imgproc::solveSvd(A, b, solution);
        for(int i = 0; i < count; ++i) gains[i][channel] = std::clamp(solution[i], 0.5, 2.0);
    }
    return gains;
}

PointI sampledFrom(const FixedBlender::Source& source, const PointI& warped) {
    const auto* xy = source.map.view().xy.row<std::int16_t>(warped.y) + 2 * warped.x;
    return {xy[0], xy[1]};
}

imgproc::FixedMap mapRoi(const imgproc::FixedMap& map, const RectI& rect) {
    imgproc::FixedMap out({rect.width, rect.height});
    imgproc::copy(map.view().xy.roi(rect), out.xy());
    imgproc::copy(map.view().frac.roi(rect), out.frac());
    return out;
}

imgproc::FixedMapView mapRows(const imgproc::FixedMap& map, const RectI& rows) {
    const auto view = map.view();
    return {view.xy.roi(rows), view.frac.roi(rows)};
}

std::vector<Image> findSeamMasks(const imgproc::Size& canvas,
                                 const std::vector<PointI>& corners,
                                 const std::vector<Image>& images,
                                 const std::vector<ConstImageView>& masks,
                                 imgproc::SeamMethod method,
                                 double megapixels) {
    const double scale =
        megapixels > 0.0 ? std::min(1.0, std::sqrt(megapixels * 1e6 / static_cast<double>(static_cast<long long>(canvas.width) * canvas.height))) : 1.0;
    std::vector<PointI> seamCorners;
    std::vector<Image> seamImages;
    std::vector<Image> seamMasks;
    for(std::size_t i = 0; i < images.size(); ++i) {
        const imgproc::Size size{std::max(1, static_cast<int>(std::lround(images[i].width() * scale))),
                                 std::max(1, static_cast<int>(std::lround(images[i].height() * scale)))};
        seamImages.emplace_back(size.width, size.height, Elem::U8, 3);
        seamMasks.emplace_back(size.width, size.height, Elem::U8, 1);
        imgproc::resize(images[i].view(), seamImages.back().view(), imgproc::Interp::LinearExact);
        imgproc::resize(masks[i], seamMasks.back().view(), imgproc::Interp::Nearest);
        seamCorners.push_back({static_cast<int>(std::lround(corners[i].x * scale)), static_cast<int>(std::lround(corners[i].y * scale))});
    }
    std::vector<ConstImageView> imageViews;
    std::vector<ImageView> maskViews;
    for(std::size_t i = 0; i < images.size(); ++i) {
        imageViews.push_back(seamImages[i].view());
        maskViews.push_back(seamMasks[i].view());
    }
    imgproc::findSeams(method, imageViews, seamCorners, maskViews);

    std::vector<Image> result;
    result.reserve(images.size());
    for(std::size_t i = 0; i < images.size(); ++i) {
        Image dilated(seamMasks[i].width(), seamMasks[i].height(), Elem::U8, 1);
        imgproc::morphologyEx(seamMasks[i].view(), dilated.view(), imgproc::MorphOp::Dilate, imgproc::MorphShape::Rect);
        Image resized(masks[i].width(), masks[i].height(), Elem::U8, 1);
        imgproc::resize(dilated.view(), resized.view(), imgproc::Interp::Linear);
        Image seamMask(masks[i].width(), masks[i].height(), Elem::U8, 1);
        imgproc::bitwise(resized.view(), masks[i], seamMask.view(), imgproc::BitwiseOp::And);
        result.push_back(std::move(seamMask));
    }
    return result;
}

}  // namespace

void FixedBlender::updateGains(const std::vector<ConstImageView>& images, double rate) {
    if(overlapSamples.empty()) return;
    const auto pixel = [](const ConstImageView& image, const PointI& point) {
        const int y = std::clamp(point.y, 0, image.height() - 1);
        const int x = std::clamp(point.x, 0, image.width() - 1);
        const auto* p = image.row<std::uint8_t>(y) + static_cast<std::ptrdiff_t>(x) * image.channels();
        return image.channels() == 1 ? std::array<std::uint8_t, 3>{p[0], p[0], p[0]} : std::array<std::uint8_t, 3>{p[0], p[1], p[2]};
    };
    std::vector<Overlap> overlaps;
    overlaps.reserve(overlapSamples.size());
    for(const auto& samples : overlapSamples) {
        const auto& first = images[samples.first];
        const auto& second = images[samples.second];
        Vec3 sumFirst{0.0, 0.0, 0.0};
        Vec3 sumSecond{0.0, 0.0, 0.0};
        int used = 0;
        for(std::size_t k = 0; k < samples.inFirst.size(); ++k) {
            const auto a = pixel(first, samples.inFirst[k]);
            const auto b = pixel(second, samples.inSecond[k]);
            if(std::max({a[0], a[1], a[2], b[0], b[1], b[2]}) >= SATURATED) continue;  // Clipped: no exposure ratio
            sumFirst += Vec3{static_cast<double>(a[0]), static_cast<double>(a[1]), static_cast<double>(a[2])};
            sumSecond += Vec3{static_cast<double>(b[0]), static_cast<double>(b[1]), static_cast<double>(b[2])};
            ++used;
        }
        if(used < MIN_OVERLAP_SAMPLES) continue;
        overlaps.push_back({samples.first, samples.second, samples.pixels, sumFirst / used, sumSecond / used});
    }
    if(overlaps.empty()) return;  // e.g. every overlap clipped: keep the gains
    const auto target = solveChannelGains(overlaps, static_cast<int>(sourceCount));
    for(std::size_t i = 0; i < gains.size(); ++i) {
        for(int channel = 0; channel < 3; ++channel) gains[i][channel] += rate * (target[i][channel] - gains[i][channel]);
    }
}

std::vector<Image> FixedBlender::prepareBlended(const RectI& canvasRect,
                                                std::vector<Source> sources,
                                                const std::vector<ConstImageView>& images,
                                                imgproc::SeamMethod seamMethod,
                                                double seamResolution,
                                                imgproc::Border border) {
    DAI_CHECK_V(images.size() == sources.size(), "Expected {} images to prepare the blender, got {}", sources.size(), images.size());
    std::vector<PointI> corners;
    std::vector<ConstImageView> masks;
    std::vector<Image> warped;
    for(std::size_t i = 0; i < sources.size(); ++i) {
        DAI_CHECK_V(images[i].elem() == Elem::U8 && (images[i].channels() == 3 || images[i].channels() == 1),
                    "Blender input {} must be 8-bit with 1 or 3 channels, got {} channels",
                    i,
                    images[i].channels());
        corners.push_back(sources[i].tl);
        masks.push_back(sources[i].mask.view());
        warped.emplace_back(sources[i].mask.width(), sources[i].mask.height(), Elem::U8, 3);
        Image scratch;
        imgproc::remapLinear(stitching::toBgr(images[i], scratch), warped.back().view(), sources[i].map.view(), border);
    }
    auto seamMasks = findSeamMasks(canvasRect.size(), corners, warped, masks, seamMethod, seamResolution);
    for(std::size_t i = 0; i < sources.size(); ++i) sources[i].seamMask = std::move(seamMasks[i]);
    prepare(canvasRect, sources, static_cast<int>(std::lround(stitching::blendWidth(canvasRect.size()))), border);

    for(std::size_t i = 0; i < sources.size(); ++i) {  // Overlap samples in source coordinates, so the gains follow auto exposure
        for(std::size_t j = i + 1; j < sources.size(); ++j) {
            const RectI overlap = RectI{corners[i].x, corners[i].y, masks[i].width(), masks[i].height()}.intersect(
                {corners[j].x, corners[j].y, masks[j].width(), masks[j].height()});
            if(overlap.empty()) continue;
            const RectI inI = overlap.offset({-corners[i].x, -corners[i].y});
            const RectI inJ = overlap.offset({-corners[j].x, -corners[j].y});
            Image both(overlap.width, overlap.height, Elem::U8, 1);
            imgproc::bitwise(masks[i].roi(inI), masks[j].roi(inJ), both.view(), imgproc::BitwiseOp::And);
            const auto pixels = static_cast<int>(imgproc::countNonZero(both.view()));
            if(pixels == 0) continue;
            OverlapSamples samples{i, j, static_cast<double>(pixels), {}, {}};
            const int step = std::max(1, static_cast<int>(std::sqrt(static_cast<double>(pixels) / OVERLAP_SAMPLES)));
            for(int y = 0; y < overlap.height; y += step) {
                const auto* row = both.view().row<std::uint8_t>(y);
                for(int x = 0; x < overlap.width; x += step) {
                    if(row[x] == 0) continue;
                    samples.inFirst.push_back(sampledFrom(sources[i], {inI.x + x, inI.y + y}));
                    samples.inSecond.push_back(sampledFrom(sources[j], {inJ.x + x, inJ.y + y}));
                }
            }
            overlapSamples.push_back(std::move(samples));
        }
    }
    updateGains(images, 1.0);
    for(std::size_t i = 0; i < sources.size(); ++i) seamMasks[i] = std::move(sources[i].seamMask);
    return seamMasks;
}

void FixedBlender::prepare(const RectI& canvasRect, const std::vector<Source>& input, int bandWidth, imgproc::Border border) {
    DAI_CHECK_V(!input.empty(), "The fixed blender needs at least one source");
    DAI_CHECK_V(!canvasRect.empty(), "The fixed blender needs a non-empty canvas");
    canvas = canvasRect;
    sourceCount = input.size();
    borderMode = border;
    pieces.clear();
    strips.clear();
    overlapSamples.clear();
    gains.clear();
    for(const auto& source : input) gains.push_back(source.gain);
    const RectI bounds{0, 0, canvas.width, canvas.height};
    const int kernel = std::max(1, bandWidth) | 1;
    const int margin = kernel / 2 + 1;

    std::vector<RectI> regions(input.size());
    std::vector<Image> weights(input.size());
    Image sum = stitching::filledImage(canvas.width, canvas.height, Elem::F32, 1, 0.0);
    for(std::size_t i = 0; i < input.size(); ++i) {
        const auto& source = input[i];
        DAI_CHECK_V(source.mask.view().size() == source.seamMask.view().size() && source.map.size() == source.mask.view().size(),
                    "Fixed blender source {} needs a seam mask and maps sized like its mask",
                    i);
        const PointI offset{source.tl.x - canvas.x, source.tl.y - canvas.y};
        const RectI placed = RectI{offset.x, offset.y, source.mask.width(), source.mask.height()}.intersect(bounds);
        RectI region = placed;
        if(!region.empty()) {
            const RectI seam = imgproc::boundingRect(source.seamMask.view().roi(placed.offset({-offset.x, -offset.y})));
            region = RectI{seam.x + placed.x - margin, seam.y + placed.y - margin, seam.width + 2 * margin, seam.height + 2 * margin}.intersect(placed);
        }
        regions[i] = region;
        if(region.empty()) continue;

        const RectI local = region.offset({-offset.x, -offset.y});
        Image weight(region.width, region.height, Elem::F32, 1);
        imgproc::convertScale(source.seamMask.view().roi(local), weight.view(), 1.0 / 255.0);
        imgproc::boxBlur(weight.view(), kernel);
        Image padded(source.mask.width() + 2, source.mask.height() + 2, Elem::U8, 1);  // The border of the warped image counts as uncovered for the fade
        imgproc::copyMakeBorder(source.mask.view(), padded.view(), 1, 1, imgproc::Border::Constant);
        Image distance(padded.width(), padded.height(), Elem::F32, 1);
        imgproc::distanceL2Precise(padded.view(), distance.view());
        Image fade(region.width, region.height, Elem::F32, 1);
        imgproc::convertScale(distance.view().roi(local.offset({1, 1})), fade.view(), 1. / std::max(1, kernel / 2));
        imgproc::floatOp(fade.view(), imgproc::FloatOp::Min, 1.0);
        imgproc::floatOp(weight.view(), fade.view(), weight.view(), imgproc::FloatOp::Mul);
        Image uncovered(region.width, region.height, Elem::U8, 1);
        imgproc::compare(source.mask.view().roi(local), uncovered.view(), imgproc::CmpOp::Eq, 0);
        imgproc::setTo(weight.view(), {0, 0, 0, 0}, uncovered.view());
        weights[i] = std::move(weight);
        imgproc::floatOp(sum.view().roi(region), weights[i].view(), sum.view().roi(region), imgproc::FloatOp::Add);
    }

    Image kept = stitching::filledImage(canvas.width, canvas.height, Elem::F32, 1, 0.0);
    for(std::size_t i = 0; i < input.size(); ++i) {
        if(weights[i].view().empty()) continue;
        const auto region = regions[i];
        Image share(region.width, region.height, Elem::F32, 1);
        imgproc::floatOp(weights[i].view(), sum.view().roi(region), share.view(), imgproc::FloatOp::Div);
        Image small(region.width, region.height, Elem::U8, 1);
        imgproc::compare(share.view(), small.view(), imgproc::CmpOp::Lt, MIN_WEIGHT);
        imgproc::setTo(weights[i].view(), {0, 0, 0, 0}, small.view());
        imgproc::floatOp(kept.view().roi(region), weights[i].view(), kept.view().roi(region), imgproc::FloatOp::Add);
    }

    Image blended = stitching::filledImage(canvas.width, canvas.height, Elem::U8, 1, 0.0);
    std::vector<Image> pieceWeights;
    for(std::size_t i = 0; i < input.size(); ++i) {
        if(weights[i].view().empty()) continue;
        const auto region = regions[i];
        imgproc::floatOp(weights[i].view(), kept.view().roi(region), weights[i].view(), imgproc::FloatOp::Div);
        imgproc::patchNaNs(weights[i].view(), 0.0);  // 0/0 where no source has weight; float division by zero is not defined by OpenCV
        Image used(region.width, region.height, Elem::U8, 1);
        imgproc::compare(weights[i].view(), used.view(), imgproc::CmpOp::Gt, 0);
        for(const auto& columns : pieceColumns(used.view())) {
            const RectI band{columns.start, 0, columns.end - columns.start, used.height()};
            const RectI rect = imgproc::boundingRect(used.view().roi(band)).offset({band.x, band.y});
            Piece piece;
            piece.source = i;
            piece.used = rect.offset({region.x, region.y});
            const RectI inSource = piece.used.offset({canvas.x - input[i].tl.x, canvas.y - input[i].tl.y});
            piece.map = mapRoi(input[i].map, inSource);
            pieceWeights.push_back(stitching::cloneImage(weights[i].view().roi(rect)));
            const auto weight = pieceWeights.back().view();
            piece.own = Image(rect.width, rect.height, Elem::U8, 1);
            imgproc::compare(weight, piece.own.view(), imgproc::CmpOp::Ge, 1.0f - MIN_WEIGHT);
            const auto shared = blended.view().roi(piece.used);
            for(int y = 0; y < rect.height; ++y) {
                const auto* w = weight.row<float>(y);
                const auto* own = piece.own.view().row<std::uint8_t>(y);
                auto* out = shared.row<std::uint8_t>(y);
                for(int x = 0; x < rect.width; ++x)
                    if(w[x] > 0 && own[x] == 0) out[x] = 255;
            }
            pieces.push_back(std::move(piece));
        }
    }

    std::vector<imgproc::ComponentStats> stats;
    for(int top = 0; top < canvas.height; top += STRIP_ROWS) {
        const RectI band{0, top, canvas.width, std::min(STRIP_ROWS, canvas.height - top)};
        Image labels(band.width, band.height, Elem::S32, 1);
        const int count = imgproc::connectedComponents8(blended.view().roi(band), labels.view(), stats);
        for(int label = 1; label < count; ++label) {
            const auto& s = stats[static_cast<std::size_t>(label)];
            const RectI inBand{s.left, s.top, s.width, s.height};
            Strip strip;
            strip.rect = inBand.offset({band.x, band.y});
            strip.mask = Image(inBand.width, inBand.height, Elem::U8, 1);
            imgproc::compare(labels.view().roi(inBand), strip.mask.view(), imgproc::CmpOp::Eq, label);
            for(std::size_t p = 0; p < pieces.size(); ++p) {
                const RectI part = strip.rect.intersect(pieces[p].used);
                if(part.empty()) continue;
                Image weight(part.width, part.height, Elem::U8, 1);
                imgproc::convertScale(pieceWeights[p].view().roi(part.offset({-pieces[p].used.x, -pieces[p].used.y})), weight.view(), 255.0);
                Image inStrip(part.width, part.height, Elem::U8, 1);
                imgproc::bitwise(weight.view(), strip.mask.view().roi(part.offset({-strip.rect.x, -strip.rect.y})), inStrip.view(), imgproc::BitwiseOp::And);
                if(imgproc::countNonZero(inStrip.view()) == 0) continue;
                strip.parts.push_back({p, part.offset({-strip.rect.x, -strip.rect.y}), std::move(weight)});
            }
            strips.push_back(std::move(strip));
        }
    }
}

void FixedBlender::compose(const std::vector<ConstImageView>& images, const ImageView& dst, int channels) {
    const ImageView out = channels == 3 ? dst : imgproc::ensureImage(gray, canvas.width, canvas.height, Elem::U8, 1);
    for(auto& piece : pieces) imgproc::ensureImage(piece.exposed, piece.used.width, piece.used.height, Elem::U8, channels);
    for(auto& strip : strips) {
        imgproc::ensureImage(strip.sum, strip.rect.width, strip.rect.height, Elem::F32, channels);
        imgproc::ensureImage(strip.blended, strip.rect.width, strip.rect.height, Elem::U8, channels);
    }
    const int bands = (canvas.height + STRIP_ROWS - 1) / STRIP_ROWS;
    std::vector<std::size_t> firstStrip(static_cast<std::size_t>(bands) + 1, strips.size());
    for(std::size_t s = strips.size(); s-- > 0;) firstStrip[static_cast<std::size_t>(strips[s].rect.y / STRIP_ROWS)] = s;
    for(int b = bands; b-- > 0;) firstStrip[b] = std::min(firstStrip[b], firstStrip[b + 1]);

    const double workNs = BLEND_NS_PER_PIXEL * static_cast<double>(canvas.width) * canvas.height;
    imgproc::parallelFor(bands, workNs, [&](int b) {
        const RectI band{0, b * STRIP_ROWS, canvas.width, std::min(STRIP_ROWS, canvas.height - b * STRIP_ROWS)};
        imgproc::setTo(out.roi(band), {0, 0, 0, 0});
        for(auto& piece : pieces) {
            const RectI rows = RectI{piece.used.x, band.y, piece.used.width, band.height}.intersect(piece.used);
            if(rows.empty()) continue;
            const RectI local = rows.offset({-piece.used.x, -piece.used.y});
            const auto exposed = piece.exposed.view().roi(local);
            imgproc::remapLinear(images[piece.source], exposed, mapRows(piece.map, local), borderMode);
            const auto& gain = gains[piece.source];
            if(gain != Gain{1.0, 1.0, 1.0, 1.0}) imgproc::gainU8(exposed, gain);
            imgproc::copyTo(exposed, out.roi(rows), piece.own.view().roi(local));
        }
        for(std::size_t s = firstStrip[b]; s < firstStrip[b + 1]; ++s) {
            auto& strip = strips[s];
            const auto sum = strip.sum.view();
            imgproc::setTo(sum, {0, 0, 0, 0});
            for(const auto& part : strip.parts) {
                const auto& piece = pieces[part.piece];
                const RectI inPiece = part.rect.offset({strip.rect.x - piece.used.x, strip.rect.y - piece.used.y});
                imgproc::accumulateProduct(piece.exposed.view().roi(inPiece), part.weight.view(), sum.roi(part.rect));
            }
            imgproc::convertScale(sum, strip.blended.view(), 1.0 / 255.0);
            imgproc::copyTo(strip.blended.view(), out.roi(strip.rect), strip.mask.view());
        }
        if(channels == 1) imgproc::grayToBgr(out.roi(band), dst.roi(band));
    });
}

void FixedBlender::blend(const std::vector<ConstImageView>& images, const ImageView& dst) {
    DAI_CHECK_V(images.size() == sourceCount, "Expected {} images to blend, got {}", sourceCount, images.size());
    bool oneChannel = true;
    for(std::size_t i = 0; i < images.size(); ++i) {
        DAI_CHECK_V(images[i].elem() == Elem::U8 && (images[i].channels() == 3 || images[i].channels() == 1),
                    "Blender input {} must be 8-bit with 1 or 3 channels, got {} channels",
                    i,
                    images[i].channels());
        oneChannel = oneChannel && images[i].channels() == 1;
    }
    updateGains(images, GAIN_UPDATE_RATE);
    for(const auto& gain : gains) oneChannel = oneChannel && gain[0] == gain[1] && gain[1] == gain[2];
    if(oneChannel) {
        compose(images, dst, 1);
        return;
    }
    bgr.resize(images.size());
    std::vector<ConstImageView> color(images.size());
    for(std::size_t i = 0; i < images.size(); ++i) color[i] = stitching::toBgr(images[i], bgr[i]);
    compose(color, dst, 3);
}

}  // namespace utilities
}  // namespace dai
