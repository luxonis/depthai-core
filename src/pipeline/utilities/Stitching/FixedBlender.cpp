#include "FixedBlender.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

#include "StitchingCompositing.hpp"
#include "pipeline/utilities/Image/BilinearRemap.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace utilities {

namespace {

constexpr float MIN_WEIGHT = 1.0f / 256.0f;
constexpr int STRIP_ROWS = 32;
constexpr int MIN_PIECE_GAP = 32;
constexpr double PIXELS_PER_THREAD = 65536;

std::vector<cv::Range> pieceColumns(const cv::Mat& used) {
    cv::Mat columns;
    cv::reduce(used, columns, 0, cv::REDUCE_MAX);
    std::vector<cv::Range> ranges;
    int begin = -1;
    int lastUsed = -1;
    for(int x = 0; x < columns.cols; ++x) {
        if(columns.at<uint8_t>(0, x) == 0) continue;
        if(begin < 0) {
            begin = x;
        } else if(x - lastUsed > MIN_PIECE_GAP) {
            ranges.emplace_back(begin, lastUsed + 1);
            begin = x;
        }
        lastUsed = x;
    }
    if(begin >= 0) ranges.emplace_back(begin, lastUsed + 1);
    return ranges;
}

constexpr int OVERLAP_SAMPLES = 4096;
constexpr int MIN_OVERLAP_SAMPLES = 16;
constexpr int SATURATED = 250;
constexpr double GAIN_UPDATE_RATE = 0.1;

struct Overlap {
    size_t i;
    size_t j;
    double pixels;
    cv::Scalar meanI;
    cv::Scalar meanJ;
};

std::vector<cv::Scalar> solveChannelGains(const std::vector<Overlap>& overlaps, int count) {
    constexpr double PRIOR = 1e-3;
    const int rows = static_cast<int>(overlaps.size());
    double total = 1.0;
    for(const auto& overlap : overlaps) total += std::sqrt(overlap.pixels);
    std::vector<cv::Scalar> gains(count, cv::Scalar(1.0, 1.0, 1.0, 1.0));
    for(int channel = 0; channel < 3; ++channel) {
        cv::Mat A = cv::Mat::zeros(rows + count + 1, count, CV_64F);
        cv::Mat b = cv::Mat::zeros(A.rows, 1, CV_64F);
        for(int r = 0; r < rows; ++r) {
            const auto& overlap = overlaps[r];
            const double weight = std::sqrt(overlap.pixels) / std::max(1.0, 0.5 * (overlap.meanI[channel] + overlap.meanJ[channel]));
            A.at<double>(r, static_cast<int>(overlap.i)) = weight * overlap.meanI[channel];
            A.at<double>(r, static_cast<int>(overlap.j)) = -weight * overlap.meanJ[channel];
        }
        for(int i = 0; i < count; ++i) {
            A.at<double>(rows + i, i) = PRIOR * total;
            b.at<double>(rows + i) = PRIOR * total;
        }
        A.row(A.rows - 1).setTo(total);
        b.at<double>(A.rows - 1) = total * count;
        cv::Mat solution;
        cv::solve(A, b, solution, cv::DECOMP_SVD);
        for(int i = 0; i < count; ++i) gains[i][channel] = std::clamp(solution.at<double>(i), 0.5, 2.0);
    }
    return gains;
}

cv::Point sampledFrom(const FixedBlender::Source& source, const cv::Point& warped) {
    if(source.map1.type() == CV_16SC2) {
        const auto& value = source.map1.at<cv::Vec2s>(warped);
        return {value[0], value[1]};
    }
    if(source.map1.type() == CV_32FC2) {
        const auto& value = source.map1.at<cv::Vec2f>(warped);
        return {cvRound(value[0]), cvRound(value[1])};
    }
    return {cvRound(source.map1.at<float>(warped)), cvRound(source.map2.at<float>(warped))};
}

std::vector<cv::Mat> findSeamMasks(const cv::Size& canvas,
                                   const std::vector<cv::Point>& corners,
                                   const std::vector<cv::Mat>& images,
                                   const std::vector<cv::Mat>& masks,
                                   cv::detail::SeamFinder& finder,
                                   double megapixels) {
    const double scale = megapixels > 0.0 ? std::min(1.0, std::sqrt(megapixels * 1e6 / static_cast<double>(canvas.area()))) : 1.0;
    std::vector<cv::Point> seamCorners;
    std::vector<cv::UMat> seamImages;
    std::vector<cv::UMat> seamMasks;
    for(size_t i = 0; i < images.size(); ++i) {
        const cv::Size size(std::max(1, static_cast<int>(std::lround(images[i].cols * scale))),
                            std::max(1, static_cast<int>(std::lround(images[i].rows * scale))));
        cv::Mat image;
        cv::Mat mask;
        cv::resize(images[i], image, size, 0, 0, cv::INTER_LINEAR_EXACT);
        cv::resize(masks[i], mask, size, 0, 0, cv::INTER_NEAREST);
        image.convertTo(image, CV_32F);
        seamCorners.emplace_back(static_cast<int>(std::lround(corners[i].x * scale)), static_cast<int>(std::lround(corners[i].y * scale)));
        seamImages.push_back(image.getUMat(cv::ACCESS_READ));
        seamMasks.push_back(mask.getUMat(cv::ACCESS_RW));
    }
    finder.find(seamImages, seamCorners, seamMasks);

    std::vector<cv::Mat> result;
    result.reserve(images.size());
    for(size_t i = 0; i < images.size(); ++i) {
        cv::Mat seamMask;
        cv::dilate(seamMasks[i].getMat(cv::ACCESS_READ), seamMask, cv::Mat());
        cv::resize(seamMask, seamMask, masks[i].size(), 0, 0, cv::INTER_LINEAR);
        result.push_back(seamMask & masks[i]);
    }
    return result;
}

}  // namespace

void FixedBlender::updateGains(const std::vector<cv::Mat>& images, double rate) {
    if(overlapSamples.empty()) return;
    std::vector<Overlap> overlaps;
    overlaps.reserve(overlapSamples.size());
    for(const auto& samples : overlapSamples) {
        const cv::Mat& first = images[samples.first];
        const cv::Mat& second = images[samples.second];
        cv::Vec3d sumFirst(0.0, 0.0, 0.0);
        cv::Vec3d sumSecond(0.0, 0.0, 0.0);
        int used = 0;
        for(size_t k = 0; k < samples.inFirst.size(); ++k) {
            const auto& a = first.at<cv::Vec3b>(std::clamp(samples.inFirst[k].y, 0, first.rows - 1), std::clamp(samples.inFirst[k].x, 0, first.cols - 1));
            const auto& b = second.at<cv::Vec3b>(std::clamp(samples.inSecond[k].y, 0, second.rows - 1), std::clamp(samples.inSecond[k].x, 0, second.cols - 1));
            if(std::max({a[0], a[1], a[2], b[0], b[1], b[2]}) >= SATURATED) continue;  // Clipped: no exposure ratio
            sumFirst += cv::Vec3d(a[0], a[1], a[2]);
            sumSecond += cv::Vec3d(b[0], b[1], b[2]);
            ++used;
        }
        if(used < MIN_OVERLAP_SAMPLES) continue;
        overlaps.push_back({samples.first, samples.second, samples.pixels, cv::Scalar(sumFirst / used), cv::Scalar(sumSecond / used)});
    }
    if(overlaps.empty()) return;  // e.g. every overlap clipped: keep the gains
    const auto target = solveChannelGains(overlaps, static_cast<int>(sourceCount));
    for(size_t i = 0; i < gains.size(); ++i) {
        for(int channel = 0; channel < 3; ++channel) gains[i][channel] += rate * (target[i][channel] - gains[i][channel]);
    }
}

std::vector<cv::Mat> FixedBlender::prepareBlended(const cv::Rect& canvasRect,
                                                  std::vector<Source> sources,
                                                  const std::vector<cv::Mat>& images,
                                                  cv::detail::SeamFinder& finder,
                                                  double seamResolution,
                                                  int border) {
    DAI_CHECK_V(images.size() == sources.size(), "Expected {} images to prepare the blender, got {}", sources.size(), images.size());
    std::vector<cv::Point> corners;
    std::vector<cv::Mat> masks;
    std::vector<cv::Mat> warped(sources.size());
    for(size_t i = 0; i < sources.size(); ++i) {
        DAI_CHECK_V(images[i].type() == CV_8UC3, "Blender input {} must be CV_8UC3, got type {}", i, images[i].type());
        corners.push_back(sources[i].tl);
        masks.push_back(sources[i].mask);
        cv::remap(images[i], warped[i], sources[i].map1, sources[i].map2, cv::INTER_LINEAR, border);
    }
    auto seamMasks = findSeamMasks(canvasRect.size(), corners, warped, masks, finder, seamResolution);
    for(size_t i = 0; i < sources.size(); ++i) sources[i].seamMask = seamMasks[i];
    prepare(canvasRect, sources, static_cast<int>(std::lround(stitching::blendWidth(canvasRect.size()))), border);

    for(size_t i = 0; i < sources.size(); ++i) {  // Overlap samples in source coordinates, so the gains follow auto exposure
        for(size_t j = i + 1; j < sources.size(); ++j) {
            const cv::Rect overlap = cv::Rect(corners[i], masks[i].size()) & cv::Rect(corners[j], masks[j].size());
            if(overlap.area() == 0) continue;
            const cv::Rect inI = overlap - corners[i];
            const cv::Rect inJ = overlap - corners[j];
            const cv::Mat both = masks[i](inI) & masks[j](inJ);
            const int pixels = cv::countNonZero(both);
            if(pixels == 0) continue;
            OverlapSamples samples{i, j, static_cast<double>(pixels), {}, {}};
            const int step = std::max(1, static_cast<int>(std::sqrt(static_cast<double>(pixels) / OVERLAP_SAMPLES)));
            for(int y = 0; y < both.rows; y += step) {
                for(int x = 0; x < both.cols; x += step) {
                    if(both.at<uint8_t>(y, x) == 0) continue;
                    samples.inFirst.push_back(sampledFrom(sources[i], inI.tl() + cv::Point(x, y)));
                    samples.inSecond.push_back(sampledFrom(sources[j], inJ.tl() + cv::Point(x, y)));
                }
            }
            overlapSamples.push_back(std::move(samples));
        }
    }
    updateGains(images, 1.0);
    return seamMasks;
}

void FixedBlender::prepare(const cv::Rect& canvasRect, const std::vector<Source>& input, int bandWidth, int border) {
    DAI_CHECK_V(!input.empty(), "The fixed blender needs at least one source");
    DAI_CHECK_V(canvasRect.area() > 0, "The fixed blender needs a non-empty canvas");
    DAI_CHECK_V(border == cv::BORDER_CONSTANT || border == cv::BORDER_REFLECT, "The fixed blender needs BORDER_CONSTANT or BORDER_REFLECT, got {}", border);
    canvas = canvasRect;
    sourceCount = input.size();
    borderMode = border;
    pieces.clear();
    strips.clear();
    overlapSamples.clear();
    gains.clear();
    for(const auto& source : input) gains.push_back(source.gain);
    const cv::Rect bounds(cv::Point(0, 0), canvas.size());
    const int kernel = std::max(1, bandWidth) | 1;
    const int margin = kernel / 2 + 1;

    std::vector<cv::Rect> regions(input.size());
    std::vector<cv::Mat> weights(input.size());
    cv::Mat sum = cv::Mat::zeros(canvas.size(), CV_32F);
    for(size_t i = 0; i < input.size(); ++i) {
        const auto& source = input[i];
        DAI_CHECK_V(source.mask.size() == source.seamMask.size() && source.map1.size() == source.mask.size(),
                    "Fixed blender source {} needs a seam mask and maps sized like its mask",
                    i);
        const cv::Rect placed = cv::Rect(source.tl - canvas.tl(), source.mask.size()) & bounds;
        cv::Rect region = placed;
        if(region.area() > 0) {
            const cv::Rect seam = cv::boundingRect(source.seamMask(placed - (source.tl - canvas.tl())));
            region = cv::Rect(seam.x + placed.x - margin, seam.y + placed.y - margin, seam.width + 2 * margin, seam.height + 2 * margin) & placed;
        }
        regions[i] = region;
        if(region.area() == 0) continue;

        const cv::Rect local = region - (source.tl - canvas.tl());
        cv::Mat weight;
        source.seamMask(local).convertTo(weight, CV_32F, 1.0 / 255.0);
        cv::blur(weight, weight, cv::Size(kernel, kernel), cv::Point(-1, -1), cv::BORDER_REPLICATE);
        cv::Mat padded;  // The border of the warped image counts as uncovered for the fade
        cv::copyMakeBorder(source.mask, padded, 1, 1, 1, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
        cv::Mat distance;
        cv::distanceTransform(padded, distance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
        cv::Mat fade = cv::min(distance(local + cv::Point(1, 1)) / std::max(1, kernel / 2), 1.0);
        weight = weight.mul(fade);
        weight.setTo(0.0f, source.mask(local) == 0);
        weights[i] = weight;
        sum(region) += weight;
    }

    cv::Mat kept = cv::Mat::zeros(canvas.size(), CV_32F);
    for(size_t i = 0; i < input.size(); ++i) {
        if(weights[i].empty()) continue;
        cv::Mat share;
        cv::divide(weights[i], sum(regions[i]), share);
        weights[i].setTo(0.0f, share < MIN_WEIGHT);
        kept(regions[i]) += weights[i];
    }

    cv::Mat blended = cv::Mat::zeros(canvas.size(), CV_8U);
    std::vector<cv::Mat> pieceWeights;
    for(size_t i = 0; i < input.size(); ++i) {
        if(weights[i].empty()) continue;
        cv::divide(weights[i], kept(regions[i]), weights[i]);
        cv::patchNaNs(weights[i], 0.0);  // 0/0 where no source has weight; float division by zero is not defined by OpenCV
        const cv::Mat used = weights[i] > 0;
        for(const auto& columns : pieceColumns(used)) {
            const cv::Rect band(columns.start, 0, columns.size(), used.rows);
            const cv::Rect rect = cv::boundingRect(used(band)) + band.tl();
            Piece piece;
            piece.source = i;
            piece.used = rect + regions[i].tl();
            const cv::Rect inSource = piece.used - (input[i].tl - canvas.tl());
            cv::convertMaps(input[i].map1(inSource), input[i].map2.empty() ? cv::Mat() : input[i].map2(inSource), piece.map1, piece.map2, CV_16SC2);
            pieceWeights.push_back(weights[i](rect).clone());
            piece.own = pieceWeights.back() >= 1.0f - MIN_WEIGHT;
            blended(piece.used) |= (pieceWeights.back() > 0) & ~piece.own;
            pieces.push_back(std::move(piece));
        }
    }

    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    for(int top = 0; top < canvas.height; top += STRIP_ROWS) {
        const cv::Rect band(0, top, canvas.width, std::min(STRIP_ROWS, canvas.height - top));
        const int count = cv::connectedComponentsWithStats(blended(band), labels, stats, centroids, 8, CV_32S);
        for(int label = 1; label < count; ++label) {
            const cv::Rect inBand(stats.at<int>(label, cv::CC_STAT_LEFT),
                                  stats.at<int>(label, cv::CC_STAT_TOP),
                                  stats.at<int>(label, cv::CC_STAT_WIDTH),
                                  stats.at<int>(label, cv::CC_STAT_HEIGHT));
            Strip strip;
            strip.rect = inBand + band.tl();
            strip.mask = labels(inBand) == label;
            for(size_t p = 0; p < pieces.size(); ++p) {
                const cv::Rect part = strip.rect & pieces[p].used;
                if(part.area() == 0) continue;
                cv::Mat weight;
                pieceWeights[p](part - pieces[p].used.tl()).convertTo(weight, CV_8U, 255.0);
                if(cv::countNonZero(weight & strip.mask(part - strip.rect.tl())) == 0) continue;
                cv::Mat weight3;
                cv::merge(std::vector<cv::Mat>{weight, weight, weight}, weight3);
                strip.parts.push_back({p, part - strip.rect.tl(), weight3});
            }
            strips.push_back(std::move(strip));
        }
    }
}

cv::Mat FixedBlender::blend(const std::vector<cv::Mat>& images) {
    DAI_CHECK_V(images.size() == sourceCount, "Expected {} images to blend, got {}", sourceCount, images.size());
    for(size_t i = 0; i < images.size(); ++i) {
        DAI_CHECK_V(images[i].type() == CV_8UC3 && !images[i].empty(), "Blender input {} must be a CV_8UC3 image, got type {}", i, images[i].type());
    }
    updateGains(images, GAIN_UPDATE_RATE);
    cv::Mat result = cv::Mat::zeros(canvas.size(), CV_8UC3);
    std::vector<cv::Mat> exposed(pieces.size());
    for(size_t i = 0; i < pieces.size(); ++i) {
        const auto& piece = pieces[i];
        const cv::Mat& image = images[piece.source];
        cv::Mat exposure;  // The exposed value of every input value, empty without a gain
        if(gains[piece.source] != cv::Scalar::all(1.0)) {
            exposure.create(1, 256, CV_8UC3);
            for(int value = 0; value < 256; ++value) exposure.at<cv::Vec3b>(value) = cv::Vec3b::all(static_cast<uint8_t>(value));
            cv::multiply(exposure, gains[piece.source], exposure);
        }
        exposed[i].create(piece.map1.size(), CV_8UC3);
        cv::Mat target = result(piece.used);
        cv::parallel_for_(
            cv::Range(0, exposed[i].rows),
            [&](const cv::Range& rows) {
                cv::Mat output = exposed[i].rowRange(rows);
#ifdef __aarch64__
                static const uint8_t black[3] = {};
                const detail::RemapSource source{image.data, static_cast<int64_t>(image.step), image.cols, image.rows, black};
                const auto remapRow = borderMode == cv::BORDER_REFLECT ? detail::remapRow<3, true> : detail::remapRow<3, false>;
                for(int y = rows.start; y < rows.end; ++y) {
                    remapRow(source, piece.map1.ptr<int16_t>(y), piece.map2.ptr<uint16_t>(y), exposed[i].ptr(y), exposed[i].cols);
                }
#else  // Same values as remapRow, which is slower without NEON
                cv::remap(image, output, piece.map1.rowRange(rows), piece.map2.rowRange(rows), cv::INTER_LINEAR, borderMode);
#endif
                if(!exposure.empty()) cv::LUT(output, exposure, output);
                output.copyTo(target.rowRange(rows), piece.own.rowRange(rows));
            },
            static_cast<double>(exposed[i].total()) / PIXELS_PER_THREAD);
    }

    for(const auto& strip : strips) {
        cv::Mat sum = cv::Mat::zeros(strip.rect.size(), CV_32FC3);
        for(const auto& part : strip.parts) {
            const cv::Rect inPiece = part.rect + strip.rect.tl() - pieces[part.piece].used.tl();
            cv::Mat region = sum(part.rect);
            cv::accumulateProduct(exposed[part.piece](inPiece), part.weight, region);
        }
        cv::Mat blended;
        sum.convertTo(blended, CV_8U, 1.0 / 255.0);
        blended.copyTo(result(strip.rect), strip.mask);
    }
    return result;
}

}  // namespace utilities
}  // namespace dai
