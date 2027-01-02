#include <set>

#include "../../../helpers/law_test.hpp"
#include "pipeline/node/Vpp/VppImpl.hpp"

namespace imgproc = dai::imgproc;
using dai::VppConfig;
using dai::gate::VppImpl;

namespace {

struct Pair {
    cv::Mat left, right;
};

imgproc::ImageView viewOf(const cv::Mat& m) {
    if(m.empty()) return {};
    const auto elem = m.depth() == CV_8U ? imgproc::Elem::U8 : m.depth() == CV_16U ? imgproc::Elem::U16 : imgproc::Elem::F32;
    return imgproc::ImageView::wrap(m.data, m.step * (m.rows - 1) + m.cols * m.elemSize(), m.cols, m.rows, static_cast<int64_t>(m.step), elem, m.channels());
}

Pair paint(VppImpl& vpp, const Pair& in, const cv::Mat& disparity, const cv::Mat& confidence = {}) {
    std::array<cv::Mat, 2> framed;
    cv::copyMakeBorder(in.left, framed[0], 2, 3, 5, 7, cv::BORDER_CONSTANT, 77);
    cv::copyMakeBorder(in.right, framed[1], 2, 3, 5, 7, cv::BORDER_CONSTANT, 77);
    const cv::Rect inner({5, 2}, in.left.size());
    vpp.process(viewOf(framed[0](inner)), viewOf(framed[1](inner)), viewOf(disparity), viewOf(confidence));
    const Pair out{framed[0](inner).clone(), framed[1](inner).clone()};
    for(auto& picture : framed) {
        picture(inner).setTo(77);
        REQUIRE(cv::countNonZero(picture != 77) == 0);
    }
    return out;
}

Pair paint(const VppConfig& config, const Pair& in, const cv::Mat& disparity, const cv::Mat& confidence = {}) {
    VppImpl vpp(config);
    return paint(vpp, in, disparity, confidence);
}

bool same(const Pair& a, const Pair& b) {
    return maxAbs(a.left, b.left) == 0 && maxAbs(a.right, b.right) == 0;
}

cv::Range patchInCell(int cell, int cells, int pixels, int largest) {
    const int first = (cell * pixels + cells - 1) / cells, end = (cell + 1) * pixels / cells;
    const int size = std::min(end - first, largest), start = first + (end - first - size) / 2;
    return {start, start + size};
}

VppConfig everywhere(VppConfig::PatchColoringType coloring, int patch) {
    VppConfig config;
    config.injectionParameters.useInjection = false;
    config.patchColoringType = coloring;
    config.maxPatchSize = static_cast<uint8_t>(patch);
    config.blending = 1;
    return config;
}

struct Counts {
    int painted = 0, hidden = 0, outside = 0, invalid = 0, wrong = 0;
};

void checkPatches(const VppConfig& config, const Pair& before, const Pair& after, const cv::Mat& disparity, Counts& counts) {
    const int w = before.left.cols, h = before.left.rows;
    const double blending = config.blending, tolerance = blending == 1 ? 0.51 : 1.01;
    cv::Mat left = before.left.clone(), right;
    before.right.convertTo(right, CV_64F);
    const auto colorAt = [&](int y, int x) { return (after.left.at<uint8_t>(y, x) - (1 - blending) * before.left.at<uint8_t>(y, x)) / blending; };
    for(int row = 0; row < disparity.rows; ++row) {
        const auto ys = patchInCell(row, disparity.rows, h, config.maxPatchSize);
        std::vector<bool> taken(w, false);
        for(int column = 0; column < disparity.cols; ++column) {
            const auto xs = patchInCell(column, disparity.cols, w, config.maxPatchSize);
            const double shift = static_cast<double>(disparity.at<float>(row, column)) * w / disparity.cols;
            if(shift <= 0) ++counts.invalid;
            if(shift <= 0 || xs.empty() || ys.empty()) continue;
            const int first = std::max(0, static_cast<int>(std::floor(xs.start - shift))), end = static_cast<int>(std::ceil(xs.end - shift));
            if(end <= first) {
                ++counts.outside;
                continue;
            }
            if(std::find(taken.begin() + first, taken.begin() + end, true) != taken.begin() + end) {
                ++counts.hidden;
                continue;
            }
            std::fill(taken.begin() + first, taken.begin() + end, true);
            ++counts.painted;
            const cv::Rect patch(xs.start, ys.start, xs.size(), ys.size());
            after.left(patch).copyTo(left(patch));
            const double reference = colorAt(ys.start, xs.start);
            for(int y = ys.start; y < ys.end; ++y) {
                for(int x = xs.start; x < xs.end; ++x) {
                    const double color = colorAt(y, x), rounding = 0.51 / blending;
                    counts.wrong += color < -rounding || color > 255 + rounding || (config.uniformPatch && std::abs(color - reference) > 2 * rounding);
                }
                for(int x = first; x < end; ++x) {
                    const double old = before.right.at<uint8_t>(y, x), position = x + shift;
                    const int neighbour = static_cast<int>(std::floor(position));
                    const auto pattern = [&](int at) { return at >= xs.start && at < xs.end ? colorAt(y, at) : old; };
                    const double mix =
                        cv::saturate_cast<double>(pattern(neighbour) * (neighbour + 1 - position) + pattern(neighbour + 1) * (position - neighbour));
                    right.at<double>(y, x) = blending * mix + (1 - blending) * old;
                }
            }
        }
    }
    cv::Mat rightAfter;
    after.right.convertTo(rightAfter, CV_64F);
    counts.wrong += cv::countNonZero(left != after.left) + cv::countNonZero(cv::abs(right - rightAfter) > tolerance);
}

}  // namespace

TEST_CASE("Each patch of the left picture is in the right picture at its disparity, patches never overlap and nothing else changes") {
    std::array<Counts, 4> total;
    const auto coloring = GENERATE(VppConfig::RANDOM, VppConfig::MAXDIST);
    const bool uniform = GENERATE(true, false);
    for(int round = 0; round < 80; ++round) {
        Rand r(round * 4 + uniform * 2 + coloring);
        const int form = round % 4;
        cv::Size cells{4 * r.integer(1, 15), 4 * r.integer(1, 5)};
        if(form == 3) cells = round % 8 == 3 ? cv::Size(r.integer(20, 60), 1) : cv::Size(1, r.integer(2, 20));
        int horizontal = 4, vertical = 4;
        if(form > 0) {
            horizontal = form == 2 ? r.integer(5, 25) : 4 * r.integer(1, 9);
            vertical = form == 2 ? r.integer(4, 25) : 4 * r.integer(1, 3);
        }
        const cv::Size size(cells.width * horizontal / 4, cells.height * vertical / 4);
        auto config = everywhere(coloring, r.integer(1, 12));
        if(round % 3) config.blending = static_cast<float>(r.real(0.02, 1));
        config.uniformPatch = uniform;
        config.maxNumThreads = std::array<int, 4>{1, 0, 2, 7}[r.integer(0, 3)];
        const bool whole = r.integer(0, 2) == 0;
        cv::Mat disparity(cells, CV_32FC1);
        for(int i = 0; i < cells.area(); ++i) {
            float& value = disparity.at<float>(i / cells.width, i % cells.width);
            value = r.integer(-8, (i % 3 ? 6 : cells.width + 3) * 16) / 16.f;
            if(whole) value = std::floor(value);
            if(r.integer(0, 9) == 0) value = r.integer(-2, 0);
        }
        const Pair before{randomImage(r, size.width, size.height), randomImage(r, size.width, size.height)};
        const auto after = paint(config, before, disparity);
        CAPTURE(round, cells, size, int(config.maxPatchSize), config.blending, config.maxNumThreads);
        checkPatches(config, before, after, disparity, total[form]);
        REQUIRE(total[form].wrong == 0);
        config.blending = 0;
        CHECK(same(paint(config, before, disparity), before));
    }
    for(const auto& counts : total) {
        CHECK(counts.painted > 40);
        CHECK(counts.hidden > 5);
        CHECK(counts.outside > 5);
        CHECK(counts.invalid > 5);
    }
}

TEST_CASE("MAXDIST paints black or white, the one that is farther from the most frequent value of the patch area") {
    Rand r(seeds(12));
    const int patch = r.integer(2, 9), cell = patch + r.integer(0, 3);
    const std::array<uint8_t, 6> levels{0, 60, 127, 128, 200, 255};
    const cv::Mat disparity(8, 30, CV_32FC1, cv::Scalar(1));
    Pair before{cv::Mat(8 * cell, 30 * cell, CV_8UC1), {}};
    for(int y = 0; y < before.left.rows; ++y) {
        for(int x = 0; x < before.left.cols; ++x) before.left.at<uint8_t>(y, x) = levels[r.integer(0, 1) ? x / cell % 6 : r.integer(0, 5)];
    }
    before.right = before.left;
    const auto after = paint(everywhere(VppConfig::MAXDIST, patch), before, disparity);
    int black = 0, white = 0;
    for(int i = 0; i < 8 * 30; ++i) {
        if(i % 30 == 0) continue;
        const auto xs = patchInCell(i % 30, 30, before.left.cols, patch), ys = patchInCell(i / 30, 8, before.left.rows, patch);
        std::array<int, 256> histogram{};
        for(int y = ys.start; y < ys.end; ++y) {
            for(int x = xs.start; x < xs.end; ++x) ++histogram[before.left.at<uint8_t>(y, x)];
        }
        const auto most = std::max_element(histogram.begin(), histogram.end());
        if(std::count(histogram.begin(), histogram.end(), *most) > 1) continue;
        const int color = most - histogram.begin() > 127 ? 0 : 255;
        (color ? white : black) += 1;
        REQUIRE(cv::countNonZero(after.left(ys, xs) != color) == 0);
    }
    CHECK(black > 20);
    CHECK(white > 20);
}

TEST_CASE("RANDOM gives each patch its own value, or each pixel when the patches are not uniform") {
    auto config = everywhere(VppConfig::RANDOM, 4);
    config.uniformPatch = GENERATE(true, false);
    const cv::Mat picture(80, 160, CV_8UC1, cv::Scalar(0)), disparity(20, 40, CV_32FC1, cv::Scalar(1));
    const auto after = paint(config, {picture, picture}, disparity);
    std::set<uint8_t> first;
    int flat = 0;
    for(int i = 0; i < 20 * 40; ++i) {
        if(i % 40 == 0) continue;
        const cv::Mat patch = after.left(cv::Rect(i % 40 * 4, i / 40 * 4, 4, 4)).clone();
        first.insert(patch.at<uint8_t>(0));
        flat += cv::countNonZero(patch != patch.at<uint8_t>(0)) == 0;
    }
    CHECK(first.size() > 150);
    CHECK(flat == (config.uniformPatch ? 20 * 39 : 0));
}

TEST_CASE("Injection paints only cells with little texture and a sure disparity") {
    Rand r(seeds(24));
    const int cell = r.integer(1, 5);
    const cv::Size cells(90, 60);
    VppConfig config = everywhere(VppConfig::MAXDIST, cell);
    config.uniformPatch = r.integer(0, 1) == 1;
    auto& injection = config.injectionParameters;
    injection.useInjection = true;
    injection.kernelSize = 1 + 2 * r.integer(1, 4);
    injection.textureThreshold = static_cast<float>(r.real(0, 700));
    injection.confidenceThreshold = static_cast<float>(r.real(0.5, 10));
    injection.useMorphology = r.integer(0, 1) == 1;
    const int iterations = injection.morphologyIterations = r.integer(1, 4);
    const bool withConfidence = r.integer(0, 1) == 1;
    cv::Mat picture(cells * cell, CV_8UC1, cv::Scalar(40)), confidence(cells, CV_32FC1, cv::Scalar(injection.confidenceThreshold));
    for(int x = 0; x < 30 * cell; ++x) picture.col(x).setTo(x / 2 % 2 ? 220 : 30);
    confidence.rowRange(0, 30).setTo(injection.confidenceThreshold + 0.0625);
    const auto paintedCells = [&](const cv::Mat& sure) {
        const cv::Mat changed = paint(config, {picture, picture}, cv::Mat(cells, CV_32FC1, cv::Scalar(1)), sure).left != picture;
        cv::Mat painted;
        cv::resize(changed, painted, cells, 0, 0, cv::INTER_AREA);
        return cv::Mat(painted > 0);
    };
    CAPTURE(cell, config.uniformPatch, injection.kernelSize, injection.useMorphology, iterations, withConfidence);
    const cv::Mat painted = paintedCells(withConfidence ? confidence : cv::Mat());
    const int border = 5 + (injection.useMorphology ? 2 * iterations : 0);
    const auto share = [&](int x, int y, int width, int height) {
        return cv::mean(painted(cv::Rect(x + border, y + border, width - 2 * border, height - 2 * border)))[0] / 255;
    };
    CHECK(share(30, 0, 60, 30) > 0.9);
    CHECK((withConfidence ? share(30, 30, 60, 30) == 0 : share(30, 30, 60, 30) > 0.9));
    CHECK(share(0, 0, 30, 60) == 0);

    config.uniformPatch = true;
    const auto middleOfStrip = [&](int width, float inside, float outside) {
        confidence.setTo(outside);
        confidence.colRange(58, 58 + width).setTo(inside);
        return paintedCells(confidence).at<uint8_t>(30, 58 + width / 2) == 255;
    };
    CHECK(middleOfStrip(1, 0, 100) == injection.useMorphology);
    CHECK(middleOfStrip(2 * iterations, 0, 100) == injection.useMorphology);
    CHECK_FALSE(middleOfStrip(2 * iterations + 2, 0, 100));
    CHECK(middleOfStrip(1, 100, 0) != injection.useMorphology);
    CHECK(middleOfStrip(2 * iterations + 1, 100, 0));

    injection.useMorphology = false;
    injection.textureThreshold = 0;
    picture.setTo(40);
    picture.colRange(40 * cell, picture.cols).setTo(220);
    config.maxPatchSize = 1;
    if(cell == 1) CHECK(cv::countNonZero(paintedCells({}).row(0)) == cells.width - 1 - (injection.kernelSize - 1));
    injection.useInjection = false;
    CHECK(cv::countNonZero(paintedCells(confidence)) == (cells.width - 1) * cells.height);
}

TEST_CASE("A picture does not depend on the pictures and the settings before it, or on the number of threads") {
    Rand r(seeds(6));
    VppConfig config;
    VppImpl reused(config);
    for(int step = 0; step < 6; ++step) {
        const int ratio = r.integer(1, 4), columns = r.integer(1, 40), rows = r.integer(1, 200);
        config = everywhere(VppConfig::MAXDIST, r.integer(1, 5));
        config.blending = static_cast<float>(r.real(0.1, 1));
        config.injectionParameters.useInjection = step % 2 == 1;
        config.injectionParameters.textureThreshold = 1500;
        config.maxNumThreads = 1;
        cv::Mat disparity(rows, columns, CV_32FC1), confidence(rows, columns, CV_32FC1);
        for(int i = 0; i < rows * columns; ++i) {
            disparity.at<float>(i / columns, i % columns) = r.integer(-3, 90) / 16.f;
            confidence.at<float>(i / columns, i % columns) = r.integer(0, 255) / 16.f;
        }
        const Pair before{randomImage(r, columns * ratio, rows * ratio), randomImage(r, columns * ratio, rows * ratio)};
        const auto fresh = paint(config, before, disparity, step % 3 ? confidence : cv::Mat());
        config.maxNumThreads = r.integer(2, 8);
        reused.setConfig(config);
        CHECK(same(paint(reused, before, disparity, step % 3 ? confidence : cv::Mat()), fresh));
    }
}

TEST_CASE("Pictures that are empty or have a wrong type are refused and stay as they are") {
    VppConfig config;
    config.maxPatchSize = 2;
    config.injectionParameters.useInjection = GENERATE(true, false);
    const cv::Mat gray(20, 40, CV_8UC1, cv::Scalar(9)), color(20, 40, CV_8UC3, cv::Scalar(9)), deep(20, 40, CV_16UC1, cv::Scalar(9));
    const cv::Mat disparity(10, 20, CV_32FC1, cv::Scalar(2)), integers(10, 20, CV_16UC1, cv::Scalar(2)), sure(10, 20, CV_32FC1, cv::Scalar(5));
    const auto refused = [&](const cv::Mat& left, const cv::Mat& right, const cv::Mat& prior, const cv::Mat& confidence) {
        const Pair pictures{left.clone(), right.clone()};
        VppImpl vpp(config);
        CHECK_THROWS_AS(vpp.process(viewOf(pictures.left), viewOf(pictures.right), viewOf(prior), viewOf(confidence)), std::runtime_error);
        CHECK(same(pictures, {left, right}));
    };
    refused({}, gray, disparity, sure);
    refused(gray, {}, disparity, sure);
    refused(gray, gray, {}, sure);
    refused(color, gray, disparity, sure);
    refused(gray, deep, disparity, sure);
    refused(gray, gray, integers, sure);
    refused(gray, gray, disparity, integers);
    if(config.injectionParameters.useInjection) refused(gray, gray, disparity, sure.rowRange(0, 9));
    CHECK_FALSE(same(paint(config, {gray, gray}, disparity, sure), {gray, gray}));
}
