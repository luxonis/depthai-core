#include <algorithm>
#include <atomic>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Runtime.hpp"

using dai::ImgFrame;
using dai::imgproc::Elem;
using Type = ImgFrame::Type;

TEST_CASE("core: ImageView checks the buffer and allows a short last row", "[imgproc][core]") {
    std::vector<std::uint8_t> buf(10 * 3 + 8);
    const auto v = dai::imgproc::ConstImageView::wrap(buf.data(), buf.size(), 4, 4, 10, Elem::U16, 1);
    REQUIRE(v.spanBytes() == 38);
    REQUIRE(v.row<std::uint16_t>(3) == reinterpret_cast<const std::uint16_t*>(buf.data() + 30));
    REQUIRE_THROWS_WITH(dai::imgproc::ConstImageView::wrap(buf.data(), buf.size() - 1, 4, 4, 10, Elem::U16, 1),
                        Catch::Matchers::ContainsSubstring("a buffer of 37 bytes is too small for 4 rows of 8 bytes with stride 10"));
    REQUIRE_THROWS(dai::imgproc::ConstImageView::wrap(buf.data(), buf.size(), 4, 4, 7, Elem::U16, 1));
    REQUIRE_NOTHROW(dai::imgproc::ConstImageView::wrap(buf.data(), 8, 4, 1, 0, Elem::U16, 1));
    REQUIRE_THROWS(dai::imgproc::ConstImageView::wrap(nullptr, 8, 4, 1, 8, Elem::U16, 1));
    const auto r = v.roi({1, 2, 2, 2});
    REQUIRE(r.data() == buf.data() + 2 * 10 + 2);
    REQUIRE(r.size() == dai::imgproc::Size{2, 2});
    REQUIRE_THROWS(v.roi({3, 0, 2, 1}));
    constexpr int kMax = std::numeric_limits<int>::max();
    for(const auto& rect : {dai::imgproc::RectI{1, 0, kMax, 1}, {0, 1, 1, kMax}, {kMax, 0, 1, 1}, {kMax, kMax, kMax, kMax}, {-1, 0, 2, 2}}) {
        REQUIRE_THROWS_AS(v.roi(rect), std::runtime_error);
    }
    REQUIRE_THROWS_AS(dai::imgproc::ConstImageView::wrap(buf.data(), buf.size(), 1, 5, std::int64_t{1} << 62, Elem::U8, 1), std::runtime_error);
}

TEST_CASE("core: RectI and Mat3 follow cv::Rect and cv::invert", "[imgproc][core]") {
    using dai::imgproc::RectI;
    REQUIRE(RectI{0, 0, 10, 10}.intersect({5, 5, 10, 10}) == RectI{5, 5, 5, 5});
    REQUIRE(RectI{0, 0, 10, 10}.intersect({10, 0, 5, 5}) == RectI{});
    REQUIRE(RectI{-5, -5, 10, 10}.intersect({0, 0, 10, 10}) == RectI{0, 0, 5, 5});
    REQUIRE(RectI{0, 0, 10, 10}.unite({20, 5, 1, 1}) == RectI{0, 0, 21, 10});
    REQUIRE(RectI{}.unite({2, 3, 4, 5}) == RectI{2, 3, 4, 5});
    REQUIRE(RectI{1, 2, 3, 4}.offset({10, 20}) == RectI{11, 22, 3, 4});

    using dai::imgproc::Mat3;
    Mat3 inv;
    REQUIRE(Mat3({2, 0, 0, 0, 4, 0, 0, 0, 8}).invert(inv));
    REQUIRE(inv == Mat3({0.5, 0, 0, 0, 0.25, 0, 0, 0, 0.125}));
    REQUIRE_FALSE(Mat3({1, 2, 3, 2, 4, 6, 0, 0, 1}).invert(inv));
    REQUIRE(inv == Mat3());
    REQUIRE(Mat3({1, 2, 3, 4, 5, 6, 7, 8, 9}) * Mat3::identity() == Mat3({1, 2, 3, 4, 5, 6, 7, 8, 9}));
    REQUIRE(Mat3({1, 2, 3, 4, 5, 6, 7, 8, 9}).transposed()(0, 2) == 7);
    REQUIRE_FALSE(std::signbit((Mat3({-0.0, 0, 0, 0, 1, 0, 0, 0, 1}) * Mat3::identity())(0, 0)));
}

TEST_CASE("core: Image and UninitMemory have the requested size", "[imgproc][core]") {
    dai::imgproc::Image img(33, 7, Elem::F32, 2);
    REQUIRE(img.view().stride() == 33 * 2 * 4);
    {
        dai::imgproc::Image moved(std::move(img));
        REQUIRE(img.view().empty());  // NOLINT(bugprone-use-after-move): the test checks the moved-from state
        REQUIRE(img.width() == 0);
        REQUIRE(img.height() == 0);
        REQUIRE(moved.width() == 33);
    }
    auto reused = dai::imgproc::ensureImage(img, 33, 7, Elem::F32, 2);
    REQUIRE_FALSE(reused.empty());
    reused.row<float>(0)[0] = 42.0f;
    {
        dai::imgproc::Image assigned;
        assigned = std::move(img);
        REQUIRE(img.view().empty());  // NOLINT(bugprone-use-after-move): the test checks the moved-from state
        REQUIRE(assigned.view().row<float>(0)[0] == 42.0f);
    }
    auto reusedAfterAssign = dai::imgproc::ensureImage(img, 33, 7, Elem::F32, 2);
    reusedAfterAssign.row<float>(0)[0] = 7.0f;
    REQUIRE(img.view().row<float>(0)[0] == 7.0f);

    dai::imgproc::UninitMemory m(1000);
    REQUIRE(m.getSize() == 1000);
    m.setSize(10);
    REQUIRE(m.getData().size() == 10);
    m.setSize(1001);
    REQUIRE(m.getData().size() == 1001);
}

namespace {
struct Expected {
    Type type;
    Elem elem;
    int channels[3];
    int planes;
};

struct PlaneSpec {
    std::int64_t offset, stride;
    int width, height, channels;
};

std::vector<PlaneSpec> specOf(const ImgFrame& f, const Expected& e) {
    const int w = static_cast<int>(f.getWidth()), h = static_cast<int>(f.getHeight());
    const std::int64_t s = f.fb.stride;
    switch(e.planes) {
        case 1:
            return {{0, s, w, h, e.channels[0]}};
        case 2:
            return {{0, s, w, h, 1}, {static_cast<std::int64_t>(f.fb.p2Offset - f.fb.p1Offset), s, w / 2, h / 2, 2}};
        default:
            if(e.type == Type::YUV420p) {
                const std::int64_t u = f.fb.p2Offset - f.fb.p1Offset;
                return {{0, s, w, h, 1}, {u, s / 2, w / 2, h / 2, 1}, {u + f.fb.p3Offset - f.fb.p2Offset, s / 2, w / 2, h / 2, 1}};
            }
            return {{f.fb.p1Offset, s, w, h, 1}, {f.fb.p2Offset, s, w, h, 1}, {f.fb.p3Offset, s, w, h, 1}};
    }
}

const std::vector<Expected> kTypes = {
    {Type::BGR888i, Elem::U8, {3}, 1},
    {Type::RGB888i, Elem::U8, {3}, 1},
    {Type::YUV422i, Elem::U8, {2}, 1},
    {Type::RAW8, Elem::U8, {1}, 1},
    {Type::GRAY8, Elem::U8, {1}, 1},
    {Type::GRAYF16, Elem::F16, {1}, 1},
    {Type::RAW16, Elem::U16, {1}, 1},
    {Type::RAW14, Elem::U16, {1}, 1},
    {Type::RAW12, Elem::U16, {1}, 1},
    {Type::RAW10, Elem::U16, {1}, 1},
    {Type::RAW32, Elem::S32, {1}, 1},
    {Type::RGB161616, Elem::U16, {3}, 1},
    {Type::RGBF16F16F16i, Elem::F16, {3}, 1},
    {Type::BGRF16F16F16i, Elem::F16, {3}, 1},
    {Type::RGB888p, Elem::U8, {1, 1, 1}, 3},
    {Type::BGR888p, Elem::U8, {1, 1, 1}, 3},
    {Type::RGBF16F16F16p, Elem::F16, {1, 1, 1}, 3},
    {Type::BGRF16F16F16p, Elem::F16, {1, 1, 1}, 3},
    {Type::NV12, Elem::U8, {1, 2}, 2},
    {Type::NV21, Elem::U8, {1, 2}, 2},
    {Type::YUV420p, Elem::U8, {1, 1, 1}, 3},
};
}  // namespace

TEST_CASE("core: planeView of every ImgFrame type: padding, short last row, plane offsets, too little data", "[imgproc][core]") {
    const int w = 6, h = 4;
    for(const auto& e : kTypes) {
        CAPTURE(static_cast<int>(e.type));
        const auto es = static_cast<unsigned>(dai::imgproc::elemSize(e.elem));
        ImgFrame f;
        f.setType(e.type);
        f.setSize(w, h);
        const unsigned row = static_cast<unsigned>(w) * es * static_cast<unsigned>(e.planes == 1 ? e.channels[0] : 1);
        f.fb.stride = row + 2 * es * 5;
        if(e.planes == 2) {
            f.fb.p1Offset = 0;
            f.fb.p2Offset = f.fb.p3Offset = f.fb.stride * h + 16;
        } else if(e.type == Type::YUV420p) {
            f.fb.p2Offset = f.fb.stride * h + 20;
            f.fb.p3Offset = f.fb.p2Offset + (f.fb.stride / 2) * (h / 2) + 6;
        } else if(e.planes == 3) {
            const unsigned plane = f.fb.stride * h + 8;
            f.fb.p1Offset = 2 * plane;
            f.fb.p2Offset = 0;
            f.fb.p3Offset = plane;
        }
        const auto spec = specOf(f, e);
        std::int64_t required = 0;
        for(const auto& p : spec) {
            const std::int64_t end = p.offset + p.stride * (p.height - 1) + static_cast<std::int64_t>(es) * p.channels * p.width;
            required = std::max(required, end);
        }
        f.setData(std::vector<std::uint8_t>(static_cast<std::size_t>(required)));
        REQUIRE(dai::imgproc::planeCount(e.type) == e.planes);
        const auto all = dai::imgproc::planes(f);
        REQUIRE(all.count == e.planes);
        for(int i = 0; i < e.planes; ++i) {
            CAPTURE(i);
            const auto v = dai::imgproc::planeView(static_cast<const ImgFrame&>(f), i);
            REQUIRE(v.data() == f.getData().data() + spec[static_cast<std::size_t>(i)].offset);
            REQUIRE(v.stride() == spec[static_cast<std::size_t>(i)].stride);
            REQUIRE(v.width() == spec[static_cast<std::size_t>(i)].width);
            REQUIRE(v.height() == spec[static_cast<std::size_t>(i)].height);
            REQUIRE(v.channels() == e.channels[i]);
            REQUIRE(v.elem() == e.elem);
            REQUIRE(all.view[static_cast<std::size_t>(i)].data() == v.data());
        }
        f.setData(std::vector<std::uint8_t>(static_cast<std::size_t>(required - 1)));
        REQUIRE_THROWS_WITH(dai::imgproc::planes(f),
                            "ImgFrame doesn't have enough data to encode specified frame, required " + std::to_string(required) + ", actual "
                                + std::to_string(required - 1) + ". Maybe metadataOnly transfer was made?");
    }
}

TEST_CASE("core: a plane view keeps the memory of its frame", "[imgproc][core]") {
    ImgFrame frame;
    frame.setType(Type::GRAY8).setSize(8, 4);
    frame.setData(std::vector<std::uint8_t>(32, 7));
    const std::weak_ptr<dai::Memory> memory = frame.data;
    {
        const auto view = dai::imgproc::planeView(static_cast<const ImgFrame&>(frame), 0).roi({2, 1, 4, 2});
        frame.data = nullptr;
        REQUIRE_FALSE(memory.expired());
        REQUIRE(*view.data() == 7);
    }
    REQUIRE(memory.expired());
}

TEST_CASE("core: planeView fallbacks of a frame without stride and offsets, and invalid frames", "[imgproc][core]") {
    ImgFrame nv12;
    nv12.setType(Type::NV12);
    nv12.setSize(8, 4);
    nv12.setData(std::vector<std::uint8_t>(48));
    REQUIRE(dai::imgproc::planeView(nv12, 1).data() == nv12.getData().data() + 32);
    REQUIRE(dai::imgproc::planeView(nv12, 1).stride() == 8);

    ImgFrame bgrp;
    bgrp.setType(Type::BGR888p);
    bgrp.setSize(5, 3);
    bgrp.setData(std::vector<std::uint8_t>(45));
    REQUIRE(dai::imgproc::planeView(bgrp, 2).data() == bgrp.getData().data() + 30);

    ImgFrame raw;
    raw.setType(Type::RAW16);
    raw.setSize(5, 3);
    raw.setData(std::vector<std::uint8_t>(30));
    REQUIRE(dai::imgproc::planeView(raw, 0).stride() == 10);
    REQUIRE_THROWS_AS(dai::imgproc::planeView(raw, 1), std::runtime_error);
    raw.setStride(8);
    REQUIRE_THROWS_AS(dai::imgproc::planeView(raw, 0), std::runtime_error);

    ImgFrame empty;
    empty.setType(Type::GRAY8);
    empty.setData(std::vector<std::uint8_t>(4));
    REQUIRE_THROWS_WITH(dai::imgproc::planeView(empty, 0), "ImgFrame metadata not valid (width or height = 0)");

    ImgFrame bitstream;
    bitstream.setType(Type::BITSTREAM);
    REQUIRE(dai::imgproc::planeCount(Type::BITSTREAM) == 0);
    REQUIRE_THROWS_WITH(dai::imgproc::planeView(bitstream, 0), Catch::Matchers::ContainsSubstring("has no plane view"));

    constexpr unsigned prefix = 32;
    ImgFrame yuvPrefix;
    yuvPrefix.setType(Type::YUV420p).setSize(8, 4).setStride(12);
    yuvPrefix.fb.p1Offset = prefix;
    yuvPrefix.fb.p2Offset = prefix + 12 * 4;
    yuvPrefix.fb.p3Offset = yuvPrefix.fb.p2Offset + 6 * 2;
    yuvPrefix.setData(std::vector<std::uint8_t>(yuvPrefix.fb.p3Offset + 6 * 2));
    const auto yuvViews = dai::imgproc::planes(yuvPrefix);
    REQUIRE(yuvViews.view[0].data() == yuvPrefix.getData().data() + prefix);
    REQUIRE(yuvViews.view[1].data() == yuvPrefix.getData().data() + yuvPrefix.fb.p2Offset);
    REQUIRE(yuvViews.view[2].data() == yuvPrefix.getData().data() + yuvPrefix.fb.p3Offset);

    ImgFrame bgrPrefix;
    bgrPrefix.setType(Type::BGR888i).setSize(4, 2).setStride(16);
    bgrPrefix.fb.p1Offset = prefix;
    bgrPrefix.setData(std::vector<std::uint8_t>(prefix + 16 * 2));
    REQUIRE(dai::imgproc::planeView(bgrPrefix, 0).data() == bgrPrefix.getData().data() + prefix);

    ImgFrame planarPadded;
    planarPadded.setType(Type::RGB888p).setSize(4, 2).setStride(8);
    planarPadded.fb.p1Offset = prefix;
    planarPadded.setData(std::vector<std::uint8_t>(prefix + 3 * 8 * 2));
    const auto planarViews = dai::imgproc::planes(planarPadded);
    REQUIRE(planarViews.view[0].data() == planarPadded.getData().data() + prefix);
    REQUIRE(planarViews.view[1].data() == planarPadded.getData().data() + prefix + 16);
    REQUIRE(planarViews.view[2].data() == planarPadded.getData().data() + prefix + 32);
}

TEST_CASE("core: prepareOutput makes the layout of setCvFrame and keeps memory that fits", "[imgproc][core]") {
    ImgFrame f;
    dai::imgproc::prepareOutput(f, Type::NV12, 64, 32);
    REQUIRE(f.getStride() == 64);
    REQUIRE(f.fb.p2Offset == 64 * 32);
    REQUIRE(f.getData().size() == 64 * 32 * 3 / 2);
    REQUIRE(dynamic_cast<dai::imgproc::UninitMemory*>(f.data.get()) != nullptr);
    const auto* before = f.getData().data();
    dai::imgproc::prepareOutput(f, Type::NV21, 64, 32);
    REQUIRE(f.getData().data() == before);
    auto shared = f.data;
    dai::imgproc::prepareOutput(f, Type::NV12, 64, 32);
    REQUIRE(f.getData().data() != before);

    dai::imgproc::prepareOutput(f, Type::RGBF16F16F16p, 10, 6);
    REQUIRE(f.getStride() == 20);
    REQUIRE(f.fb.p3Offset == 2 * 10 * 6 * 2);
    REQUIRE(dai::imgproc::planeView(f, 2).data() == f.getData().data() + 240);
    dai::imgproc::prepareOutput(f, Type::BGR888i, 10, 6);
    REQUIRE(f.getStride() == 30);
    REQUIRE(f.getData().size() == 180);
    REQUIRE_THROWS(dai::imgproc::prepareOutput(f, Type::BITSTREAM, 10, 6));
}

TEST_CASE("core: parallelFor runs each task once, also nested, and throws the exception of a task again", "[imgproc][core]") {
    constexpr double kHeavy = 1e9;
    for(const double workNs : {0.0, kHeavy}) {
        std::vector<std::atomic<int>> hits(300);
        dai::imgproc::parallelFor(static_cast<int>(hits.size()), workNs, [&](int i) { ++hits[static_cast<size_t>(i)]; });
        REQUIRE(std::all_of(hits.begin(), hits.end(), [](const std::atomic<int>& h) { return h == 1; }));
    }
    std::atomic<int> inner{0};
    dai::imgproc::parallelFor(8, kHeavy, [&](int) { dai::imgproc::parallelFor(8, kHeavy, [&](int) { ++inner; }); });
    REQUIRE(inner == 64);
    std::atomic<int> done{0};
    REQUIRE_THROWS_WITH(dai::imgproc::parallelFor(50,
                                                  kHeavy,
                                                  [&](int i) {
                                                      ++done;
                                                      if(i == 7) throw std::runtime_error("task 7");
                                                  }),
                        "task 7");
    REQUIRE(done == 50);
    dai::imgproc::parallelFor(0, kHeavy, [](int) { FAIL("no task expected"); });
    REQUIRE_THROWS_AS(dai::imgproc::parallelFor(-1, 0.0, [](int) {}), std::runtime_error);
    std::vector<std::atomic<int>> capped(64);
    dai::imgproc::parallelFor(static_cast<int>(capped.size()), kHeavy, 2, [&](int i) { ++capped[static_cast<size_t>(i)]; });
    REQUIRE(std::all_of(capped.begin(), capped.end(), [](const std::atomic<int>& h) { return h == 1; }));
    REQUIRE_THROWS_AS(dai::imgproc::parallelFor(8, kHeavy, -1, [](int) {}), std::runtime_error);
}
