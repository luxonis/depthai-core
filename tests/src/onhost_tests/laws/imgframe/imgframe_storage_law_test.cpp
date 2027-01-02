#include <climits>

#include "imgframe_layouts.hpp"

namespace {

struct Offsets {
    unsigned padElements = 0;
    std::vector<unsigned> gapElements = {0, 0, 0};
};
dai::ImgFrame relayout(const dai::ImgFrame& packed, const Layout& l, const Offsets& o, uint8_t poison) {
    const unsigned w = packed.getWidth(), h = packed.getHeight();
    const unsigned element = static_cast<unsigned>(CV_ELEM_SIZE1(l.losslessCvType)), stride = w * l.planes[0].halfBytesPerPixel / 2 + o.padElements * element;
    dai::ImgFrame f = packed;
    f.setStride(stride);
    unsigned* offsets[] = {&f.fb.p1Offset, &f.fb.p2Offset, &f.fb.p3Offset};
    Bytes data;
    size_t from = 0;
    unsigned at = 0;
    for(size_t i = 0; i < l.planes.size(); ++i) {
        const auto& plane = l.planes[i];
        const unsigned row = w * plane.halfBytesPerPixel / 2, rows = h / plane.rowsPerPlaneRow;
        const unsigned step = stride * plane.halfBytesPerPixel / l.planes[0].halfBytesPerPixel;
        at += o.gapElements[i] * element;
        *offsets[i] = at;
        data.resize(at + step * (rows - 1) + row, poison);
        for(unsigned y = 0; y < rows; ++y, from += row) std::copy_n(packed.getData().begin() + from, row, data.begin() + at + y * step);
        at += step * rows;
    }
    f.setData(data);
    return f;
}

constexpr double YUV_ROUNDING = 3;
constexpr double ONE_ROUNDING_AND_FACTORS_WITH_3_DECIMALS = 0.7;

unsigned evenPad(Rand& r, const Layout& l) {
    const unsigned pad = r.integer(0, 64);
    return l.type == Type::YUV420p ? pad & ~1u : pad;
}

bool same(const cv::Mat& a, const cv::Mat& b) {
    return a.type() == b.type() && a.size() == b.size() && maxAbs(a, b) == 0;
}

cv::Mat oneColorInEachTwoByTwoBlock(const cv::Mat& image) {
    cv::Mat blocks;
    cv::resize(image(cv::Rect(0, 0, image.cols / 2, image.rows / 2)).clone(), blocks, image.size(), 0, 0, cv::INTER_NEAREST);
    return blocks;
}

void roundTrip(const Layout& l) {
    const auto seed = seeds(10);
    Rand r(seed);
    auto size = randomSize(r, l);
    const bool continuousRowOfLargerImage = seed == 0 && !l.yuv();
    if(continuousRowOfLargerImage) size.height = 1;
    CAPTURE(static_cast<int>(l.type), size.width, size.height);
    cv::Mat parent = noise(r, size.width + 5, size.height + 3, l.losslessCvType);
    cv::Mat image = parent(cv::Rect(2, 1, size.width, size.height));
    if(l.yuv()) oneColorInEachTwoByTwoBlock(image).copyTo(image);
    if(l.type == Type::RAW32) {
        image.at<int32_t>(0, 0) = INT32_MIN;
        image.at<int32_t>(size.height - 1, size.width - 1) = INT32_MAX;
    }
    const bool copied = !continuousRowOfLargerImage && seed % 2 == 1;
    if(copied) image = image.clone();
    const cv::Mat before = image.clone();
    dai::ImgFrame f;
    f.setCvFrame(image, l.type);
    CHECK(same(image, before));
    parent.setTo(0);
    image.setTo(0);
    if(l.yuv()) {
        CHECK(maxAbs(f.getCvFrame(), before) <= YUV_ROUNDING);
    } else {
        CHECK(same(f.getCvFrame(), before));
    }
    if(l.gray() && l.type != Type::GRAYF16 && l.type != Type::RAW32) {
        const cv::Mat color = noise(r, size.width, size.height, CV_MAKETYPE(CV_MAT_DEPTH(l.losslessCvType), 3));
        cv::Mat gray;
        cv::cvtColor(color, gray, cv::COLOR_BGR2GRAY);
        CHECK(same(f.setCvFrame(color, l.type).getCvFrame(), gray));
    }
}

void layoutHasNoEffect(const Layout& l, const std::function<Offsets(Rand&)>& offsets, bool zeroOffsets = false) {
    Rand r(seeds(20));
    const auto size = randomSize(r, l);
    CAPTURE(static_cast<int>(l.type), size.width, size.height);
    dai::ImgFrame packed;
    packed.setCvFrame(noise(r, size.width, size.height, l.losslessCvType), l.type);
    const cv::Mat expected = packed.getCvFrame(), raw = packed.getFrame(true);
    CHECK(raw.depth() == CV_MAT_DEPTH(l.losslessCvType));
    CHECK(raw.channels() * CV_ELEM_SIZE1(l.losslessCvType) * 2 == l.planes[0].halfBytesPerPixel);
    CHECK(raw.cols == size.width);
    CHECK(raw.isContinuous());
    CHECK(raw.data != packed.getData().data());
    CHECK(Bytes(raw.datastart, raw.dataend) == Bytes(packed.getData().begin(), packed.getData().end()));
    const auto o = offsets(r);
    for(const uint8_t poison : {0, 0xEE}) {
        auto f = relayout(packed, l, o, poison);
        if(zeroOffsets) f.fb.p1Offset = f.fb.p2Offset = f.fb.p3Offset = 0;
        CHECK(same(f.getCvFrame(), expected));
    }
}

void acceptsOnlyCompleteData(const Layout& l, const std::function<Offsets(Rand&)>& offsets) {
    Rand r(seeds(20));
    const auto size = randomSize(r, l);
    CAPTURE(static_cast<int>(l.type), size.width, size.height);
    dai::ImgFrame packed;
    packed.setCvFrame(noise(r, size.width, size.height, l.losslessCvType), l.type);
    auto f = relayout(packed, l, offsets(r), 0);
    const Bytes exact(f.getData().begin(), f.getData().end());
    const cv::Mat expected = f.getCvFrame();
    const auto viewInsideDataOrRefused = [&] {
        try {
            const cv::Mat view = f.getFrame(false);
            return view.dataend <= f.getData().data() + f.getData().size();
        } catch(const std::runtime_error&) {
            return true;
        }
    };
    CHECK(viewInsideDataOrRefused());
    if(l.planes.size() == 1) {
        const cv::Mat view = f.getFrame(false), copy = f.getFrame(true);
        CHECK(view.dataend == f.getData().data() + f.getData().size());
        CHECK(copy.isContinuous());
        CHECK(copy.data != view.data);
        CHECK(same(copy, view));
    }
    Bytes longer = exact;
    longer.resize(exact.size() + 100, 0xEE);
    f.setData(std::move(longer));
    CHECK(same(f.getCvFrame(), expected));
    const bool shortDataEndsAtTheFirstPlaneOffset = f.fb.p1Offset > 0 && exact.size() - 1 <= f.fb.p1Offset;
    if(shortDataEndsAtTheFirstPlaneOffset) return;
    f.setData(Bytes(exact.begin(), exact.end() - 1));
    CHECK_THROWS_AS(f.getCvFrame(), std::runtime_error);
    CHECK(viewInsideDataOrRefused());
    if(l.planes.size() == 1) CHECK_THROWS_AS(f.getFrame(false), std::runtime_error);
}

bool accepts(const Layout& l, int w, int h, int channels) {
    dai::ImgFrame f;
    try {
        f.setCvFrame(cv::Mat(h, w, CV_MAKETYPE(CV_8U, channels), cv::Scalar::all(1)), l.type);
    } catch(const cv::Exception&) {
        return false;
    }
    return true;
}

bool allowed(const Layout& l, int channels) {
    const bool onlyGray = l.type == Type::GRAYF16 || l.type == Type::RAW32;
    return (channels == 3 && !onlyGray) || (channels == 1 && l.gray()) || (channels == 2 && l.type == Type::YUV422i);
}

struct AllocatorWith64MoreBytesInEachRow : cv::MatAllocator {
    cv::UMatData* allocate(int, const int* sizes, int type, void*, size_t* step, cv::AccessFlag, cv::UMatUsageFlags) const override {
        auto* u = new cv::UMatData(this);
        step[0] = sizes[1] * CV_ELEM_SIZE(type) + 64;
        u->size = step[0] * sizes[0];
        u->data = u->origdata = static_cast<uchar*>(cv::fastMalloc(u->size));
        return u;
    }
    bool allocate(cv::UMatData*, cv::AccessFlag, cv::UMatUsageFlags) const override {
        return false;
    }
    void deallocate(cv::UMatData* u) const override {
        cv::fastFree(u->origdata);
        delete u;
    }
};

}  // namespace

TEST_CASE("getCvFrame gives back the image that setCvFrame stored, and a gray type stores the gray of a color image") {
    for(const auto& l : layouts()) {
        if(l.type != Type::RGB161616) DYNAMIC_SECTION("type " << static_cast<int>(l.type)) {
                roundTrip(l);
            }
    }
}

TEST_CASE("setCvFrame rounds and clamps a float image to the 8-bit samples of BGR888i") {
    cv::Mat image(1, 1, CV_32FC3);
    image.at<cv::Vec3f>(0, 0) = cv::Vec3f(1.1F, -1.8F, 300.1F);
    dai::ImgFrame f;
    f.setCvFrame(image, Type::BGR888i);
    CHECK(f.getFrame().at<cv::Vec3b>(0, 0) == cv::Vec3b(1, 0, 255));
}

TEST_CASE("setFrame stores the rows of a part of a larger image without the bytes between them") {
    Rand r(1);
    const cv::Mat parent = randomImage(r, 9, 7), part = parent(cv::Rect(1, 2, 5, 4));
    dai::ImgFrame f;
    f.setType(Type::GRAY8).setSize(5, 4);
    f.setFrame(part);
    CHECK(f.getData().size() == 20);
    CHECK(same(f.getFrame(), part));
}

TEST_CASE("the row padding, the plane offsets and the bytes between the planes have no effect on getCvFrame") {
    for(const auto& l : layouts()) DYNAMIC_SECTION("type " << static_cast<int>(l.type)) {
            layoutHasNoEffect(l, [&](Rand& r) {
                const unsigned pad = evenPad(r, l), first = r.integer(0, 100), second = r.integer(0, 300), third = r.integer(0, 300);
                return Offsets{pad, {first, second, third}};
            });
        }
    for(const auto& l : layouts()) {
        if(l.planes.size() == 1) continue;
        DYNAMIC_SECTION("all offsets are 0, type " << static_cast<int>(l.type)) {
            layoutHasNoEffect(l, [&](Rand& r) { return Offsets{evenPad(r, l)}; }, true);
        }
    }
}

TEST_CASE("getFrame of an NV12 frame with aligned rows has the rows of its planes and not of its picture") {
    const auto& l = layouts()[GENERATE(10, 11)];
    Rand r(seeds(10));
    const auto size = randomSize(r, l);
    const int w = size.width, h = size.height, planeHeight = h + 2 * r.integer(1, 16);
    const unsigned pad = r.integer(0, 64);
    dai::ImgFrame packed;
    packed.setCvFrame(noise(r, w, h, l.losslessCvType), l.type);
    auto f = relayout(packed, l, {pad, {0, (planeHeight - h) * (w + pad), 0}}, 0xEE);
    f.data->setSize((w + pad) * planeHeight * 3 / 2);
    const cv::Mat rows = f.getFrame(), expected = packed.getFrame();
    REQUIRE(rows.size() == cv::Size(w, planeHeight * 3 / 2));
    CHECK(rows.step == static_cast<size_t>(w + pad));
    CHECK(same(rows.rowRange(0, h), expected.rowRange(0, h)));
    CHECK(same(rows.rowRange(planeHeight, planeHeight + h / 2), expected.rowRange(h, h * 3 / 2)));
}

TEST_CASE("Align between two equal cameras gives back each plane, and its input keeps its bytes") {
    const auto& l = layouts()[GENERATE(5, 6)];
    Rand r(seeds(5));
    dai::ImgFrame packed;
    packed.setCvFrame(noise(r, 40, 24, l.losslessCvType), l.type);
    const auto gap = [&] { return static_cast<unsigned>(r.integer(1, 300)); };
    const auto in = std::make_shared<dai::ImgFrame>(relayout(packed, l, {static_cast<unsigned>(r.integer(0, 32)), {gap(), gap(), gap()}}, 0xEE));
    in->transformation = dai::ImgTransformation(40, 24, {{{50, 0, 20}, {0, 50, 12}, {0, 0, 1}}});
    in->transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A));
    const Bytes before(in->getData().begin(), in->getData().end());
    HostPipeline p;
    const auto node = p.create<dai::node::Align>();
    node->setRunOnHost(true);
    const auto out = node->outputAligned.createOutputQueue();
    p.start();
    node->inputAlignTo.send(in);
    node->input.send(in);
    bool timedOut = false;
    const auto aligned = out->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE(aligned != nullptr);
    CHECK(same(aligned->getCvFrame(), packed.getCvFrame()));
    CHECK(Bytes(in->getData().begin(), in->getData().end()) == before);
}

TEST_CASE("NV12, NV21, YUV420p and YUV422i decode the same samples with the BT.601 matrix, bit for bit as OpenCV") {
    const unsigned seed = seeds(20);
    Rand r(seed);
    const bool moreThanOneThreadBand = seed == 0;
    const int w = moreThanOneThreadBand ? 2594 : 2 * r.integer(1, 35);
    const int h = moreThanOneThreadBand ? 1946 : 2 * r.integer(1, 17);
    CAPTURE(w, h);
    const cv::Mat y = randomImage(r, w, h), u = randomImage(r, w / 2, h / 2), v = randomImage(r, w / 2, h / 2);
    const auto decode = [&](Type type, const std::vector<cv::Mat>& planes, int stride, cv::MatAllocator* allocator = nullptr) {
        dai::ImgFrame f;
        f.setType(type).setSize(w, h).setStride(stride);
        Bytes data;
        for(const auto& p : planes) data.insert(data.end(), p.datastart, p.dataend);
        f.setData(data);
        return f.getCvFrame(allocator);
    };
    cv::Mat uv, vu, u2, v2, y0y1uv;
    cv::merge(std::vector<cv::Mat>{u, v}, uv);
    cv::merge(std::vector<cv::Mat>{v, u}, vu);
    cv::resize(u, u2, {w / 2, h}, 0, 0, cv::INTER_NEAREST);
    cv::resize(v, v2, {w / 2, h}, 0, 0, cv::INTER_NEAREST);
    cv::merge(std::vector<cv::Mat>{y.reshape(2), u2, v2}, y0y1uv);
    cv::Mat yuyv(y0y1uv.size(), y0y1uv.type());
    cv::mixChannels(y0y1uv, yuyv, {0, 0, 2, 1, 1, 2, 3, 3});
    cv::Mat yuyvWithBorder;
    cv::copyMakeBorder(yuyv, yuyvWithBorder, 0, 0, 0, 1, cv::BORDER_CONSTANT, cv::Scalar::all(7));
    const int threads = cv::getNumThreads();
    const cv::Mat nv12 = decode(Type::NV12, {y, uv}, w);
    cv::Mat reference;
    cv::cvtColorTwoPlane(y, uv, reference, cv::COLOR_YUV2BGR_NV12);
    CHECK(same(nv12, reference));
    cv::cvtColorTwoPlane(y, vu, reference, cv::COLOR_YUV2BGR_NV21);
    CHECK(same(nv12, reference));
    cv::cvtColor(yuyv.reshape(2), reference, cv::COLOR_YUV2BGR_YUYV);
    CHECK(same(nv12, reference));
    CHECK(same(decode(Type::NV21, {y, vu}, w), nv12));
    CHECK(same(decode(Type::YUV420p, {y, u, v}, w), nv12));
    CHECK(same(decode(Type::YUV422i, {yuyv}, 2 * w), nv12));
    CHECK(same(dai::ImgFrame().setCvFrame(yuyv.reshape(2), Type::YUV422i).getCvFrame(), nv12));
    CHECK(same(dai::ImgFrame().setCvFrame(yuyvWithBorder.colRange(0, w / 2).reshape(2), Type::YUV422i).getCvFrame(), nv12));
    static AllocatorWith64MoreBytesInEachRow paddedRows;
    for(const auto& padded :
        {decode(Type::NV12, {y, uv}, w, &paddedRows), decode(Type::NV21, {y, vu}, w, &paddedRows), decode(Type::BGR888i, {nv12}, 3 * w, &paddedRows)}) {
        CHECK(padded.step == static_cast<size_t>(3 * w + 64));
        CHECK(same(padded, nv12));
    }
    CHECK(cv::getNumThreads() == threads);
    double worst = 0;
    for(int row = 0; !moreThanOneThreadBand && row < h; ++row) {
        for(int col = 0; col < w; ++col) {
            const double l = 255. / 219 * std::max(0, y.at<uint8_t>(row, col) - 16), c = 255. / 224;
            const double cb = c * (u.at<uint8_t>(row / 2, col / 2) - 128), cr = c * (v.at<uint8_t>(row / 2, col / 2) - 128);
            const double bgr[] = {l + 1.772 * cb, l - 0.344136 * cb - 0.714136 * cr, l + 1.402 * cr};
            for(int k = 0; k < 3; ++k) worst = std::max(worst, std::abs(std::clamp(bgr[k], 0., 255.) - nv12.at<cv::Vec3b>(row, col)[k]));
        }
    }
    CHECK(worst <= ONE_ROUNDING_AND_FACTORS_WITH_3_DECIMALS);
}

TEST_CASE("white and gray have the limited range values of BT.601 in YUYV") {
    cv::Mat image(1, 4, CV_8UC3, cv::Scalar::all(255));
    image.colRange(2, 4).setTo(cv::Scalar::all(128));
    dai::ImgFrame f;
    f.setCvFrame(image, Type::YUV422i);
    CHECK(Bytes(f.getData().begin(), f.getData().end()) == Bytes{235, 128, 235, 128, 126, 128, 126, 128});
}

TEST_CASE("getCvFrame needs the bytes up to the last pixel and no more, and refuses a frame without a size") {
    for(const auto& l : layouts()) DYNAMIC_SECTION("type " << static_cast<int>(l.type)) {
            acceptsOnlyCompleteData(l, [&](Rand& r) {
                const unsigned pad = evenPad(r, l), first = r.integer(0, 100), second = r.integer(0, 300), third = r.integer(0, 300);
                return Offsets{pad, {first, second, third}};
            });
            dai::ImgFrame f;
            f.setType(l.type);
            CHECK_THROWS_AS(f.getCvFrame(), std::runtime_error);
            CHECK_THROWS_AS(f.getFrame(), std::runtime_error);
        }
}

TEST_CASE("getCvFrame refuses a stride that reaches past the data, also when the rows need more than 2^32 bytes") {
    static constexpr unsigned ROWS_PAST_FOUR_GIB = 4098, STRIDE_OF_ONE_MIB = 1u << 20;
    for(const auto& l : layouts()) {
        CAPTURE(static_cast<int>(l.type));
        dai::ImgFrame f;
        f.setType(l.type).setSize(2, ROWS_PAST_FOUR_GIB).setStride(STRIDE_OF_ONE_MIB);
        f.setData(Bytes(STRIDE_OF_ONE_MIB + 64));
        CHECK_THROWS_AS(f.getCvFrame(), std::runtime_error);
        f.setSize(2, 2).setStride(1u << 31);
        CHECK_THROWS_AS(f.getCvFrame(), std::runtime_error);
    }
}

TEST_CASE("an NV12 chroma plane that starts inside the luma plane does not make the luma plane shorter") {
    dai::ImgFrame f;
    f.setType(Type::NV12).setSize(32, 8).setStride(32);
    f.fb.p2Offset = 16;
    f.setData(Bytes(32 * 8));
    CHECK_NOTHROW(f.getCvFrame());
    f.setData(Bytes(32 * 8 - 1));
    CHECK_THROWS_AS(f.getCvFrame(), std::runtime_error);
}

TEST_CASE("setCvFrame refuses a wrong number of channels and an odd size of a YUV image") {
    CHECK_THROWS_AS(dai::ImgFrame().setCvFrame(cv::Mat(2, 4, CV_16UC2, cv::Scalar()), Type::YUV422i), cv::Exception);
    CHECK_FALSE(accepts(layouts()[9], 3, 2, 2));
    for(const auto& l : layouts()) {
        CAPTURE(static_cast<int>(l.type));
        const bool raw = l.gray() && allowed(l, 3);
        for(const int channels : {1, 2, 3, 4}) {
            CAPTURE(channels);
            if(l.type == Type::BGR888p || (raw && channels % 2 == 0)) continue;
            CHECK(accepts(l, 4, 4, channels) == allowed(l, channels));
        }
        CHECK(accepts(l, 3, 4, l.gray() ? 1 : 3) == !l.yuv());
        CHECK(accepts(l, 4, 3, l.gray() ? 1 : 3) == (!l.yuv() || l.type == Type::YUV422i));
    }
}
