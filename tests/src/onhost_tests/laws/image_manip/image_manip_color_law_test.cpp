#include "manip.hpp"

namespace {

using Color = std::array<double, 3>;

const std::vector<Type> TYPES{Type::RAW8, Type::GRAY8, Type::RGB888i, Type::BGR888i, Type::RGB888p, Type::BGR888p, Type::NV12, Type::YUV420p};

bool isGrey(Type t) {
    return t == Type::GRAY8 || t == Type::RAW8;
}

bool isInterleaved(Type t) {
    return t == Type::RGB888i || t == Type::BGR888i;
}

bool isYuv(Type t) {
    return t == Type::NV12 || t == Type::YUV420p;
}

uint8_t& sample(dai::ImgFrame& f, int channel, int x, int y) {
    const auto type = f.getType();
    const std::array<size_t, 3> planes{f.fb.p1Offset, f.fb.p2Offset, f.fb.p3Offset};
    const size_t stride = f.fb.stride, c = static_cast<size_t>(type == Type::BGR888i || type == Type::BGR888p ? 2 - channel : channel);
    size_t at = planes[0] + static_cast<size_t>(y) * stride + static_cast<size_t>(x);
    if(isInterleaved(type)) {
        at += 2 * static_cast<size_t>(x) + c;
    } else if(type == Type::NV12 && c > 0) {
        at = planes[1] + static_cast<size_t>(y / 2) * stride + static_cast<size_t>(x / 2 * 2) + c - 1;
    } else if(type == Type::YUV420p && c > 0) {
        at = planes[c] + static_cast<size_t>(y / 2) * (stride / 2) + static_cast<size_t>(x / 2);
    } else if(!isGrey(type)) {
        at += planes[c] - planes[0];
    }
    const auto data = f.getData();
    if(at >= data.size()) throw std::out_of_range("a pixel is not in the data of the frame");
    return data[at];
}

Color pixel(dai::ImgFrame& f, int x, int y) {
    Color color{};
    for(int c = 0; c < 3; ++c) color[static_cast<size_t>(c)] = sample(f, c, x, y);
    return color;
}

double distance(const Color& a, const Color& b) {
    return largest({std::abs(a[0] - b[0]), std::abs(a[1] - b[1]), std::abs(a[2] - b[2])});
}

double largestDifference(dai::ImgFrame& a, dai::ImgFrame& b) {
    REQUIRE(a.getType() == b.getType());
    REQUIRE(a.getWidth() == b.getWidth());
    REQUIRE(a.getHeight() == b.getHeight());
    double worst = 0;
    for(int y = 0; y < static_cast<int>(a.getHeight()); ++y)
        for(int x = 0; x < static_cast<int>(a.getWidth()); ++x) worst = largest({worst, distance(pixel(a, x, y), pixel(b, x, y))});
    return worst;
}

Frame randomPicture(Rand& r, Type type, int w, int h, int padding, bool startsAtZero = false) {
    const auto pad = [&] { return 2 * static_cast<unsigned>(r.integer(0, padding)); };
    const auto f = std::make_shared<dai::ImgFrame>();
    f->setType(type).setSize(static_cast<unsigned>(w), static_cast<unsigned>(h));
    const unsigned rows = f->getHeight(), stride = f->getWidth() * (isInterleaved(type) ? 3 : 1) + pad();
    f->setStride(stride);
    f->fb.p1Offset = startsAtZero ? 0 : pad();
    f->fb.p2Offset = f->fb.p1Offset + stride * rows + pad();
    f->fb.p3Offset = f->fb.p2Offset + (type == Type::NV12 ? 0 : type == Type::YUV420p ? stride / 2 * (rows / 2) : stride * rows + pad());
    std::vector<uint8_t> bytes(f->fb.p3Offset + stride * rows);
    for(auto& b : bytes) b = static_cast<uint8_t>(r.integer(0, 255));
    f->setData(bytes);
    f->transformation = dai::ImgTransformation(f->getWidth(), f->getHeight());
    return f;
}

void makeBlocksOfOneColor(dai::ImgFrame& f) {
    for(int y = 0; y < static_cast<int>(f.getHeight()); ++y)
        for(int x = 0; x < static_cast<int>(f.getWidth()); ++x)
            for(int c = 0; c < 3; ++c) sample(f, c, x, y) = sample(f, c, x / 2 * 2, y / 2 * 2);
}

void removeLumaBelowBlack(dai::ImgFrame& f) {
    for(int y = 0; y < static_cast<int>(f.getHeight()); ++y)
        for(int x = 0; x < static_cast<int>(f.getWidth()); ++x) sample(f, 0, x, y) = std::max<uint8_t>(sample(f, 0, x, y), 16);
}

bool isCopy(Type from, Type to) {
    return isYuv(from) == isYuv(to) && (isGrey(from) || !isGrey(to));
}

Color convertedByBt601(Type from, Type to, Color v) {
    if(isCopy(from, to)) return v;
    if(isGrey(from)) return {v[0], 128, 128};
    if(isYuv(from)) {
        const double y = (v[0] - 16) * 255 / 219, red = y + 1.402 * (v[2] - 128) * 255 / 224, blue = y + 1.772 * (v[1] - 128) * 255 / 224;
        const double green = (y - 0.299 * red - 0.114 * blue) / 0.587;
        v = {std::clamp(red, 0., 255.), std::clamp(green, 0., 255.), std::clamp(blue, 0., 255.)};
    }
    const double y = 0.299 * v[0] + 0.587 * v[1] + 0.114 * v[2];
    if(isGrey(to)) return {y, y, y};
    if(!isYuv(to)) return v;
    return {16 + y * 219 / 255, 128 + (v[2] - y) / 1.772 * 224 / 255, 128 + (v[0] - y) / 1.402 * 224 / 255};
}

}  // namespace

TEST_CASE("a color conversion follows BT.601 or copies the samples, for each layout of the input") {
    constexpr double ROUNDING = 0.75, ROUNDING_OF_YUV_TO_GREY = 1.1;
    Manip manip;
    Rand r(1);
    for(const auto from : TYPES) {
        for(const auto to : TYPES) {
            if(isGrey(from) && to == Type::YUV420p) continue;
            for(int i = 0; i < 6; ++i) {
                const int even = isYuv(from) || isYuv(to) ? 2 : 1, w = even * r.integer(2 / even, 150 / even), h = even * r.integer(2 / even, 40 / even);
                const auto in = randomPicture(r, from, w, h, i < 2 ? 0 : 32);
                if(isYuv(from))
                    removeLumaBelowBlack(*in);
                else if(isYuv(to))
                    makeBlocksOfOneColor(*in);
                CAPTURE(from, to, w, h, in->getStride(), in->fb.p1Offset);
                const auto out = manip(in, Config().setFrameType(to));
                REQUIRE(out->getType() == to);
                REQUIRE((out->getWidth() == in->getWidth() && out->getHeight() == in->getHeight()));
                CHECK(out->transformation.getMatrix() == Mat3{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}});
                CHECK(out->transformation.getSrcCrops().empty());
                double worst = 0;
                for(int y = 0; y < h; ++y)
                    for(int x = 0; x < w; ++x) worst = largest({worst, distance(pixel(*out, x, y), convertedByBt601(from, to, pixel(*in, x, y)))});
                CHECK(worst <= (isCopy(from, to) || isGrey(from) ? 0 : isYuv(from) && isGrey(to) ? ROUNDING_OF_YUV_TO_GREY : ROUNDING));
            }
        }
    }
}

TEST_CASE("getCvFrame() and a second ImageManip read each color type that ImageManip makes") {
    constexpr double ROUNDING_THERE_AND_BACK = 5;
    Manip manip;
    Rand r(1);
    cv::Mat bgr;
    cv::resize(randomImage(r, 75, 33, CV_8UC3), bgr, {150, 66}, 0, 0, cv::INTER_NEAREST);
    for(const auto type : TYPES) {
        if(isGrey(type)) continue;
        const double tolerance = isYuv(type) ? ROUNDING_THERE_AND_BACK : 0;
        CAPTURE(type);
        const auto made = manip(frameOf(bgr, Type::BGR888i), Config().setFrameType(type));
        CHECK(maxAbs(made->getCvFrame(), bgr) <= tolerance);
        CHECK(maxAbs(manip(made, Config().setFrameType(Type::BGR888i))->getCvFrame(), bgr) <= tolerance);
    }
}

TEST_CASE("plane offsets of 0 mean that the planes follow each other") {
    Manip manip;
    Rand r(1);
    for(const auto type : {Type::RGB888p, Type::BGR888p, Type::NV12, Type::YUV420p}) {
        const auto in = randomPicture(r, type, isYuv(type) ? 64 : 60, 40, 0, true);
        const auto unset = std::make_shared<dai::ImgFrame>(*in);
        unset->fb.p2Offset = unset->fb.p3Offset = 0;
        CAPTURE(type);
        const auto toBgr = Config().setFrameType(Type::BGR888i);
        CHECK(largestDifference(*manip(unset, toBgr), *manip(in, toBgr)) == 0);
    }
}

TEST_CASE("a crop of odd size gives a YUV picture of even size") {
    Manip manip;
    Rand r(1);
    for(const auto from : {Type::BGR888i, Type::NV12, Type::YUV420p}) {
        for(const auto to : {Type::BGR888i, Type::NV12, Type::YUV420p}) {
            const auto out = manip(randomPicture(r, from, 64, 48, 0), Config().addCrop(0, 0, 21, 13).setFrameType(to));
            const bool yuv = isYuv(from) || isYuv(to);
            CAPTURE(from, to);
            CHECK(out->getWidth() == (yuv ? 20 : 21));
            CHECK(out->getHeight() == (yuv ? 12 : 13));
        }
    }
}

TEST_CASE("a colormap colors the grey result of the other operations, for each output type") {
    Manip manip;
    Rand r(seeds(1));
    for(int i = 0; i < 72; ++i) {
        const auto type = i % 9 < 8 ? TYPES[static_cast<size_t>(i % 9)] : Type::NONE, colored = type == Type::NONE ? Type::RGB888i : type;
        const auto map = i % 2 ? dai::Colormap::TURBO : dai::Colormap::JET;
        const bool moved = i >= 36;
        const int w = r.integer(2, 300), h = r.integer(2, 60);
        const auto in = randomPicture(r, r.integer(0, 1) ? Type::GRAY8 : Type::RAW8, w, h, 32, !moved);
        Config c;
        if(moved) {
            const int outW = 2 * r.integer(1, 150), outH = 2 * r.integer(1, 30);
            c.addScale(static_cast<float>(r.real(0.5, 2)));
            c.setOutputSize(static_cast<uint32_t>(outW), static_cast<uint32_t>(outH), static_cast<Config::ResizeMode>(r.integer(0, 3)));
            if(r.integer(0, 1)) c.addRotateDeg(static_cast<float>(r.real(-180, 180)));
        }
        const auto grey = manip(in, c);
        const auto out = manip(in, Config(c).setColormap(map).setFrameType(type));
        CAPTURE(i, type, map, c.getResizeMode(), c.base.operations.size(), w, h);
        REQUIRE(grey->getType() == in->getType());
        REQUIRE(out->getType() == colored);
        const auto width = static_cast<int>(grey->getWidth()), height = static_cast<int>(grey->getHeight());
        const cv::Mat all(height, width, CV_8UC1, grey->getData().data() + grey->fb.p1Offset, grey->getStride());
        const cv::Mat shown = isYuv(colored) ? all(cv::Rect(0, 0, width / 2 * 2, height / 2 * 2)) : all;
        cv::Mat bgr;
        cv::applyColorMap(shown, bgr, map == dai::Colormap::JET ? cv::COLORMAP_JET : cv::COLORMAP_TURBO);
        CHECK(largestDifference(*out, *manip(frameOf(bgr, Type::BGR888i), Config().setFrameType(colored))) == 0);
    }
}

TEST_CASE("a colormap has no effect on a picture that is not GRAY8 or RAW8") {
    Manip manip;
    Rand r(1);
    for(const auto type : {Type::BGR888i, Type::RGB888p, Type::NV12}) {
        const auto in = randomPicture(r, type, 60, 40, 10);
        const auto crop = Config().addCrop(4, 6, 40, 20);
        CAPTURE(type);
        CHECK(largestDifference(*manip(in, Config(crop).setColormap(dai::Colormap::JET)), *manip(in, crop)) == 0);
    }
}
