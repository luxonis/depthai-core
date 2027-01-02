#include "stitching_rig.hpp"

namespace {

using T = dai::ImgFrame::Type;
using Frame = std::shared_ptr<dai::ImgFrame>;

Frame converted(const dai::ImgFrame& source, const cv::Mat& picture, T type, bool padded) {
    static constexpr size_t poison = 32;
    auto f = std::make_shared<dai::ImgFrame>(source);
    cv::Mat grey;
    cv::extractChannel(picture, grey, 0);
    f->setCvFrame(type == T::GRAYF16 ? grey : picture, type);
    if(!padded) return f;
    const auto old = f->getData();
    const size_t stride = f->getStride(), rows = old.size() / stride;
    std::vector<uint8_t> data(rows * (stride + poison), 0xAA);
    for(size_t y = 0; y < rows; ++y)
        std::copy_n(old.begin() + static_cast<std::ptrdiff_t>(y * stride), stride, data.begin() + static_cast<std::ptrdiff_t>(y * (stride + poison)));
    f->setData(data);
    f->fb.stride = static_cast<unsigned>(stride + poison);
    f->fb.p2Offset = f->fb.p3Offset = static_cast<unsigned>(f->fb.p2Offset / stride * (stride + poison));
    return f;
}

bool hasChroma(T x) {
    return x == T::NV12 || x == T::NV21 || x == T::YUV420p || x == T::YUV422i;
}
bool isPlanar(T x) {
    return x == T::RGB888p || x == T::BGR888p || x == T::YUV420p;
}

void checkTypes(const std::vector<T>& types, bool grey) {
    static constexpr double yuvRounding = 4, planarGainDrift = 1;
    Rand r(1);
    const auto kind = GENERATE(SKY, PLANE);
    const int width = GENERATE(160, 158);
    World w{kind, {}, {0, 100, 0}, {0, -1, 0}};
    for(int i : {-1, 0, 1}) w.cams.push_back({rotation({0, 0.4 * i, 0}) * rotation({-0.7, 0, 0}), {}, 125, 125, 79.5, 59.5, {}, width, 120});
    Session s(3, [&](Stitching& n) {
        n.setMode(kind == PLANE ? Stitching::Mode::PLANAR_PROJECTION : Stitching::Mode::PANORAMA);
        if(kind == PLANE) setPlane(n, w);
        n.setSeamFinder(Stitching::SeamFinder::NONE);
    });
    const auto source = w.frames();
    std::vector<cv::Mat> pictures(3);
    for(size_t i = 0; i < 3; ++i) {
        pictures[i].create(120, width, CV_8UC3);
        for(int y = 0; y < 120; ++y)
            for(int x = 0; x < width; ++x)
                for(int c = 0; c < 3; ++c)
                    pictures[i].at<cv::Vec3b>(y, x)[c] =
                        static_cast<uint8_t>(128 + 70 * std::sin(0.005 * (x + (grey ? 0 : c - 1) * y) + 2. * static_cast<double>(i) + (grey ? 0 : c)));
    }
    const auto stitch = [&](const std::vector<T>& t, int64_t number) {
        Frames frames;
        for(size_t i = 0; i < 3; ++i) {
            const bool padded = i == 0 && !isPlanar(t[i]);
            frames.push_back(converted(*source[i], pictures[i], t[i], padded));
        }
        s.send(frames, number);
        const auto out = s.get();
        REQUIRE(out->getSequenceNum() == number);
        return out->getCvFrame();
    };
    const cv::Mat reference = stitch({T::BGR888i, T::BGR888i, T::BGR888i}, 0);
    for(size_t n = 1; n <= types.size() + 6; ++n) {
        std::vector<T> t(3, types[std::min(n, types.size()) - 1]);
        if(n > types.size())
            for(auto& x : t) x = types[static_cast<size_t>(r.integer(0, static_cast<int>(types.size()) - 1))];
        const bool chroma = std::any_of(t.begin(), t.end(), hasChroma);
        INFO("types " << static_cast<int>(t[0]) << " " << static_cast<int>(t[1]) << " " << static_cast<int>(t[2]));
        CHECK(maxAbs(stitch(t, static_cast<int64_t>(n)), reference) <= (chroma ? yuvRounding : 0) + (kind == PLANE ? planarGainDrift : 0));
    }
}

}  // namespace

TEST_CASE("the pixel format of the inputs and the row stride of interleaved inputs have no effect on the picture") {
    SECTION("colour") {
        checkTypes({T::BGR888i, T::RGB888i, T::RGB888p, T::BGR888p, T::NV12, T::NV21, T::YUV420p, T::BGRF16F16F16i, T::RGBF16F16F16i}, false);
    }
    SECTION("grey") {
        checkTypes({T::GRAY8, T::RAW8, T::GRAYF16, T::RGB161616, T::NV12}, true);
    }
}
TEST_CASE("a picture with missing bytes costs only its group") {
    const size_t broken = GENERATE(as<size_t>{}, 0, 1, 2);
    World w{SKY, {}, {0, 100, 0}, {0, -1, 0}};
    for(int i : {-1, 0, 1}) w.cams.push_back({rotation({0, 0.4 * i, 0}), {}, 50, 50, 31.5, 23.5, {}, 64, 48});
    Frames frames = w.frames();
    for(auto& f : frames) f = converted(*f, f->getCvFrame(), T::NV12, false);
    Session s(3, [](Stitching&) {});
    Frames cut = frames;
    cut[broken] = std::make_shared<dai::ImgFrame>(*frames[broken]);
    cut[broken]->setData(std::vector<uint8_t>(size_t{64} * 48));
    s.send(cut, 0);
    s.send(frames, 1);
    CHECK(s.get()->getSequenceNum() == 1);
}
