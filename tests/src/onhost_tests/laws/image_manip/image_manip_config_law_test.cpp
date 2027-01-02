#include <depthai/pipeline/datatype/StreamMessageParser.hpp>

#include "manip.hpp"

namespace {

using Resize = Config::ResizeMode;

struct Settings {
    std::pair<uint32_t, uint32_t> size{0, 0};
    Resize mode = Resize::NONE;
    bool center = true, undistort = false, reuse = false, skip = false;
    dai::Colormap colormap = dai::Colormap::NONE;
    std::array<uint32_t, 3> background{0, 0, 0};
    Type type = Type::NONE;
    size_t operations = 0;
};

void checkGetters(const Config& c, const Settings& want) {
    CHECK(c.getOutputSize() == want.size);
    CHECK(c.getResizeMode() == want.mode);
    CHECK(c.getOutputCenter() == want.center);
    CHECK(c.getUndistort() == want.undistort);
    CHECK(c.getReusePreviousImage() == want.reuse);
    CHECK(c.getSkipCurrentImage() == want.skip);
    CHECK(c.getColormap() == want.colormap);
    CHECK(c.getBackgroundColor() == want.background);
    CHECK(c.getFrameType() == want.type);
    CHECK(c.base.getOperations().size() == want.operations);
}

Config overTheWire(const Config& c) {
    const auto received = std::dynamic_pointer_cast<Config>(dai::StreamMessageParser::parseMessage(dai::StreamMessageParser::serializeMetadata(c)));
    REQUIRE(received != nullptr);
    return *received;
}

Frame distortedPicture(Rand& r) {
    const auto f = frameOf(randomImage(r, 100, 80));
    f->transformation = dai::ImgTransformation(100, 80, {{{90, 0, 50}, {0, 90, 40}, {0, 0, 1}}}, dai::CameraModel::Perspective, {0.3F, 0.1F, 0, 0, 0});
    return f;
}

bool samePixels(dai::ImgFrame& a, dai::ImgFrame& b) {
    return a.getType() == b.getType() && a.getWidth() == b.getWidth() && a.getHeight() == b.getHeight() && maxAbs(a.getCvFrame(), b.getCvFrame()) == 0;
}

}  // namespace

TEST_CASE("each setter of an ImageManipConfig has only its documented effect, also after the way to the camera") {
    Rand r(1);
    Config c;
    Settings want;
    checkGetters(c, want);
    bool b = false;
    uint32_t x = 0, y = 0, z = 0;
    const std::vector<std::function<void()>> setters{
        [&] { c.setOutputSize(x, y, want.mode = static_cast<Resize>(z % 4)), want.size = {x, y}, want.center = true; },
        [&] { c.setOutputCenter(want.center = b), want.size = {0, 0}, want.mode = Resize::NONE; },
        [&] { c.setUndistort(want.undistort = b); },
        [&] { c.setReusePreviousImage(want.reuse = b); },
        [&] { c.setSkipCurrentImage(want.skip = b); },
        [&] { c.setColormap(want.colormap = static_cast<dai::Colormap>(z % 5)); },
        [&] { c.setBackgroundColor(x, y, z), want.background = {x, y, z}; },
        [&] { c.setBackgroundColor(z), want.background = {z, z, z}; },
        [&] { c.setFrameType(want.type = static_cast<Type>(z % 34)); },
        [&] { c.addFlipVertical(), ++want.operations; },
        [&] { c.clearOps(), want.operations = 0; },
    };
    const int count = static_cast<int>(setters.size());
    for(int i = 0; i < 200; ++i) {
        const int round = i / count;
        const bool eachValue = round < 5;
        b = (eachValue ? round % 2 : r.integer(0, 1)) == 1;
        x = static_cast<uint32_t>(r.integer(1, 4000));
        y = static_cast<uint32_t>(r.integer(1, 4000));
        z = static_cast<uint32_t>(eachValue ? round : r.integer(0, 255));
        const auto setter = eachValue ? i % count : r.integer(0, count - 1);
        setters[static_cast<size_t>(setter)]();
        CAPTURE(i, setter);
        checkGetters(c, want);
        checkGetters(overTheWire(c), want);
    }
}

TEST_CASE("an ImageManipConfig gives the same picture after the way to the camera, and each part of it changes the picture") {
    Manip manip;
    Rand r(1);
    const std::vector<std::pair<std::string, std::function<void(Config&)>>> changes{
        {"crop in pixels", [](Config& c) { c.addCrop(10, 20, 30, 40); }},
        {"crop in fractions", [](Config& c) { c.addCrop(dai::Rect(0.2F, 0.3F, 0.5F, 0.4F), true); }},
        {"rotated crop", [](Config& c) { c.addCropRotatedRect({{50, 40}, {30, 20}, 25}); }},
        {"rotated crop in fractions", [](Config& c) { c.addCropRotatedRect({{0.5F, 0.4F}, {0.3F, 0.2F}, 25}, true); }},
        {"scale", [](Config& c) { c.addScale(1.5F, 0.75F); }},
        {"rotation", [](Config& c) { c.addRotateDeg(30); }},
        {"horizontal flip", [](Config& c) { c.addFlipHorizontal(); }},
        {"vertical flip", [](Config& c) { c.addFlipVertical(); }},
        {"affine", [](Config& c) { c.addTransformAffine({1, 0.2F, 0.1F, 1}); }},
        {"perspective", [](Config& c) { c.addTransformPerspective({1, 0.1F, 2, 0.1F, 1, 3, 0.001F, 0.002F, 1}); }},
        {"four points", [](Config& c) { c.addTransformFourPoints({{{0, 0}, {100, 0}, {100, 80}, {0, 80}}}, {{{5, 9}, {90, 4}, {95, 70}, {8, 60}}}); }},
        {"four points in fractions",
         [](Config& c) {
             c.addTransformFourPoints({{{0, 0}, {1, 0}, {1, 1}, {0, 1}}}, {{{0.1F, 0}, {0.9F, 0.1F}, {1, 1}, {0, 0.9F}}}, true).setOutputSize(70, 90);
         }},
        {"undistortion", [](Config& c) { c.setUndistort(true); }},
        {"colormap", [](Config& c) { c.setColormap(dai::Colormap::JET); }},
        {"frame type", [](Config& c) { c.setFrameType(Type::NV12); }},
        {"output size", [](Config& c) { c.setOutputSize(70, 90); }},
        {"stretch", [](Config& c) { c.setOutputSize(70, 90, Resize::STRETCH); }},
        {"letterbox", [](Config& c) { c.setOutputSize(70, 90, Resize::LETTERBOX); }},
        {"letterbox with a background", [](Config& c) { c.setOutputSize(70, 90, Resize::LETTERBOX).setBackgroundColor(9, 99, 199); }},
        {"center crop", [](Config& c) { c.setOutputSize(70, 90, Resize::CENTER_CROP); }},
        {"no centering", [](Config& c) { c.addRotateDeg(30).setOutputCenter(false); }},
        {"rotation about another point", [](Config& c) { c.addRotateDeg(30, {0.2F, 0.1F}).setOutputCenter(false); }},
    };
    const auto in = distortedPicture(r);
    std::vector<Frame> different{in};
    for(const auto& [name, change] : changes) {
        Config c;
        change(c);
        const auto out = manip(in, c);
        CAPTURE(name);
        CHECK(samePixels(*manip(in, overTheWire(c)), *out));
        for(const auto& other : different) CHECK_FALSE(samePixels(*out, *other));
        different.push_back(out);
    }
}
