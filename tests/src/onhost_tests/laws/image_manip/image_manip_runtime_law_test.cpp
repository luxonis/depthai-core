#include "manip.hpp"

namespace {

const std::vector<Type> TYPES{Type::GRAY8, Type::RAW8, Type::NV12, Type::YUV420p, Type::RGB888i, Type::BGR888i, Type::RGB888p, Type::BGR888p, Type::RAW16};

bool isYuv(Type t) {
    return t == Type::NV12 || t == Type::YUV420p;
}

unsigned bytesPerPixel(Type t) {
    if(t == Type::RAW16) return 2;
    return t == Type::RGB888i || t == Type::BGR888i ? 3 : 1;
}

unsigned thirdPlaneDistance(Type t, unsigned stride, unsigned rows, unsigned padding) {
    if(t == Type::NV12) return 0;
    return t == Type::YUV420p ? stride / 2 * (rows / 2) : stride * rows + padding;
}

Mat3 intrinsics(int w, int h) {
    return {{{0.8F * static_cast<float>(w), 0, w / 2.0F}, {0, 0.8F * static_cast<float>(w), h / 2.0F}, {0, 0, 1}}};
}

Frame picture(Rand& r, Type type, int w, int h, int padding, float k1) {
    const auto pad = [&] { return 2 * static_cast<unsigned>(r.integer(0, padding)); };
    const auto f = std::make_shared<dai::ImgFrame>();
    f->setType(type).setSize(static_cast<unsigned>(w), static_cast<unsigned>(h));
    const unsigned rows = f->getHeight();
    const unsigned stride = f->getWidth() * bytesPerPixel(type) + pad();
    f->setStride(stride);
    f->fb.p1Offset = pad();
    f->fb.p2Offset = f->fb.p1Offset + stride * rows + pad();
    f->fb.p3Offset = f->fb.p2Offset + thirdPlaneDistance(type, stride, rows, pad());
    std::vector<uint8_t> data(f->fb.p3Offset + stride * rows);
    for(auto& b : data) b = static_cast<uint8_t>(r.integer(0, 255));
    f->setData(data);
    std::vector<float> distortion;
    if(k1 != 0) distortion = {k1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    f->transformation = dai::ImgTransformation(f->getWidth(), f->getHeight(), intrinsics(w, h), dai::CameraModel::Perspective, distortion);
    return f;
}

void checkSameFrame(dai::ImgFrame& got, dai::ImgFrame& want) {
    REQUIRE(got.getType() == want.getType());
    REQUIRE(got.getWidth() == want.getWidth());
    REQUIRE(got.getHeight() == want.getHeight());
    REQUIRE(got.getStride() == want.getStride());
    const auto type = got.getType();
    const bool twoPlanes = type == Type::NV12;
    const bool threePlanes = type == Type::YUV420p || type == Type::RGB888p || type == Type::BGR888p;
    CHECK(got.fb.p1Offset == want.fb.p1Offset);
    if(twoPlanes || threePlanes) CHECK(got.fb.p2Offset == want.fb.p2Offset);
    if(threePlanes) CHECK(got.fb.p3Offset == want.fb.p3Offset);
    const auto a = got.getData();
    const auto b = want.getData();
    REQUIRE(a.size() == b.size());
    CHECK(std::equal(a.begin(), a.end(), b.begin()));
    CHECK(got.transformation.isEqualTransformation(want.transformation));
    CHECK(got.transformation.getDistortionCoefficients() == want.transformation.getDistortionCoefficients());
    CHECK(got.transformation.getSrcCrops().size() == want.transformation.getSrcCrops().size());
}

struct Plane {
    size_t offset, stride, rowBytes, rows;
};

std::vector<Plane> planes(dai::ImgFrame& f) {
    const auto type = f.getType();
    const size_t width = f.getWidth();
    const size_t height = f.getHeight();
    const size_t stride = f.getStride();
    std::vector<Plane> result{{f.fb.p1Offset, stride, width * bytesPerPixel(type), height}};
    if(type == Type::NV12) result.push_back({f.fb.p2Offset, stride, width, height / 2});
    if(type == Type::YUV420p) {
        result.push_back({f.fb.p2Offset, stride / 2, width / 2, height / 2});
        result.push_back({f.fb.p3Offset, stride / 2, width / 2, height / 2});
    }
    if(type == Type::RGB888p || type == Type::BGR888p) {
        result.push_back({f.fb.p2Offset, stride, width, height});
        result.push_back({f.fb.p3Offset, stride, width, height});
    }
    return result;
}

std::vector<uint8_t> pixels(dai::ImgFrame& f) {
    std::vector<uint8_t> result;
    const auto data = f.getData();
    for(const auto& p : planes(f)) {
        for(size_t y = 0; y < p.rows; ++y) {
            auto* const row = data.data() + p.offset + y * p.stride;
            result.insert(result.end(), row, row + p.rowBytes);
        }
    }
    return result;
}

void copyPixels(dai::ImgFrame& from, dai::ImgFrame& to) {
    const auto source = pixels(from);
    auto target = to.getData();
    auto next = source.begin();
    for(const auto& p : planes(to)) {
        for(size_t y = 0; y < p.rows; ++y, next += static_cast<std::ptrdiff_t>(p.rowBytes)) {
            std::copy_n(next, p.rowBytes, target.begin() + static_cast<std::ptrdiff_t>(p.offset + y * p.stride));
        }
    }
}

Frame freshOutput(const Frame& frame, const Config& config) {
    Manip fresh;
    return fresh(frame, config);
}

struct Change {
    std::string name;
    std::function<void(Config&)> apply;
    bool forAllTypes = true;
};

const std::vector<Change> CHANGES{
    {"nothing", [](Config&) {}},
    {"crop", [](Config& c) { c.addCrop(6, 4, 40, 26); }},
    {"rotated crop", [](Config& c) { c.addCropRotatedRect({{30, 20}, {36, 24}, 25}); }},
    {"rotation", [](Config& c) { c.addRotateDeg(33); }},
    {"right angle", [](Config& c) { c.addRotateDeg(90); }},
    {"flips", [](Config& c) { c.addFlipHorizontal().addFlipVertical(); }},
    {"stretch", [](Config& c) { c.setOutputSize(50, 34, Config::ResizeMode::STRETCH); }},
    {"letterbox", [](Config& c) { c.setOutputSize(44, 44, Config::ResizeMode::LETTERBOX).setBackgroundColor(200, 30, 90); }},
    {"center crop", [](Config& c) { c.setOutputSize(30, 40, Config::ResizeMode::CENTER_CROP); }},
    {"perspective", [](Config& c) { c.addTransformPerspective({1, 0.05F, 2, 0.02F, 1, 3, 0.001F, 0.0005F, 1}); }},
    {"undistortion", [](Config& c) { c.setUndistort(true); }},
    {"undistorted crop", [](Config& c) { c.addCrop(8, 6, 32, 22).setUndistort(true); }},
    {"colormap", [](Config& c) { c.setColormap(dai::Colormap::TURBO); }, false},
    {"frame type", [](Config& c) { c.setFrameType(Type::BGR888p); }, false},
    {"crop to NV12", [](Config& c) { c.addCrop(2, 2, 30, 20).setFrameType(Type::NV12); }, false},
};

}  // namespace

TEST_CASE("the output of a running ImageManip depends only on the frame and the configuration, not on the ones before") {
    Rand r(seeds(3));
    Manip manip;
    std::vector<Frame> frames;
    for(const auto type : TYPES) {
        const int even = isYuv(type) ? 2 : 1;
        for(int i = 0; i < 2; ++i) {
            const int w = even * r.integer(56 / even, 72 / even);
            const int h = even * r.integer(40 / even, 50 / even);
            frames.push_back(picture(r, type, w, h, i == 0 ? 0 : 24, i == 0 ? -0.2F : 0));
        }
    }
    size_t previous = 0;
    for(int step = 0; step < 60; ++step) {
        const auto& frame = frames[static_cast<size_t>(r.integer(0, static_cast<int>(frames.size()) - 1))];
        size_t index = step % 2 ? previous : static_cast<size_t>(r.integer(0, static_cast<int>(CHANGES.size()) - 1));
        if(!CHANGES[index].forAllTypes && frame->getType() == Type::RAW16) index = 0;
        if(step % 2 == 0) previous = index;
        Config config;
        CHANGES[index].apply(config);
        CAPTURE(step, CHANGES[index].name, frame->getType(), frame->getWidth(), frame->getHeight(), frame->getStride());
        const auto out = manip(frame, config);
        checkSameFrame(*out, *freshOutput(frame, config));
    }
}

TEST_CASE("reusePreviousImage works on the last frame, skipCurrentImage drops a frame, and both keep the configuration before") {
    Rand r(1);
    Manip manip;
    const auto first = picture(r, Type::NV12, 64, 48, 8, -0.2F);
    const auto second = picture(r, Type::NV12, 64, 48, 8, 0);
    const auto third = picture(r, Type::GRAY8, 60, 40, 8, 0);
    first->setSequenceNum(1);
    second->setSequenceNum(2);
    third->setSequenceNum(3);
    const auto crop = Config().addCrop(4, 4, 40, 30);
    checkSameFrame(*manip(first, crop), *freshOutput(first, crop));

    const auto rotate = Config().addRotateDeg(90).setReusePreviousImage(true);
    manip.node->inputConfig.send(std::make_shared<Config>(rotate));
    bool timedOut = false;
    const auto reused = manip.outputs->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE(reused != nullptr);
    CHECK(reused->getSequenceNum() == 1);
    checkSameFrame(*reused, *freshOutput(first, Config().addRotateDeg(90)));

    manip.node->inputConfig.send(std::make_shared<Config>(Config().setSkipCurrentImage(true)));
    manip.node->inputImage.send(second);
    const auto undistort = Config().setUndistort(true).setOutputSize(30, 30, Config::ResizeMode::STRETCH);
    const auto out = manip(third, undistort);
    CHECK(out->getSequenceNum() == 3);
    checkSameFrame(*out, *freshOutput(third, undistort));
    CHECK(manip.outputs->tryGet<dai::ImgFrame>() == nullptr);
}

TEST_CASE("without waitForMessage a configuration stays for the next frames until a new one arrives") {
    Rand r(2);
    HostPipeline pipeline;
    const auto node = pipeline.create<dai::node::ImageManip>();
    node->setRunOnHost(true);
    node->inputConfig.setWaitForMessage(false);
    const auto outputs = node->out.createOutputQueue();
    pipeline.start();
    const auto flip = Config().addFlipHorizontal();
    const auto crop = Config().addCrop(3, 5, 20, 20).setFrameType(Type::RGB888i);
    const std::vector<std::pair<const Config*, const Config*>> steps{{&flip, &flip}, {nullptr, &flip}, {&crop, &crop}, {nullptr, &crop}, {nullptr, &crop}};
    for(const auto& [sent, used] : steps) {
        const auto frame = picture(r, Type::GRAY8, 40, 30, 4, 0);
        if(sent != nullptr) node->inputConfig.send(std::make_shared<Config>(*sent));
        node->inputImage.send(frame);
        bool timedOut = false;
        const auto out = outputs->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
        REQUIRE(out != nullptr);
        checkSameFrame(*out, *freshOutput(frame, *used));
    }
}

TEST_CASE("one running ImageManip follows changes of type, size, stride and plane offsets of its input") {
    Rand r(seeds(2));
    Manip manip;
    const auto config = Config().addCrop(4, 2, 36, 24).addRotateDeg(12).setOutputSize(30, 20, Config::ResizeMode::LETTERBOX);
    for(int i = 0; i < 40; ++i) {
        const auto type = TYPES[static_cast<size_t>(r.integer(0, static_cast<int>(TYPES.size()) - 1))];
        const int even = isYuv(type) ? 2 : 1;
        const int w = even * r.integer(44 / even, 90 / even);
        const int h = even * r.integer(30 / even, 60 / even);
        const auto tight = picture(r, type, w, h, 0, 0);
        const auto padded = picture(r, type, w, h, 40, 0);
        copyPixels(*tight, *padded);
        CAPTURE(i, type, w, h, padded->getStride(), padded->fb.p1Offset, padded->fb.p2Offset, padded->fb.p3Offset);
        const auto fromTight = manip(tight, config);
        const auto fromPadded = manip(padded, config);
        checkSameFrame(*fromTight, *freshOutput(tight, config));
        checkSameFrame(*fromPadded, *fromTight);
    }
}

namespace {

constexpr int SENSOR_WIDTH = 320;
constexpr int SENSOR_HEIGHT = 200;
constexpr double DOT_BACKGROUND = 20;

cv::Mat dots(const std::vector<dai::Point2f>& at, int w, int h) {
    cv::Mat image(h, w, CV_8UC1, cv::Scalar(DOT_BACKGROUND));
    for(const auto& p : at) {
        for(int y = std::max(0, static_cast<int>(p.y) - 6); y < std::min(h, static_cast<int>(p.y) + 7); ++y) {
            for(int x = std::max(0, static_cast<int>(p.x) - 6); x < std::min(w, static_cast<int>(p.x) + 7); ++x) {
                const double dx = x + 0.5 - p.x;
                const double dy = y + 0.5 - p.y;
                const double value = DOT_BACKGROUND + 200 * std::exp(-(dx * dx + dy * dy) / (2 * 1.6 * 1.6));
                image.at<uint8_t>(y, x) = std::max(image.at<uint8_t>(y, x), static_cast<uint8_t>(std::lround(value)));
            }
        }
    }
    return image;
}

dai::Point2f centroid(dai::ImgFrame& frame, dai::Point2f near) {
    double sum = 0;
    double sx = 0;
    double sy = 0;
    const auto data = frame.getData();
    for(int y = static_cast<int>(near.y) - 5; y <= static_cast<int>(near.y) + 5; ++y) {
        for(int x = static_cast<int>(near.x) - 5; x <= static_cast<int>(near.x) + 5; ++x) {
            const double weight =
                std::max(0.0, data[frame.fb.p1Offset + static_cast<size_t>(y) * frame.getStride() + static_cast<size_t>(x)] - DOT_BACKGROUND - 8);
            sum += weight;
            sx += weight * (x + 0.5);
            sy += weight * (y + 0.5);
        }
    }
    return {static_cast<float>(sx / sum), static_cast<float>(sy / sum)};
}

bool inside(dai::Point2f p, unsigned w, unsigned h, float margin) {
    return p.x >= margin && p.y >= margin && p.x <= static_cast<float>(w) - margin && p.y <= static_cast<float>(h) - margin;
}

std::vector<dai::Point2f> landmarks() {
    std::vector<dai::Point2f> points;
    for(int j = 1; j < 6; ++j) {
        for(int i = 1; i < 9; ++i)
            points.emplace_back(static_cast<float>(SENSOR_WIDTH * i) / 9 + 0.3F * static_cast<float>(j),
                                static_cast<float>(SENSOR_HEIGHT * j) / 6 + 0.2F * static_cast<float>(i));
    }
    return points;
}

double largestLandmarkError(dai::ImgFrame& in, dai::ImgFrame& out, const std::vector<dai::Point2f>& ideal, const std::vector<dai::Point2f>& drawn) {
    double worst = 0;
    int measured = 0;
    for(size_t i = 0; i < ideal.size(); ++i) {
        const auto expected = out.transformation.transformPoint(ideal[i]);
        if(!inside(drawn[i], in.getWidth(), in.getHeight(), 8) || !inside(expected, out.getWidth(), out.getHeight(), 8)) continue;
        worst = largest({worst, dist(centroid(out, expected), expected)});
        ++measured;
    }
    REQUIRE(measured >= 4);
    return worst;
}

}  // namespace

TEST_CASE("each landmark is where the output ImgTransformation says, while the input transformation and the configuration change") {
    Manip manip;
    const std::vector<std::function<dai::ImgTransformation()>> inputs{
        [] { return dai::ImgTransformation(SENSOR_WIDTH, SENSOR_HEIGHT, intrinsics(SENSOR_WIDTH, SENSOR_HEIGHT)); },
        [] {
            auto t = dai::ImgTransformation(SENSOR_WIDTH, SENSOR_HEIGHT, intrinsics(SENSOR_WIDTH, SENSOR_HEIGHT));
            t.addCrop(40, 20, 240, 160).addScale(0.75F, 0.75F).setSize(180, 120);
            return t;
        },
        [] {
            auto t = dai::ImgTransformation(SENSOR_WIDTH, SENSOR_HEIGHT, intrinsics(SENSOR_WIDTH, SENSOR_HEIGHT));
            t.addFlipHorizontal().addScale(1.25F, 1.25F).setSize(400, 250);
            return t;
        },
    };
    const std::vector<Change> changes{
        {"nothing", [](Config&) {}},
        {"crop", [](Config& c) { c.addCrop(30, 20, 120, 90); }},
        {"rotation", [](Config& c) { c.addRotateDeg(31); }},
        {"right angle and flip", [](Config& c) { c.addRotateDeg(270).addFlipVertical(); }},
        {"scale", [](Config& c) { c.addScale(1.7F, 1.3F); }},
        {"affine", [](Config& c) { c.addTransformAffine({1.1F, 0.2F, -0.1F, 0.9F}); }},
        {"perspective", [](Config& c) { c.addTransformPerspective({1, 0.05F, 2, 0.02F, 1, 3, 0.0008F, 0.0004F, 1}); }},
        {"rotated crop", [](Config& c) { c.addCropRotatedRect({{100, 70}, {110, 80}, -20}); }},
        {"letterbox", [](Config& c) { c.setOutputSize(150, 150, Config::ResizeMode::LETTERBOX); }},
        {"center crop", [](Config& c) { c.setOutputSize(90, 120, Config::ResizeMode::CENTER_CROP); }},
        {"stretch", [](Config& c) { c.setOutputSize(210, 95, Config::ResizeMode::STRETCH); }},
    };
    Rand r(3);
    const auto ideal = landmarks();
    for(int step = 0; step < 33; ++step) {
        const auto input = inputs[static_cast<size_t>(step % 3)]();
        const auto& change = changes[static_cast<size_t>(step < 11 ? step : r.integer(0, static_cast<int>(changes.size()) - 1))];
        std::vector<dai::Point2f> drawn;
        drawn.reserve(ideal.size());
        for(const auto& s : ideal) drawn.push_back(input.transformPoint(s));
        const auto frame = frameOf(dots(drawn, static_cast<int>(input.getSize().first), static_cast<int>(input.getSize().second)));
        frame->transformation = input;
        Config config;
        change.apply(config);
        CAPTURE(step, change.name, step % 3);
        CHECK(largestLandmarkError(*frame, *manip(frame, config), ideal, drawn) < 0.2);
    }
}

TEST_CASE("undistortion moves each landmark to where the output ImgTransformation says, while the distortion comes and goes") {
    Manip manip;
    const auto k = intrinsics(SENSOR_WIDTH, SENSOR_HEIGHT);
    const auto ideal = landmarks();
    for(const float k1 : {-0.15F, 0.0F, -0.15F, 0.1F, 0.0F}) {
        for(const bool crop : {false, true}) {
            std::vector<dai::Point2f> drawn;
            for(const auto& s : ideal) {
                const double xn = (s.x - 0.5 - k[0][2]) / k[0][0];
                const double yn = (s.y - 0.5 - k[1][2]) / k[1][1];
                const double scale = 1 + k1 * (xn * xn + yn * yn);
                drawn.emplace_back(static_cast<float>(xn * scale * k[0][0] + k[0][2] + 0.5), static_cast<float>(yn * scale * k[1][1] + k[1][2] + 0.5));
            }
            const auto frame = frameOf(dots(drawn, SENSOR_WIDTH, SENSOR_HEIGHT));
            std::vector<float> distortion;
            if(k1 != 0) distortion = {k1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
            frame->transformation = dai::ImgTransformation(SENSOR_WIDTH, SENSOR_HEIGHT, k, dai::CameraModel::Perspective, distortion);
            Config config;
            config.setUndistort(true);
            if(crop) config.addCrop(50, 30, 200, 140);
            CAPTURE(k1, crop);
            const auto out = manip(frame, config);
            CHECK(out->transformation.getDistortionCoefficients().empty());
            CHECK(largestLandmarkError(*frame, *out, ideal, drawn) < 0.2);
        }
    }
}

TEST_CASE("operations that cancel each other give the input back") {
    Rand r(seeds(2));
    Manip manip;
    const std::vector<Change> identities{
        {"two horizontal flips", [](Config& c) { c.addFlipHorizontal().addFlipHorizontal(); }},
        {"two vertical flips", [](Config& c) { c.addFlipVertical().addFlipVertical(); }},
        {"four right angles", [](Config& c) { c.addRotateDeg(90).addRotateDeg(90).addRotateDeg(90).addRotateDeg(90); }},
        {"half turn and flips", [](Config& c) { c.addRotateDeg(180).addFlipHorizontal().addFlipVertical(); }},
        {"scale and its inverse", [](Config& c) { c.addScale(2, 4).addScale(0.5F, 0.25F); }},
        {"crop of the whole picture", [](Config&) {}},
    };
    for(const auto type : TYPES) {
        const int even = isYuv(type) ? 2 : 1;
        const int w = even * r.integer(40 / even, 80 / even);
        const int h = even * r.integer(30 / even, 60 / even);
        const auto in = picture(r, type, w, h, 16, 0);
        for(const auto& identity : identities) {
            Config config;
            identity.apply(config);
            if(identity.name == "crop of the whole picture") config.addCrop(0, 0, static_cast<uint32_t>(w), static_cast<uint32_t>(h));
            CAPTURE(type, identity.name, w, h);
            const auto out = manip(in, config);
            REQUIRE(out->getType() == type);
            REQUIRE(out->getWidth() == in->getWidth());
            REQUIRE(out->getHeight() == in->getHeight());
            CHECK(pixels(*out) == pixels(*in));
            CHECK(maxDiff(out->transformation.getMatrix(), in->transformation.getMatrix()) < 1e-4);
        }
    }
}

TEST_CASE("two ImageManips in a row give the picture and the transformation of one with both operations") {
    Rand r(seeds(2));
    Manip first;
    Manip second;
    Manip both;
    const std::vector<Change> exact{
        {"right angle", [](Config& c) { c.addRotateDeg(90); }},
        {"half turn", [](Config& c) { c.addRotateDeg(180); }},
        {"horizontal flip", [](Config& c) { c.addFlipHorizontal(); }},
        {"vertical flip", [](Config& c) { c.addFlipVertical(); }},
        {"crop", [](Config& c) { c.addCrop(4, 6, 40, 30); }},
    };
    for(int i = 0; i < 24; ++i) {
        const auto type = TYPES[static_cast<size_t>(i) % TYPES.size()];
        const auto& a = exact[static_cast<size_t>(r.integer(0, static_cast<int>(exact.size()) - 1))];
        const auto& b = exact[static_cast<size_t>(r.integer(0, static_cast<int>(exact.size()) - 2))];
        const int even = isYuv(type) ? 2 : 1;
        const int w = even * r.integer(50 / even, 70 / even);
        const int h = even * r.integer(40 / even, 50 / even);
        const auto in = picture(r, type, w, h, 8, 0);
        Config ca;
        Config cb;
        Config cab;
        a.apply(ca);
        b.apply(cb);
        a.apply(cab);
        b.apply(cab);
        CAPTURE(type, a.name, b.name, w, h);
        const auto chained = second(first(in, ca), cb);
        const auto once = both(in, cab);
        REQUIRE(chained->getWidth() == once->getWidth());
        REQUIRE(chained->getHeight() == once->getHeight());
        CHECK(pixels(*chained) == pixels(*once));
        CHECK(maxDiff(chained->transformation.getMatrix(), once->transformation.getMatrix()) < 1e-3);
    }
}

TEST_CASE("a frame whose output does not fit maxOutputFrameSize is dropped, and the next frames are right") {
    Rand r(4);
    HostPipeline pipeline;
    const auto node = pipeline.create<dai::node::ImageManip>();
    node->setRunOnHost(true);
    node->inputConfig.setWaitForMessage(true);
    node->setMaxOutputFrameSize(64 * 64 * 3);
    const auto outputs = node->out.createOutputQueue();
    pipeline.start();
    const auto small = Config().setOutputSize(64, 64, Config::ResizeMode::STRETCH).setFrameType(Type::RGB888i);
    const auto large = Config().setOutputSize(66, 64, Config::ResizeMode::STRETCH).setFrameType(Type::RGB888i);
    for(int i = 0; i < 4; ++i) {
        const auto frame = picture(r, Type::NV12, 80, 60, 8, 0);
        frame->setSequenceNum(i);
        node->inputConfig.send(std::make_shared<Config>(i % 2 ? large : small));
        node->inputImage.send(frame);
        if(i % 2) continue;
        bool timedOut = false;
        const auto out = outputs->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
        REQUIRE(out != nullptr);
        CHECK(out->getSequenceNum() == i);
        checkSameFrame(*out, *freshOutput(frame, small));
    }
    CHECK(pipeline.isRunning());
    CHECK(outputs->tryGet<dai::ImgFrame>() == nullptr);
}

TEST_CASE("a crop that leaves the picture copies the inside and fills the outside with the background color") {
    Rand r(5);
    Manip manip;
    const auto in = picture(r, Type::GRAY8, 60, 40, 8, 0);
    const auto out = manip(in, Config().addCrop(50, 30, 20, 16).setBackgroundColor(77));
    REQUIRE(out->getWidth() == 20);
    REQUIRE(out->getHeight() == 16);
    const auto source = in->getData();
    const auto result = out->getData();
    for(size_t y = 0; y < 16; ++y) {
        for(size_t x = 0; x < 20; ++x) {
            const bool inPicture = x < 10 && y < 10;
            const uint8_t want = inPicture ? source[in->fb.p1Offset + (30 + y) * in->getStride() + 50 + x] : 77;
            CAPTURE(x, y);
            CHECK(result[out->fb.p1Offset + y * out->getStride() + x] == want);
        }
    }
}
