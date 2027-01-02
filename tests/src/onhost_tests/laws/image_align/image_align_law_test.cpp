#include <utility>

#include "../align/align_law.hpp"

namespace {

std::vector<uint8_t> bytesOf(const std::shared_ptr<dai::Buffer>& b) {
    REQUIRE(b != nullptr);
    const auto data = std::as_const(*b).getData();
    return {data.begin(), data.end()};
}

cv::Mat noise(const Cam& c, unsigned seed, int type) {
    Rand r(seed);
    cv::Mat m = randomImage(r, c.w, c.h, type);
    if(type == CV_16UC1) m = m * 8 + 500;
    return m;
}

cv::Mat pictureOf(const Cam& c, unsigned seed, Type type) {
    if(type == Type::RAW16) return noise(c, seed, CV_16UC1);
    if(type == Type::GRAY8 || type == Type::RAW8) return noise(c, seed, CV_8UC1);
    return noise(c, seed, CV_8UC3);
}

std::shared_ptr<dai::ImgFrame> withSocket(std::shared_ptr<dai::ImgFrame> f, dai::CameraBoardSocket socket) {
    f->setInstanceNum(static_cast<unsigned>(socket));
    return f;
}

Cam evenCam(Rand& r, bool distorted) {
    Cam c = randomCam(r, distorted);
    c.w -= c.w % 4;
    c.h -= c.h % 4;
    return c;
}

std::array<cv::Mat, 3> planesOf(const cv::Mat& frame, Type type, int w, int h) {
    const cv::Mat luma = frame.rowRange(0, h);
    if(type == Type::YUV420p) return {luma, frame.rowRange(h, h + h / 4).reshape(1, h / 2), frame.rowRange(h + h / 4, h + h / 2).reshape(1, h / 2)};
    std::vector<cv::Mat> chroma;
    cv::split(frame.rowRange(h, h + h / 2).reshape(2, h / 2), chroma);
    REQUIRE(chroma[0].cols == w / 2);
    return {luma, chroma[0], chroma[1]};
}

cv::Mat slantedDepth(const Cam& c, double z0, double gx, double gy) {
    cv::Mat m(c.h, c.w, CV_16UC1);
    for(int y = 0; y < c.h; ++y)
        for(int x = 0; x < c.w; ++x) m.at<uint16_t>(y, x) = static_cast<uint16_t>(std::lround(z0 + gx * (x - c.w / 2.0) + gy * (y - c.h / 2.0)));
    return m;
}

cv::Mat depthOf(dai::ImgFrame& f) {
    return f.getFrame(true);
}

}  // namespace

TEST_CASE("each aligned depth pixel is a point of the input depth seen by the target camera, with its axial depth") {
    const auto seed = seeds(12);
    Rand r(seed);
    const Cam from = randomCam(r, seed % 2 == 1), to = randomCam(r, false);
    const double baseline = r.real(30, 90) * (r.integer(0, 1) ? 1 : -1);
    const Pose pose = randomPose(r, 8, {baseline, r.real(-10, 10), r.real(-10, 10)});
    const double z0 = r.real(700, 2500), gx = r.real(-2, 2), gy = r.real(-2, 2);
    const auto depthAt = [&](cv::Point2d p) { return z0 + gx * (p.x - from.w / 2.0) + gy * (p.y - from.h / 2.0); };

    HostNode<ImageAlign> node;
    auto out = node(frameOf(slantedDepth(from, z0, gx, gy), Type::RAW16, transformationOf(from, pose)), transformationOf(to));
    const cv::Mat aligned = depthOf(*out);
    REQUIRE(aligned.cols == to.w);
    REQUIRE(aligned.rows == to.h);

    const cv::Matx33d toInverse = to.k.inv();
    double worst = 0;
    int checked = 0, expected = 0, found = 0;
    for(int v = 0; v < to.h; ++v) {
        for(int u = 0; u < to.w; ++u) {
            const cv::Vec3d ray = toInverse * cv::Vec3d(u, v, 1);
            const uint16_t z = aligned.at<uint16_t>(v, u);
            const cv::Vec3d guess = pose.r.t() * (ray * z0 - pose.t);
            const cv::Point2d guessPixel = from.pixel(guess);
            const bool inside = guessPixel.x > 6 && guessPixel.y > 6 && guessPixel.x < from.w - 7 && guessPixel.y < from.h - 7;
            expected += inside;
            found += inside && z != 0;
            if(z == 0) continue;
            const cv::Vec3d point = pose.r.t() * (ray * z - pose.t);
            const cv::Point2d pixel = from.pixel(point);
            CAPTURE(u, v, z, pixel.x, pixel.y);
            REQUIRE(pixel.x > -3.5);
            REQUIRE(pixel.y > -3.5);
            REQUIRE(pixel.x < from.w + 2.5);
            REQUIRE(pixel.y < from.h + 2.5);
            worst = std::max(worst, std::abs(point[2] - depthAt(pixel)) / (2.5 * (std::abs(gx) + std::abs(gy)) + 0.025 * point[2] / from.k(0, 0) + 1));
            ++checked;
        }
    }
    CAPTURE(seed, worst, checked, expected, found);
    CHECK(worst <= 1.0);
    REQUIRE(expected > to.w * to.h / 16);
    CHECK(found >= expected * 0.95);
}

TEST_CASE("a static depth plane moves a picture along a horizontal baseline by the rounded disparity") {
    const auto seed = seeds(12);
    Rand r(seed);
    Cam c = randomCam(r, false);
    const double baseline = r.real(20, 90) * (r.integer(0, 1) ? 1 : -1);
    const auto plane = static_cast<uint16_t>(std::max(r.integer(400, 4000), static_cast<int>(std::ceil(4 * c.k(0, 0) * std::abs(baseline) / c.w))));
    const Type type = seed % 3 == 0 ? Type::RAW8 : Type::GRAY8;
    const cv::Mat in = noise(c, seed, CV_8UC1);
    HostNode<ImageAlign> node;
    auto out = node(frameOf(in, type, transformationOf(c, {cv::Matx33d::eye(), {baseline, 0, 0}})), transformationOf(c), plane);
    const cv::Mat aligned = out->getFrame(true);
    const int shift = static_cast<int>(std::lround(c.k(0, 0) * baseline / plane));
    CAPTURE(seed, baseline, plane, shift);
    int compared = 0, equal = 0;
    for(int y = 1; y < c.h - 1; ++y) {
        for(int x = 1; x < c.w - 1; ++x) {
            const int source = x - shift;
            if(source < 1 || source >= c.w - 1) continue;
            ++compared;
            equal += aligned.at<uint8_t>(y, x) == in.at<uint8_t>(y, source);
        }
    }
    REQUIRE(compared > c.w * c.h / 4);
    CHECK(equal == compared);
}

TEST_CASE("a static depth plane set at run time gives the picture of a new node with that plane, in any order") {
    const auto seed = seeds(6);
    Rand r(seed);
    const Type type = std::array<Type, 3>{Type::GRAY8, Type::NV12, Type::RAW16}[seed % 3];
    const Cam from = evenCam(r, true), to = evenCam(r, false);
    const auto source = transformationOf(from, randomPose(r, 10, {r.real(40, 90), r.real(-5, 5), r.real(-5, 5)}));
    const auto target = transformationOf(to);
    const auto in = frameOf(pictureOf(from, seed, type), type, source);
    const std::array<uint16_t, 7> planes{0, 1000, 600, 0, 1500, 1000, 0};
    std::map<uint16_t, std::vector<uint8_t>> fresh;
    for(const auto plane : planes) {
        if(fresh.count(plane)) continue;
        HostNode<ImageAlign> once;
        fresh[plane] = bytesOf(once(in, target, plane));
    }
    CHECK(fresh[0] != fresh[1000]);
    CHECK(fresh[600] != fresh[1000]);
    HostNode<ImageAlign> node;
    for(size_t i = 0; i < planes.size(); ++i) {
        CAPTURE(seed, type, i, planes[i]);
        CHECK(bytesOf(node(in, target, planes[i])) == fresh[planes[i]]);
    }
}

TEST_CASE("the initial static depth plane gives the picture of the same plane sent at run time") {
    Rand r(11);
    const Cam from = randomCam(r, false), to = randomCam(r, false);
    const auto source = transformationOf(from, randomPose(r, 5, {60, 0, 0}));
    const auto target = transformationOf(to);
    const auto in = frameOf(noise(from, 4, CV_8UC1), Type::GRAY8, source);
    HostNode<ImageAlign> runtime;
    const auto expected = bytesOf(runtime(in, target, 700));
    HostNode<ImageAlign> initial(dai::Interpolation::NEAREST_NEIGHBOR, [](ImageAlign& n) {
        n.initialConfig->staticDepthPlane = 700;
        n.inputConfig.setWaitForMessage(false);
    });
    initial.node->inputAlignTo.send(targetOf(target));
    CHECK(bytesOf(initial.send(in)) == expected);
}

TEST_CASE("a picture mirrored with its transformation gives the same aligned picture") {
    const auto seed = seeds(6);
    Rand r(seed);
    const Type type = std::array<Type, 3>{Type::GRAY8, Type::RAW16, Type::RAW8}[seed % 3];
    const Cam from = evenCam(r, false), to = evenCam(r, false);
    const auto source = transformationOf(from, randomPose(r, 6, {r.real(40, 90), 0, 0}));
    const auto target = transformationOf(to);
    const cv::Mat picture = pictureOf(from, seed, type);
    cv::Mat mirrored;
    cv::flip(picture, mirrored, 1);
    auto mirroredSource = source;
    mirroredSource.addFlipHorizontal();
    HostNode<ImageAlign> plain, flipped;
    const auto a = plain(frameOf(picture, type, source), target, type == Type::RAW16 ? 0 : 900);
    const auto b = flipped(frameOf(mirrored, type, mirroredSource), target, type == Type::RAW16 ? 0 : 900);
    const cv::Mat x = a->getFrame(true), y = b->getFrame(true);
    CAPTURE(seed, type);
    CHECK(cv::countNonZero(x != y) <= static_cast<int>(x.total() / 100));
    CHECK(cv::countNonZero(x) > static_cast<int>(x.total() / 8));
}

TEST_CASE("a mirrored target gives the mirrored aligned picture") {
    const auto seed = seeds(6);
    Rand r(seed);
    const Type type = seed % 2 ? Type::RAW16 : Type::GRAY8;
    const Cam from = randomCam(r, false), to = randomCam(r, false);
    const auto source = transformationOf(from, randomPose(r, 6, {r.real(40, 90), 0, 0}));
    const auto target = transformationOf(to);
    auto mirroredTarget = target;
    mirroredTarget.addFlipHorizontal();
    const auto in = frameOf(pictureOf(from, seed, type), type, source);
    HostNode<ImageAlign> plain, flipped;
    const cv::Mat a = plain(in, target, type == Type::RAW16 ? 0 : 900)->getFrame(true);
    const cv::Mat b = flipped(in, mirroredTarget, type == Type::RAW16 ? 0 : 900)->getFrame(true);
    cv::Mat mirrored;
    cv::flip(a, mirrored, 1);
    CAPTURE(seed, type);
    CHECK(cv::countNonZero(mirrored != b) <= static_cast<int>(a.total() / 100));
    CHECK(cv::countNonZero(a) > static_cast<int>(a.total() / 8));
}

TEST_CASE("an output size equals aligning to the target scaled to that size") {
    const auto seed = seeds(6);
    Rand r(seed);
    const Type type = std::array<Type, 3>{Type::GRAY8, Type::RAW16, Type::NV12}[seed % 3];
    const Cam from = evenCam(r, false), to = evenCam(r, false);
    const auto source = transformationOf(from, randomPose(r, 6, {r.real(40, 90), 0, 0}));
    const auto target = transformationOf(to);
    auto half = target;
    half.addScale(0.5f, 0.5f);
    const auto in = frameOf(pictureOf(from, seed, type), type, source);
    HostNode<ImageAlign> scaled(dai::Interpolation::NEAREST_NEIGHBOR, [&](ImageAlign& n) { n.setOutputSize(to.w / 2, to.h / 2); });
    HostNode<ImageAlign> plain;
    const auto a = scaled(in, target, type == Type::RAW16 ? 0 : 800);
    const auto b = plain(in, half, type == Type::RAW16 ? 0 : 800);
    CAPTURE(seed, type);
    REQUIRE(a->getWidth() == static_cast<unsigned>(to.w / 2));
    REQUIRE(a->getHeight() == static_cast<unsigned>(to.h / 2));
    CHECK(a->transformation.isEqualTransformation(b->transformation));
    CHECK(bytesOf(a) == bytesOf(b));
}

TEST_CASE("NV12 and YUV420p pictures of the same colors give the same aligned planes, and a flat color stays that color") {
    const auto seed = seeds(4);
    Rand r(seed);
    const Cam from = evenCam(r, false), to = evenCam(r, false);
    const auto source = transformationOf(from, randomPose(r, 6, {r.real(40, 90), 0, 0}));
    const auto target = transformationOf(to);
    cv::Mat bgr(from.h, from.w, CV_8UC3);
    for(int y = 0; y < from.h; ++y)
        for(int x = 0; x < from.w; ++x) bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(static_cast<uint8_t>(x / 8 * 40), static_cast<uint8_t>(y / 8 * 30), 128);
    HostNode<ImageAlign> nv12Node, yuvNode;
    const auto nv12 = nv12Node(frameOf(bgr, Type::NV12, source), target, 900);
    const auto yuv = yuvNode(frameOf(bgr, Type::YUV420p, source), target, 900);
    const int w = to.w, h = to.h;
    const auto a = planesOf(nv12->getFrame(true), Type::NV12, w, h), b = planesOf(yuv->getFrame(true), Type::YUV420p, w, h);
    for(int plane = 0; plane < 3; ++plane) CHECK(cv::countNonZero(a[plane] != b[plane]) == 0);

    for(const Type type : {Type::NV12, Type::YUV420p}) {
        CAPTURE(seed, type);
        HostNode<ImageAlign> grayNode, flatNode;
        cv::Mat grayPicture;
        cv::cvtColor(noise(from, seed, CV_8UC1), grayPicture, cv::COLOR_GRAY2BGR);
        const auto grayIn = frameOf(grayPicture, type, source);
        const auto grayInput = planesOf(grayIn->getFrame(true), type, from.w, from.h);
        REQUIRE(cv::countNonZero(grayInput[1] != 128) + cv::countNonZero(grayInput[2] != 128) == 0);
        const auto gray = planesOf(grayNode(grayIn, target, 900)->getFrame(true), type, w, h);
        CHECK(cv::countNonZero(gray[1] != 128) == 0);
        CHECK(cv::countNonZero(gray[2] != 128) == 0);

        const auto in = frameOf(cv::Mat(from.h, from.w, CV_8UC3, cv::Scalar(40, 160, 220)), type, source);
        const auto input = planesOf(in->getFrame(true), type, from.w, from.h), output = planesOf(flatNode(in, target, 900)->getFrame(true), type, w, h);
        for(int plane = 0; plane < 3; ++plane) {
            double lo = 0, hi = 0;
            cv::minMaxLoc(input[plane], &lo, &hi);
            REQUIRE(lo == hi);
            const int black = plane == 0 ? 16 : 128, color = static_cast<int>(lo);
            cv::Mat between;
            cv::inRange(output[plane], std::min(black, color), std::max(black, color), between);
            CHECK(cv::countNonZero(between) == static_cast<int>(output[plane].total()));
            CHECK(cv::countNonZero(output[plane] == color) > static_cast<int>(output[plane].total() / 8));
        }
    }
}

TEST_CASE("a frame that cannot be aligned gives no output and does not change the next frame") {
    Rand r(21);
    const Cam from = randomCam(r, false), to = randomCam(r, false);
    const auto source = transformationOf(from, randomPose(r, 6, {60, 0, 0}));
    const auto target = transformationOf(to);
    for(const Type type : {Type::GRAY8, Type::RAW16}) {
        const auto good = frameOf(pictureOf(from, 3, type), type, source);
        HostNode<ImageAlign> fresh;
        const auto expected = bytesOf(fresh(good, target, type == Type::RAW16 ? 0 : 700));

        HostNode<ImageAlign> node;
        CHECK(bytesOf(node(good, target, type == Type::RAW16 ? 0 : 700)) == expected);
        const std::shared_ptr<dai::ImgFrame> bad[] = {frameOf(noise(from, 5, CV_8UC3), Type::BGR888i, source),
                                                      withSocket(frameOf(pictureOf(from, 6, type), type, source), dai::CameraBoardSocket::CAM_A)};
        for(const auto& frame : bad) {
            CAPTURE(type, frame->getType(), frame->getInstanceNum());
            node.sendConfig(type == Type::RAW16 ? 0 : 700);
            node.node->input.send(frame);
            node.sendConfig(type == Type::RAW16 ? 0 : 700);
            good->setSequenceNum(good->getSequenceNum() + 1);
            CHECK(bytesOf(node.send(good)) == expected);
        }
    }
}
