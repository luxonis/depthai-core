#include <opencv2/calib3d.hpp>

#include "refinement.hpp"
using Socket = dai::CameraBoardSocket;
constexpr int W = 320, H = 200;
const std::array<Socket, 2> SOCKETS = {Socket::CAM_B, Socket::CAM_C};

struct Lens {
    Mat3 k;
    std::vector<float> d;
    std::optional<dai::DistortionRefinement> r;
};
Lens randomLens(Rand& r, bool refined) {
    Lens c;
    c.k = {{{static_cast<float>(r.real(180, 260)), 0, static_cast<float>(r.real(130, 190))},
            {0, static_cast<float>(r.real(180, 260)), static_cast<float>(r.real(80, 120))},
            {0, 0, 1}}};
    c.d.assign(14, 0.f);
    c.d[0] = static_cast<float>(r.real(-0.1, 0.1));
    if(refined) c.r = randomRefinement(r);  // Up to 8 px
    return c;
}
cv::Mat texture(Rand& r, int w, int h) {  // Smooth: a cell of the noise is 10 px
    cv::Mat m;
    cv::resize(randomImage(r, w / 10, h / 10), m, {w, h}, 0, 0, cv::INTER_CUBIC);
    return m;
}
// Largest difference of the undistorted plane to the raw plane that is sampled at K * (u + d(u)), u = ray of the pixel through the OpenCV model.
// scale = 0.5 for a chroma plane: its matrices are K / 2.
double error(const cv::Mat& raw, const cv::Mat& out, const Lens& lens, const dai::ImgTransformation& from, const dai::ImgTransformation& to, double scale = 1) {
    const auto k = to.getIntrinsicMatrix();
    const auto r = to.getExtrinsicsTransformationMatrixTo(from);
    std::vector<cv::Point> pixels;
    std::vector<cv::Point3d> rays;
    for(int y = 0; y < out.rows; y += 3) {
        for(int x = 0; x < out.cols; x += 3) {
            const double a = (x / scale - k[0][2]) / k[0][0], b = (y / scale - k[1][2]) / k[1][1];
            pixels.emplace_back(x, y);
            rays.emplace_back(r[0][0] * a + r[0][1] * b + r[0][2], r[1][0] * a + r[1][1] * b + r[1][2], r[2][0] * a + r[2][1] * b + r[2][2]);
        }
    }
    std::vector<cv::Point2d> lensed;
    cv::projectPoints(rays, cv::Vec3d(), cv::Vec3d(), cv::Matx33d::eye(), lens.d, lensed);
    double worst = 0;
    size_t inside = 0;
    for(size_t i = 0; i < pixels.size(); ++i) {
        const auto u = lens.r ? refine(*lens.r, lensed[i]) : lensed[i];
        const double x = scale * (lens.k[0][0] * u.x + lens.k[0][2]), y = scale * (lens.k[1][1] * u.y + lens.k[1][2]);
        const int x0 = static_cast<int>(std::floor(x)), y0 = static_cast<int>(std::floor(y));
        if(x0 < 1 || y0 < 1 || x0 > raw.cols - 3 || y0 > raw.rows - 3) continue;
        const auto at = [&](int dx, int dy) { return static_cast<double>(raw.at<uint8_t>(y0 + dy, x0 + dx)); };
        const double a = x - x0, b = y - y0;
        const double expected = (1 - b) * ((1 - a) * at(0, 0) + a * at(1, 0)) + b * ((1 - a) * at(0, 1) + a * at(1, 1));
        worst = std::max(worst, std::abs(expected - out.at<uint8_t>(pixels[i])));
        ++inside;
    }
    REQUIRE(inside > pixels.size() / 2);
    return worst;
}
// 0.5 for the rounding of the pixel, 0.02 for the 15 bit weights, and the fixed point map rounds each coordinate to 1/32 px: 1/64 px times the largest step
double tolerance(const cv::Mat& raw) {
    return 0.52 + (maxAbs(raw.colRange(1, raw.cols), raw.colRange(0, raw.cols - 1)) + maxAbs(raw.rowRange(1, raw.rows), raw.rowRange(0, raw.rows - 1))) / 64;
}
dai::CalibrationHandler calibrationOf(const std::array<Lens, 2>& lenses) {  // Two times the size of the frames
    dai::CalibrationHandler c;
    for(int i = 0; i < 2; ++i) {
        const auto& k = lenses[i].k;
        c.setCameraIntrinsics(SOCKETS[i], {{2 * k[0][0], 0, 2 * k[0][2]}, {0, 2 * k[1][1], 2 * k[1][2]}, {0, 0, 1}}, 2 * W, 2 * H);
        c.setDistortionCoefficients(SOCKETS[i], lenses[i].d);
        if(lenses[i].r) c.setDistortionRefinement(SOCKETS[i], *lenses[i].r);
    }
    return c;
}
std::shared_ptr<dai::ImgFrame> rawFrame(Rand& r, const cv::Mat& m, const Lens& lens, int side, double turned = 1) {
    auto f = frameOf(m);
    f->setInstanceNum(static_cast<unsigned>(SOCKETS[side]));
    f->transformation = dai::ImgTransformation(W, H, lens.k, dai::CameraModel::Perspective, lens.d);
    const auto tilt = [&] { return turned * r.real(-0.05, 0.05); };
    const double rvec[3] = {side * tilt(), side * tilt(), side * tilt()};
    const auto rotation = dai::matrix::rvecToRotationMatrix(rvec);
    f->transformation.setExtrinsics(dai::Extrinsics(
        {{rotation[0][0], rotation[0][1], rotation[0][2]}, {rotation[1][0], rotation[1][1], rotation[1][2]}, {rotation[2][0], rotation[2][1], rotation[2][2]}},
        dai::Point3f(side * 7.5f, side * static_cast<float>(turned * r.real(-0.2, 0.2)), 0),
        Socket::CAM_A));
    f->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(1)));
    return f;
}
std::shared_ptr<dai::ImgFrame> receive(dai::MessageQueue& q) {
    bool timedOut = false;
    auto f = q.get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE(f != nullptr);
    return f;
}

TEST_CASE("Rectification samples the raw image where the lens model of the present calibration says, after each change of the refinements") {
    const bool enabled = GENERATE(true, false), ideal = GENERATE(false, true);  // Ideal: OpenCV alone has nothing to correct in the pair
    Rand r(3);
    HostPipeline p;
    p.enableDistortionRefinement(enabled);
    auto node = p.create<dai::node::Rectification>();
    node->setRunOnHost(true);
    std::array<Lens, 2> lenses = {randomLens(r, true), randomLens(r, true)};
    lenses[1].d[0] = 0;  // Only the refinement: OpenCV alone has nothing to correct in this camera
    if(ideal) lenses[0] = lenses[1];
    const std::array<cv::Mat, 2> raw = {texture(r, W, H), texture(r, W, H)};
    const std::array<std::shared_ptr<dai::ImgFrame>, 2> in = {rawFrame(r, raw[0], lenses[0], 0), rawFrame(r, raw[1], lenses[1], 1, !ideal)};
    const std::array<std::shared_ptr<dai::InputQueue>, 2> inputs = {node->input1.createInputQueue(), node->input2.createInputQueue()};
    const std::array<std::shared_ptr<dai::MessageQueue>, 2> outputs = {node->output1.createOutputQueue(), node->output2.createOutputQueue()};
    p.start();
    std::array<std::shared_ptr<dai::ImgFrame>, 2> out;
    bool calibrated = false;  // The first pair comes before the first calibration
    for(const std::array<bool, 2> refined :
        std::vector<std::array<bool, 2>>{{false, false}, {true, true}, {true, true}, {false, true}, {true, false}, {false, false}, {true, true}}) {
        CAPTURE(enabled, ideal, refined[0], refined[1]);
        for(int i = 0; i < 2; ++i) lenses[i].r = refined[i] ? randomLens(r, true).r : std::nullopt;
        if(std::exchange(calibrated, true)) p.setCalibrationData(calibrationOf(lenses));
        for(int i = 0; i < 2; ++i) inputs[i]->send(in[i]);
        out = {receive(*outputs[0]), receive(*outputs[1])};
        for(int i = 0; i < 2; ++i) {
            auto lens = lenses[i];
            if(!enabled) lens.r.reset();
            CHECK(error(raw[i], out[i]->getFrame(), lens, in[i]->transformation, out[i]->transformation) <= tolerance(raw[i]));
            lens.r = refined[i] && enabled ? std::nullopt : randomLens(r, true).r;  // The other model must not fit
            CHECK(error(raw[i], out[i]->getFrame(), lens, in[i]->transformation, out[i]->transformation) > 20);
        }
        // Rectified: equal matrices, no rotation, and the second camera is on the x axis of the first
        CHECK(maxDiff(out[0]->transformation.getIntrinsicMatrix(), out[1]->transformation.getIntrinsicMatrix()) == 0);
        const auto pose = out[0]->transformation.getExtrinsicsTransformationMatrixTo(out[1]->transformation);
        Mat4 expected = {{{1, 0, 0, pose[0][3]}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
        CHECK(maxDiff(pose, expected) < 1e-5);  // 7.5 cm in float32, about 10 products of rotations
        CHECK(std::abs(pose[0][3]) > 7.4);
    }
    // A second rectification of the pair changes nothing, although the cameras have a refinement
    for(int i = 0; i < 2; ++i) inputs[i]->send(out[i]);
    for(int i = 0; i < 2; ++i) CHECK(maxAbs(receive(*outputs[i])->getFrame(), out[i]->getFrame()) == 0);
}

struct Manip {
    HostPipeline p;
    std::shared_ptr<dai::InputQueue> in;
    std::shared_ptr<dai::MessageQueue> out;
    Manip(bool enabled, const dai::CalibrationHandler& calibration) {
        p.enableDistortionRefinement(enabled);
        p.setCalibrationData(calibration);
        auto node = p.create<dai::node::ImageManip>();
        node->setRunOnHost(true);
        node->initialConfig->setUndistort(true);
        in = node->inputImage.createInputQueue();
        out = node->out.createOutputQueue();
        p.start();
    }
    std::shared_ptr<dai::ImgFrame> operator()(const std::shared_ptr<dai::ImgFrame>& f) {
        in->send(f);
        return receive(*out);
    }
};

TEST_CASE("ImageManip undistorts each plane with the lens model of the camera of the frame") {
    const bool enabled = GENERATE(true, false);
    Rand r(4);
    std::array<Lens, 2> lenses = {randomLens(r, true), randomLens(r, false)};
    lenses[1].d = lenses[0].d;  // Only the socket tells the cameras apart
    Manip manip(enabled, calibrationOf(lenses));
    for(const int side : {0, 1, 0}) {
        CAPTURE(enabled, side);
        auto lens = lenses[side];
        if(!enabled) lens.r.reset();
        const std::array<cv::Mat, 3> raw = {texture(r, W, H), texture(r, W / 2, H / 2), texture(r, W / 2, H / 2)};
        cv::Mat chroma, nv12;
        cv::merge(std::vector<cv::Mat>{raw[1], raw[2]}, chroma);
        cv::vconcat(raw[0], chroma.reshape(1), nv12);
        auto in = rawFrame(r, nv12, lens, side);
        in->setType(dai::ImgFrame::Type::NV12);
        in->setHeight(H);
        in->fb.p2Offset = in->fb.p3Offset = W * H;
        const auto out = manip(in);
        std::vector<cv::Mat> uv;
        cv::split(cv::Mat(H / 2, W / 2, CV_8UC2, out->getData().data() + out->fb.p2Offset, out->getStride()), uv);
        const cv::Mat luma(H, W, CV_8UC1, out->getData().data(), out->getStride());
        CHECK(error(raw[0], luma, lens, in->transformation, out->transformation) <= tolerance(raw[0]));
        for(int c = 0; c < 2; ++c) CHECK(error(raw[1 + c], uv[c], lens, in->transformation, out->transformation, 0.5) <= tolerance(raw[1 + c]));
        CHECK(out->transformation.getDistortionCoefficients().empty());
        CHECK(out->getData().size() - out->fb.p2Offset <= out->fb.p2Offset / 2 + 4096);  // The chroma plane has half the rows, and a plane ends on a page
    }
    for(const int side : {0, 1, 0}) {  // An image without distortion, or with the distortion of another calibration, gets no refinement
        CAPTURE(enabled, side);
        auto lens = lenses[side];
        const auto raw = texture(r, W, H);
        auto in = rawFrame(r, raw, lens, side);
        in->transformation.setDistortionCoefficients({});
        CHECK(maxAbs(manip(in)->getFrame(), raw) == 0);
        lens.d[0] += 0.05f;
        lens.r.reset();
        in = rawFrame(r, raw, lens, side);
        const auto other = manip(in);
        CHECK(error(raw, other->getFrame(), lens, in->transformation, other->transformation) <= tolerance(raw));
    }
}
