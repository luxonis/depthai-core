#pragma once
#include <opencv2/calib3d.hpp>

#include "../../../helpers/law_test.hpp"

namespace {

using dai::node::Align;
using dai::node::ImageAlign;
using Type = dai::ImgFrame::Type;

struct Cam {
    int w, h;
    cv::Matx33d k;
    std::vector<float> d;
    cv::Point2d pixel(const cv::Vec3d& point) const {
        std::vector<cv::Point2d> p;
        cv::projectPoints(std::vector<cv::Point3d>{cv::Point3d(point)}, cv::Vec3d(), cv::Vec3d(), k, d, p);
        return p[0];
    }
    cv::Vec3d ray(cv::Point2d pixel) const {
        std::vector<cv::Point2d> p{pixel};
        cv::undistortPoints(p, p, k, d, cv::noArray(), cv::noArray(), cv::TermCriteria(cv::TermCriteria::COUNT, 50, 0));
        return {p[0].x, p[0].y, 1};
    }
};
struct Pose {
    cv::Matx33d r = cv::Matx33d::eye();
    cv::Vec3d t;
};
Cam randomCam(Rand& r, bool distorted) {
    const int w = r.integer(48, 160), h = r.integer(48, 160);
    const double f = r.real(0.8, 1.3) * std::max(w, h);
    Cam c{w, h, {f, 0, w * r.real(0.35, 0.65), 0, f * r.real(0.9, 1.1), h * r.real(0.35, 0.65), 0, 0, 1}, {}};
    if(distorted)
        c.d = {static_cast<float>(r.real(-0.1, 0.1)),
               static_cast<float>(r.real(-0.01, 0.01)),
               static_cast<float>(r.real(-0.003, 0.003)),
               static_cast<float>(r.real(-0.003, 0.003)),
               0};
    return c;
}
Pose randomPose(Rand& r, double maxDegrees, const cv::Vec3d& t) {
    const cv::Vec3d axis{r.real(-1, 1), r.real(-1, 1), r.real(-1, 1)};
    Pose p{{}, t};
    cv::Rodrigues(axis * (r.real(0, maxDegrees) * CV_PI / 180 / cv::norm(axis)), p.r);
    return p;
}
dai::ImgTransformation transformationOf(const Cam& c, const Pose& p = {}) {
    static const Mat4 sharedFrame = {{{0.8f, -0.6f, 0, 30}, {0.6f, 0.8f, 0, -50}, {0, 0, 1, 20}, {0, 0, 0, 1}}};
    Mat4 m{};
    Mat3 k{};
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) m[i][j] = static_cast<float>(p.r(i, j)), k[i][j] = static_cast<float>(c.k(i, j));
        m[i][3] = static_cast<float>(p.t[i]);
    }
    m[3][3] = 1;
    const dai::Extrinsics extrinsics(dai::matrix::matMul(sharedFrame, m), dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    return dai::ImgTransformation(c.w, c.h, k, dai::CameraModel::Perspective, c.d, extrinsics);
}
std::shared_ptr<dai::ImgFrame> frameOf(const cv::Mat& m, Type type, const dai::ImgTransformation& transformation) {
    auto f = std::make_shared<dai::ImgFrame>();
    f->setCvFrame(m, type);
    f->setInstanceNum(static_cast<unsigned>(dai::CameraBoardSocket::CAM_B));
    f->setTransformation(transformation);
    return f;
}
void padRows(dai::ImgFrame& f, int columns) {
    const cv::Mat tight = f.getFrame(true);
    const size_t row = tight.cols * tight.elemSize();
    std::vector<uint8_t> data;
    for(int y = 0; y < tight.rows; ++y) {
        data.insert(data.end(), tight.ptr(y), tight.ptr(y) + row);
        data.insert(data.end(), columns, 255);
    }
    f.fb.stride += columns;
    f.fb.p2Offset = f.fb.p2Offset / row * f.fb.stride;
    f.fb.p3Offset = f.fb.p3Offset / row * f.fb.stride;
    f.setData(data);
}
std::shared_ptr<dai::ImgFrame> targetOf(const dai::ImgTransformation& to) {
    auto t = std::make_shared<dai::ImgFrame>();
    t->setType(Type::GRAY8);
    t->setSize(to.getSize());
    t->setSourceSize(to.getSourceSize());
    t->setTransformation(to);
    return t;
}

template <class AlignNode>
struct HostNode {
    HostPipeline p;
    std::shared_ptr<AlignNode> node = p.create<AlignNode>();
    std::shared_ptr<dai::MessageQueue> out = node->outputAligned.createOutputQueue(), passthrough = node->passthroughInput.createOutputQueue();
    explicit HostNode(dai::Interpolation interpolation = dai::Interpolation::NEAREST_NEIGHBOR, const std::function<void(AlignNode&)>& setup = {}) {
        node->setRunOnHost(true);
        node->setInterpolation(interpolation);
        node->inputConfig.setWaitForMessage(true);
        if(setup) setup(*node);
        p.start();
    }
    template <class T = dai::ImgFrame>
    std::shared_ptr<T> operator()(const std::shared_ptr<dai::Buffer>& message, const dai::ImgTransformation& to, uint16_t staticDepthPlane = 0) {
        node->inputAlignTo.send(targetOf(to));
        sendConfig(staticDepthPlane);
        return send<T>(message);
    }
    void sendConfig(uint16_t staticDepthPlane) {
        auto c = std::make_shared<std::decay_t<decltype(*node->initialConfig)>>();
        c->staticDepthPlane = staticDepthPlane;
        node->inputConfig.send(c);
    }
    template <class T = dai::ImgFrame>
    std::shared_ptr<T> send(const std::shared_ptr<dai::Buffer>& message) {
        node->input.send(message);
        auto result = out->template get<T>();
        REQUIRE(result != nullptr);
        REQUIRE(passthrough->template get<dai::Buffer>() == message);
        return result;
    }
};

}  // namespace
