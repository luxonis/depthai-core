#include "stitching_rig.hpp"

namespace {

std::shared_ptr<dai::ImgFrame> photo(const Cam& c, unsigned scene) {
    Rand r(scene);
    const cv::Mat colours = randomImage(r, 480, 240, CV_8UC3) / 2 + cv::Scalar(20, 20, 0);
    cv::Mat m(c.h, c.w, CV_8UC3);
    m.forEach<cv::Vec3b>([&](cv::Vec3b& v, const int* at) {
        const V3 d = cv::normalize(c.ray(at[1], at[0]));
        const double column = (std::atan2(d[0], d[2]) / CV_PI + 1) * 240, row = (std::asin(d[1]) / CV_PI + 0.5) * 240;
        v = colours.at<cv::Vec3b>(static_cast<int>(row), static_cast<int>(column));
    });
    auto f = frameOf(m, dai::ImgFrame::Type::BGR888i);
    f->transformation = c.transformation();
    return f;
}

}  // namespace

TEST_CASE("a flat ground panorama refuses a camera that sees the ground only far off its axis, a panorama on the sphere shows it") {
    const auto model = GENERATE(dai::CameraModel::Perspective, dai::CameraModel::Equirectangular);
    World w{GROUND, {}, {0, 100, 0}, {0, -1, 0}};
    for(int i : {0, 1}) w.cams.push_back({rotation({0, 0.4 * i, 0}) * rotation({-0.7, 0, 0}), {}, 50, 50, 31.5, 23.5, {}, 64, 48});
    World aside = w;
    aside.cams[1].rot = rotation({0, 88 * CV_PI / 180, 0});
    aside.cams[1].fx = aside.cams[1].fy = 400;
    Session s(2, [&](Stitching& n) {
        n.setCameraModel(model);
        setPlane(n, w);
        n.setMaxRange(static_cast<float>(w.range));
    });
    s.send(aside.frames(), 0);
    s.send(w.frames(), 1);
    CHECK(s.get()->getSequenceNum() == (model == dai::CameraModel::Perspective ? 1 : 0));
}

TEST_CASE("a group over the panorama size limit costs only itself, and the limit is inclusive for calibrated panoramas") {
    enum { CALIBRATED, WITH_PLANE, REGISTERED, CONTINUOUS };
    const int path = GENERATE(as<int>{}, CALIBRATED, WITH_PLANE, REGISTERED, CONTINUOUS);
    CAPTURE(path);
    const bool registered = path >= REGISTERED;
    Frames wide, narrow;
    for(double side : {-1, 1}) {
        const double f = 250 + 10 * side;
        wide.push_back(photo({rotation({0, 0.21 * side, 0}), {}, f, f, 119.5, 89.5, {}, 240, 180}, 1));
        narrow.push_back(photo({rotation({0, 0.08 * side, 0}), {}, f, f, 99.5, 74.5, {}, 200, 150}, 1));
    }
    const auto start = [&](int width, int height) {
        return Session(2, [&](Stitching& n) {
            n.setUseInputCalibration(!registered);
            n.setContinuous(path == CONTINUOUS);
            if(path == REGISTERED) n.setEstimationFrames(1);
            if(path == WITH_PLANE) n.setPlane({0, 100, 0}, {0, 1, 0});
            n.setMaxPanoramaSize(static_cast<uint32_t>(width), static_cast<uint32_t>(height));
        });
    };
    const auto first = [&](int width, int height) {
        Session s = start(width, height);
        s.send(wide, 0);
        s.send(narrow, 1);
        return s.get();
    };
    const auto free = first(9999, 9999);
    REQUIRE(free->getSequenceNum() == 0);
    const int w = static_cast<int>(free->getWidth()), h = static_cast<int>(free->getHeight()), step = registered ? 4 : 1;
    CHECK(first(w + step - 1, h + step - 1)->getSequenceNum() == 0);
    CHECK(first(w - step, h + step - 1)->getSequenceNum() == 1);
    CHECK(first(w + step - 1, h - step)->getSequenceNum() == 1);
    Session s = start(9999, 9999);
    s.send(wide, 0);
    CHECK(s.get()->getSequenceNum() == 0);
    if(registered) {
        if(path == REGISTERED) s.node->resetTransform();
        s.send(narrow, 1);
        const auto next = s.get();
        CHECK(next->getSequenceNum() == 1);
        CHECK(static_cast<int>(next->getWidth()) < w * 3 / 4);
        return;
    }
    s.node->setMaxPanoramaSize(static_cast<uint32_t>(w - 1), static_cast<uint32_t>(h));
    s.send(wide, 1);
    s.send(narrow, 2);
    CHECK(s.get()->getSequenceNum() == 2);
}
