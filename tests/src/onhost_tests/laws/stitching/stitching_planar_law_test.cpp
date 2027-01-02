#include "stitching_rig.hpp"

namespace {

std::shared_ptr<dai::ImgFrame> project(const World& w, const std::function<void(Stitching&)>& setup = [](Stitching&) {}) {
    Session s(w.cams.size(), [&](Stitching& n) {
        n.setMode(Stitching::Mode::PLANAR_PROJECTION);
        setPlane(n, w);
        n.setMaxRange(static_cast<float>(w.range));
        n.setMinIncidenceAngle(static_cast<float>(w.incidence));
        setup(n);
    });
    return stitch(s, w);
}

}  // namespace

TEST_CASE("each pixel of a planar projection shows the point of the plane that its ray hits") {
    const auto seed = seeds(8);
    CAPTURE(seed);
    Rand r(seed);
    World w = randomWorld(r, PLANE, 40, 1.8);
    w.incidence = r.real(10, 20), w.range = r.real(200, 300);
    if(seed % 2)
        for(auto& c : w.cams) {
            const auto k1 = static_cast<float>(r.real(-0.1, 0.1)), p1 = static_cast<float>(r.real(-0.003, 0.003));
            c.k = {k1, 0.02f, p1, 0.002f, 0.f};
            c.pad = r.integer(0, 1) * 12;
        }
    const bool given = seed / 2 % 2;
    const V3 z = cv::normalize(-w.up + 0.3 * randomPoint(r, V3::all(1))), x = cv::normalize(z.cross(V3(0.1, 0.9, 0.3))), y = z.cross(x);
    const V3 c = (w.eye() + 150 * w.up) / 100;
    Stitching::VirtualCamera v;
    v.pose = {{{0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 1}}};
    for(int i = 0; i < 3; ++i) {
        const std::array<double, 4> row{x[i], y[i], z[i], c[i]};
        for(size_t j = 0; j < 4; ++j) v.pose[static_cast<size_t>(i)][j] = static_cast<float>(row[j]);
    }
    v.unit = dai::LengthUnit::METER;
    v.intrinsics = {{{133, 0, 119}, {0, 147, 112}, {0, 0, 1}}};
    v.width = 245, v.height = 217;
    const auto seam = std::array<Seam, 4>{Seam::NONE, Seam::VORONOI, Seam::GRAPHCUT_COLOR, Seam::DP_COLOR}[static_cast<size_t>(r.integer(0, 3))];
    const auto out = project(w, [&](Stitching& n) {
        n.setSeamFinder(seam);
        setPlane(n, w, dai::LengthUnit::MILLIMETER, seed % 3 ? 7 : -0.1);
        if(given) n.setView(v);
        n.setMaxViewSize(210, 175);
    });
    checkPixels(w, *out, false);
    const auto& t = out->transformation;
    CHECK(t.getSize() == std::make_pair(static_cast<size_t>(out->getWidth()), static_cast<size_t>(out->getHeight())));
    CHECK(t.getExtrinsics().toCameraSocket == dai::CameraBoardSocket::CAM_B);
    if(given) {
        CHECK(t.getSize() == std::make_pair(static_cast<size_t>(245), static_cast<size_t>(217)));
        CHECK(t.getIntrinsicMatrix() == v.intrinsics);
        const auto pose = t.getExtrinsics().getTransformationMatrix(false, dai::LengthUnit::METER);
        double poseError = 0;
        for(size_t i = 0; i < 16; ++i) poseError = largest({poseError, std::abs(static_cast<double>(pose[i / 4][i % 4] - v.pose[i / 4][i % 4]))});
        CHECK(poseError < 1e-6);
    } else {
        CHECK((out->getWidth() <= 210 && out->getHeight() <= 175));
        CHECK((out->getWidth() == 210 || out->getHeight() == 175));
        CHECK(same(View(t).rot * V3(0, 0, 1), -w.up));
    }
}

TEST_CASE("the automatic view is the smallest rectangle that holds the corners of all inputs") {
    const auto seed = seeds(4);
    Rand r(seed);
    World w{PLANE, {}, {0, 100, 0}, {0, -1, 0}, 5000, 1};
    for(int i = 0; i < 2; ++i) {
        const M3 yaw = rotationOf(r, -3, 3, 1), pitch = rotationOf(r, -80 * CV_PI / 180, -60 * CV_PI / 180, 0), roll = rotationOf(r, -0.1, 0.1, 2);
        w.cams.push_back({yaw * pitch * roll, randomPoint(r, {30, 0, 30}), 250, 250, 159.5, 119.5, {}, 320, 240});
    }
    const double scale = seed % 2 ? 1 : 0.008;
    for(auto& c : w.cams) c.c *= scale;
    w.point *= scale;
    const View view(project(w)->transformation);
    cv::Point2d low(1e9, 1e9), high(-1e9, -1e9);
    for(const auto& c : w.cams)
        for(const cv::Point2d p : {cv::Point2d(0, 0), cv::Point2d(319, 0), cv::Point2d(0, 239), cv::Point2d(319, 239)}) {
            const auto q = view.pixel(*w.hit(c.c, c.ray(p.x, p.y)));
            low = {std::min(low.x, q.x), std::min(low.y, q.y)}, high = {std::max(high.x, q.x), std::max(high.y, q.y)};
        }
    CHECK_THAT(low.x, WithinAbs(-0.5, 0.01));
    CHECK_THAT(high.x, WithinAbs(2 * view.cx + 0.5, 0.01));
    CHECK_THAT(low.y + high.y, WithinAbs(2 * view.cy, 0.02));
    CHECK_THAT(high.y - low.y, WithinAbs(2 * view.cy + 1, 0.5 * std::max(1., (2 * view.cy + 1) / (2 * view.cx + 1)) + 0.02));
}
TEST_CASE("a view that is one of the cameras gives the picture of this camera, up to the range limit") {
    World w{PLANE, {}, {0, 128, 0}, {0, -1, 0}, 160, 5};
    for(int x : {0, 1000}) w.cams.push_back({M3(1, 0, 0, 0, 0, 1, 0, -1, 0), V3(x, 0, 0), 128, 128, 96, 80, {}, 193, 161});
    Stitching::VirtualCamera v;
    v.pose = w.cams[0].transformation().getExtrinsics().getTransformationMatrix();
    v.intrinsics = {{{128, 0, 101}, {0, 128, 85}, {0, 0, 1}}};
    v.width = 203, v.height = 171;
    cv::Mat want;
    cv::copyMakeBorder(w.frames()[0]->getCvFrame(), want, 5, 5, 5, 5, cv::BORDER_CONSTANT);
    want.forEach<cv::Vec3b>([](cv::Vec3b& pixel, const int* at) {
        if((at[1] - 101) * (at[1] - 101) + (at[0] - 85) * (at[0] - 85) > 96 * 96) pixel = {};
    });
    CHECK(maxAbs(project(w, [&](Stitching& n) { n.setView(v); })->getCvFrame(), want) == 0);
}
TEST_CASE("the footprints touch all four sides of the automatic view") {
    World w = twoCameras(PLANE, -15, 15, -30);
    w.range = 5000, w.incidence = 25;
    cv::Mat grey;
    cv::cvtColor(project(w)->getCvFrame(), grey, cv::COLOR_BGR2GRAY);
    const cv::Rect used = cv::boundingRect(grey);
    CHECK(used.width >= grey.cols * 62 / 64);
    CHECK(used.height >= grey.rows * 62 / 64);
    for(const double limit : {25.5, 27., 29.}) {
        w = twoCameras(PLANE, 0, 0, -55);
        w.range = 5000, w.incidence = limit;
        const View view(project(w)->transformation);
        const double height = 2 * view.cy + 1, width = 2 * view.cx + 1;
        CHECK_THAT(view.pixel(*w.hit({}, w.cams[0].ray(159.5, 0))).y, WithinAbs(-0.5, 0.25 * std::max(1., height / width) + 0.01));
    }
}
