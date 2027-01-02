#include "stitching_rig.hpp"

TEST_CASE("each pixel of a panorama shows what its ray hits, up to one exposure gain for each camera, and the output describes that camera") {
    const auto seed = seeds(12);
    CAPTURE(seed);
    Rand r(seed);
    const bool upsideDown = seed == 3;
    const auto model = std::array<Model, 3>{Model::Equirectangular, Model::Cylindrical, Model::Perspective}[seed % 3];
    const bool ground = seed / 3 % 2, copied = seed / 6 % 2, flat = model == Model::Perspective;
    World w = randomWorld(r, ground ? GROUND : SKY, flat ? 15 : 170, upsideDown ? 0 : flat ? 0.17 : 1.8);
    if(ground) w.range = r.real(150, 200);
    if(seed % 4 == 3) {
        for(auto& c : w.cams) c.c *= 0.002;
        w.point *= 0.002, w.range *= 0.002;
    }
    w.cams.front().k.assign(5, 0.f);
    w.cams.back().k = {1e-6f, 0, 0, 0, 0};
    if(upsideDown) {
        const M3 turn(1, 0, 0, 0, -1, 0, 0, 0, -1);
        for(auto& c : w.cams) c.rot = turn * c.rot, c.c = turn * c.c;
        w.point = turn * w.point, w.up = turn * w.up;
    }
    const auto seam = static_cast<Seam>(copied ? 0 : r.integer(1, 5));
    std::shared_ptr<dai::MessageQueue> mask, linkedMask;
    Session s(w.cams.size(), [&](Stitching& n) {
        n.setCameraModel(model);
        n.setSeamFinder(seam);
        if(ground) setPlane(n, w, dai::LengthUnit::METER, -3);
        n.setMaxRange(static_cast<float>(w.range / 100), dai::LengthUnit::METER);
        if(!copied) return;
        mask = n.outSourceMasks["input0"].createOutputQueue();
        auto sync = n.getParentPipeline().create<dai::node::Sync>();
        sync->setRunOnHost(true);
        n.outSourceMasks["input1"].link(sync->inputs["mask"]);
        linkedMask = sync->out.createOutputQueue();
    });
    const auto out = stitch(s, w);
    checkPixels(w, *out, copied, !copied, 4);
    CHECK(cutPoints(w, *out) == 0);
    if(copied) {
        cv::Mat tag;
        cv::extractChannel(out->getCvFrame(), tag, 2);
        bool timedOut = false;
        const auto linked = linkedMask->get<dai::MessageGroup>(std::chrono::seconds(20), timedOut);
        REQUIRE(linked);
        const std::array<std::shared_ptr<dai::ImgFrame>, 2> masks = {mask->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut),
                                                                     linked->get<dai::ImgFrame>("mask")};
        for(size_t i = 0; i < 2; ++i) {
            REQUIRE(masks[i]);
            CHECK(masks[i]->getSequenceNum() == 7);
            CHECK(masks[i]->transformation.isEqualTransformation(out->transformation));
            const cv::Mat inMask = masks[i]->getCvFrame() != 0;
            CHECK(cv::countNonZero(inMask != (tag == 40 * static_cast<int>(i) + 40)) == 0);
        }
    }
    const auto& t = out->transformation;
    std::vector<double> f;
    V3 down;
    for(const auto& c : w.cams) f.push_back(c.fx), down += c.rot * V3(0, 1, 0);
    std::sort(f.begin(), f.end());
    const View view(t);
    CHECK(view.fx == Catch::Approx((f[f.size() / 2] + f[(f.size() - 1) / 2]) / 2).epsilon(1e-5));
    CHECK(view.fy == view.fx);
    CHECK(view.model == model);
    CHECK(t.isValid());
    CHECK(t.getDistortionCoefficients().empty());
    CHECK(t.getSize() == std::make_pair(static_cast<size_t>(out->getWidth()), static_cast<size_t>(out->getHeight())));
    CHECK(t.getSourceSize() == t.getSize());
    if(!flat) CHECK(out->getWidth() <= std::ceil(2 * CV_PI * view.fx));
    CHECK(t.getExtrinsics().toCameraSocket == dai::CameraBoardSocket::CAM_B);
    CHECK(t.getExtrinsics().toDeviceId == "rig");
    CHECK(same(view.c, w.eye()));
    if(ground || model == Model::Cylindrical)
        CHECK(same(view.rot * V3(0, 1, 0), ground ? -w.up : cv::normalize(down)));
    else
        CHECK(cv::norm(view.rot - M3::eye()) < 1e-6);
    for(const auto& c : w.cams) {
        for(const cv::Point2f p : {cv::Point2f(0, 0), cv::Point2f(static_cast<float>(c.w - 1), 20), cv::Point2f(100, static_cast<float>(c.h - 1))}) {
            const auto got = c.transformation().remapPointTo(t, dai::Point2f(p.x, p.y, false));
            const auto want = view.pixel(view.c + c.ray(static_cast<double>(p.x), static_cast<double>(p.y)));
            CHECK(std::abs(std::remainder(static_cast<double>(got.x) - want.x, 2 * CV_PI * view.fx)) < 0.01);
            CHECK(std::abs(static_cast<double>(got.y) - want.y) < 0.01);
        }
    }
}
TEST_CASE("a panorama on the sphere shows the pole that a camera sees") {
    const World w = twoCameras(SKY, 0, 20, -100);
    Session s(2, [](Stitching&) {});
    CHECK(cutPoints(w, *stitch(s, w)) == 0);
}
TEST_CASE("a cylindrical panorama does not paint a camera that crosses the wrap behind itself") {
    const World w = twoCameras(SKY, 0, 170, 0);
    Session s(2, [](Stitching& n) {
        n.setCameraModel(Model::Cylindrical);
        n.setSeamFinder(Seam::NONE);
    });
    checkPixels(w, *stitch(s, w), true);
}
