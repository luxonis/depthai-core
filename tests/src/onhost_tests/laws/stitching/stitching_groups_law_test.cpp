#include <set>

#include "stitching_rig.hpp"

namespace {

using Socket = dai::CameraBoardSocket;
using Change = std::function<void(Cam&)>;

World rig(Kind kind) {
    World w{kind, {}, {0, 100, 0}, {0, -1, 0}};
    for(int i : {-1, 0, 1}) w.cams.push_back({rotation({0, 0.4 * i, 0}) * rotation({-0.7, 0, 0}), V3(20 * i, 0, 0), 50, 50, 31.5, 23.5, {}, 64, 48});
    return w;
}
Session start(const World& w, const std::function<void(Stitching&)>& setup = [](Stitching&) {}) {
    return Session(w.cams.size(), [&](Stitching& n) {
        n.setMode(w.kind == PLANE ? Stitching::Mode::PLANAR_PROJECTION : Stitching::Mode::PANORAMA);
        if(w.kind != SKY) setPlane(n, w);
        n.setMaxRange(static_cast<float>(w.range));
        n.setSeamFinder(Stitching::SeamFinder::VORONOI);
        n.outSourceMasks["input0"];
        setup(n);
    });
}
enum Which { LAST, FIRST, ALL };
Frames group(World w, const Change& change = {}, Which which = LAST) {
    Frames frames;
    for(auto& c : w.cams) {
        if(change && (which == ALL || &c == &(which == FIRST ? w.cams.front() : w.cams.back()))) change(c);
        frames.push_back(frameOf(cv::Mat(c.h, c.w ? c.w : 64, CV_8UC3, cv::Scalar(50, 100, 150)), dai::ImgFrame::Type::BGR888i));
        frames.back()->transformation = c.transformation();
    }
    return frames;
}

struct Row {
    std::string name;
    std::set<Kind> kinds;
    Change change;
    Which which = LAST;
};
void checkBadGroup(const Row& row) {
    for(const auto kind : row.kinds) {
        INFO(row.name << ", kind " << kind);
        const World w = rig(kind);
        Session s = start(w);
        for(int n : {1, 3}) {
            s.send(group(w, row.change, row.which), n - 1);
            s.send(group(w), n);
            CHECK(s.get()->getSequenceNum() == n);
        }
    }
}

}  // namespace

TEST_CASE("a group with bad metadata makes no picture and does not disturb the next group") {
    const std::vector<Row> table = {
        {"other socket", {SKY, PLANE, GROUND}, [](Cam& c) { c.socket = Socket::CAM_C; }},
        {"other device", {SKY, GROUND}, [](Cam& c) { c.device = "other"; }},
        {"no socket", {SKY, PLANE, GROUND}, [](Cam& c) { c.socket = Socket::AUTO; }, ALL},
        {"no device", {SKY, GROUND}, [](Cam& c) { c.device = ""; }, ALL},
        {"not a rotation", {SKY, GROUND}, [](Cam& c) { c.rot *= 2; }},
        {"no transformation", {SKY, PLANE, GROUND}, [](Cam& c) { c.w = 0; }},
        {"distortion", {SKY, GROUND}, [](Cam& c) { c.k = {0.1f, 0, 0, 0, 0}; }},
        {"negative focal length", {SKY, GROUND}, [](Cam& c) { c.fy = -50; }},
        {"on the plane", {PLANE, GROUND}, [](Cam& c) { c.c[1] = 100; }},
        {"below the plane", {PLANE, GROUND}, [](Cam& c) { c.c[1] = 130, c.rot = rotation({0.7, 0, 0}); }},
        {"behind the wall", {GROUND}, [](Cam& c) { c.c[2] = 700; }},
        {"on the wall", {GROUND}, [](Cam& c) { c.c = V3(-10, 0, 600); }},
    };
    for(const auto& row : table) checkBadGroup(row);
}
TEST_CASE("a change of the calibration costs one group, and none after resetTransform()") {
    const std::vector<Row> table = {
        {"rotation", {SKY, PLANE, GROUND}, [](Cam& c) { c.rot = c.rot * rotation({0, 0.02, 0}); }, FIRST},
        {"focal length", {SKY, PLANE, GROUND}, [](Cam& c) { c.fx += 1; }},
        {"position", {PLANE, GROUND}, [](Cam& c) { c.c[0] += 0.05; }, FIRST},
        {"origin", {PLANE}, [](Cam& c) { c.socket = Socket::CAM_C; }, ALL},
        {"size", {SKY, PLANE, GROUND}, [](Cam& c) { c.w -= 8; }},
        {"distortion", {PLANE}, [](Cam& c) { c.k = {0.05f, 0, 0, 0, 0}; }},
    };
    for(const auto& row : table)
        for(const auto kind : row.kinds) {
            INFO(row.name << ", kind " << kind);
            const World w = rig(kind);
            Session s = start(w);
            const auto old = group(w), changed = group(w, row.change, row.which);
            s.send(old, 0);
            const auto first = s.get();
            s.send(changed, 1);
            s.send(changed, 2);
            const auto second = s.get();
            CHECK(second->getSequenceNum() == 2);
            s.node->resetTransform();
            s.send(old, 3);
            const auto third = s.get();
            CHECK(third->getSequenceNum() == 3);
            CHECK(third->transformation.isEqualTransformation(first->transformation));
            CHECK(maxAbs(third->getCvFrame(), first->getCvFrame()) == 0);
            s.send(old, 4);
            const auto fourth = s.get();
            CHECK(fourth->getSequenceNum() == 4);
            CHECK(fourth->transformation.isEqualTransformation(first->transformation));
        }
}
TEST_CASE("without a plane the positions of the cameras have no effect on the picture") {
    const World w = rig(SKY);
    Session s = start(w);
    const auto frames = w.frames();
    auto shifted = frames;
    for(size_t i = 0; i < shifted.size(); ++i) {
        Cam c = w.cams[i];
        c.c += V3(5, 6, 7);
        shifted[i] = std::make_shared<dai::ImgFrame>(*frames[i]);
        shifted[i]->transformation = c.transformation();
    }
    s.send(frames, 0);
    s.send(shifted, 1);
    const cv::Mat m = s.get()->getCvFrame();
    const auto moved = s.get();
    CHECK(moved->getSequenceNum() == 1);
    CHECK(maxAbs(moved->getCvFrame(), m) == 0);
}
TEST_CASE("a setting that changes while the node runs holds from the next group, as if it was there from the start") {
    using S = Stitching;
    Stitching::VirtualCamera view;
    view.pose = {{{1, 0, 0, 0}, {0, 0, 1, 0}, {0, -1, 0, 0}, {0, 0, 0, 1}}};
    view.intrinsics = {{{20, 0, 40}, {0, 20, 60}, {0, 0, 1}}};
    view.width = 80, view.height = 70;
    const std::vector<std::tuple<std::string, Kind, std::function<void(S&)>>> table = {
        {"view", PLANE, [&](S& n) { n.setView(view); }},
        {"maximum size", PLANE, [](S& n) { n.setMaxViewSize(40, 40); }},
        {"plane", PLANE, [](S& n) { n.setPlane({0, 130, 0}, {0, 1, 0}); }},
        {"range", PLANE, [](S& n) { n.setMaxRange(150); }},
        {"incidence", PLANE, [](S& n) { n.setMinIncidenceAngle(40); }},
        {"seam", PLANE, [](S& n) { n.setSeamFinder(S::SeamFinder::NONE); }},
        {"mode", PLANE, [](S& n) { n.setMode(S::Mode::PANORAMA); }},
        {"model", SKY, [](S& n) { n.setCameraModel(dai::CameraModel::Cylindrical); }},
    };
    const auto same = [](dai::ImgFrame& a, dai::ImgFrame& b) {
        return a.transformation.isEqualTransformation(b.transformation) && maxAbs(a.getCvFrame(), b.getCvFrame()) == 0;
    };
    for(const auto& row : table) {
        const auto& change = std::get<2>(row);
        INFO(std::get<0>(row));
        const World w = rig(std::get<1>(row));
        const auto frames = w.frames();
        Session s = start(w), fresh = start(w, change);
        s.send(frames, 0);
        fresh.send(frames, 0);
        const auto before = s.get(), want = fresh.get();
        CHECK(!same(*before, *want));
        change(*s.node);
        s.send(frames, 1);
        CHECK(same(*s.get(), *want));
        if(std::get<0>(row) != "view") continue;
        s.node->setViewAuto();
        s.send(frames, 2);
        CHECK(same(*s.get(), *before));
    }
}
