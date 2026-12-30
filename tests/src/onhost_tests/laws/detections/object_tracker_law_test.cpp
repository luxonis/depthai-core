#include <bitset>
#include <map>
#include <set>

#include "view.hpp"
using Status = dai::Tracklet::TrackingStatus;
using Policy = dai::TrackerIdAssignmentPolicy;

struct Tracker {  // The host node. Each picture has its own detections and perhaps a list of IDs to remove
    HostPipeline p;
    std::shared_ptr<dai::node::ObjectTracker> node = p.create<dai::node::ObjectTracker>();
    std::shared_ptr<dai::InputQueue> frames, detections;
    std::shared_ptr<dai::MessageQueue> out, outFrames, outDetections, outDetectionFrames;
    int64_t n = 0, time = 0, step = 33;  // ms
    void start() {
        node->setRunOnHost(true);
        node->setLogLevel(dai::LogLevel::CRITICAL);
        frames = node->inputTrackerFrame.createInputQueue();
        detections = node->inputDetections.createInputQueue();
        out = node->out.createOutputQueue();
        outFrames = node->passthroughTrackerFrame.createOutputQueue();
        outDetections = node->passthroughDetections.createOutputQueue();
        outDetectionFrames = node->passthroughDetectionFrame.createOutputQueue();
        p.start();
    }
    // detectionFrame: only for detections without a transformation
    std::vector<dai::Tracklet> operator()(const View& view,
                                          const std::shared_ptr<dai::Buffer>& message,
                                          const std::vector<int>& remove = {},
                                          const std::shared_ptr<dai::ImgFrame>& detectionFrame = nullptr) {
        if(!remove.empty()) {
            auto config = std::make_shared<dai::ObjectTrackerConfig>();
            config->forceRemoveID(remove[0]);
            for(size_t i = 1; i < remove.size(); ++i) config->trackletIdsToRemove.push_back(remove[i]);
            node->inputConfig.send(config);
        }
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setSize(view.w, view.h);
        frame->transformation = view.t;
        frame->setSequenceNum(++n);
        frame->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::milliseconds(time += step)));
        message->setSequenceNum(1000 + n);
        if(detectionFrame) node->inputDetectionFrame.send(detectionFrame);
        detections->send(message);
        frames->send(frame);
        bool timedOut = false;
        const auto result = out->get<dai::Tracklets>(std::chrono::seconds(10), timedOut);
        REQUIRE(result != nullptr);
        CHECK(outFrames->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut) == frame);
        if(std::dynamic_pointer_cast<dai::ImgDetections>(message) || std::dynamic_pointer_cast<dai::SpatialImgDetections>(message))
            CHECK(outDetections->get<dai::Buffer>(std::chrono::seconds(10), timedOut) == message);
        if(detectionFrame) CHECK(outDetectionFrames->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut) == detectionFrame);
        CHECK(result->getSequenceNum() == n);
        CHECK(result->transformation->isAlignedTo(view.t));
        return result->tracklets;
    }
};

TEST_CASE("a new track has the outer rectangle of its detection, moved into the picture of the tracker and cut at its border") {
    Rand r(seeds(60));
    const bool spatial = r.integer(0, 1);
    View from(r.integer(300, 900), r.integer(200, 700)), to = from;
    if(r.integer(0, 1)) from.turn(r.real(-180, 180));
    if(r.integer(0, 1)) from.scale(0.7, 0.7);
    if(r.integer(0, 1)) to.crop(r.integer(0, 100), r.integer(0, 50), r.integer(150, 300), r.integer(100, 200));
    if(r.integer(0, 1)) to.turn(r.real(-180, 180));
    const Mat map = to.m * from.m.inv();
    auto flat = std::make_shared<dai::ImgDetections>();
    auto deep = std::make_shared<dai::SpatialImgDetections>();
    std::shared_ptr<dai::ImgFrame> detectionFrame;
    if(r.integer(0, 1)) {
        flat->transformation = deep->transformation = from.t;
    } else {
        detectionFrame = std::make_shared<dai::ImgFrame>();
        detectionFrame->transformation = from.t;
    }
    std::map<int, Outer> expected;
    for(int i = 0; i < 8; ++i) {
        const bool normalized = r.integer(0, 1);
        const double most = r.integer(0, 3) ? 100 : 1, w = r.real(0.5, most), h = r.real(0.5, most), angle = r.integer(0, 1) ? r.real(-180, 180) : 0;
        const double cx = r.real(-0.1, 1.1) * from.w, cy = r.real(-0.1, 1.1) * from.h, sx = normalized ? 1 / from.w : 1, sy = normalized ? 1 / from.h : 1;
        const Outer a = outer(Mat::eye(), cx, cy, w, h, angle), b = outer(map, (a.x0 + a.x1) / 2, (a.y0 + a.y1) / 2, a.x1 - a.x0, a.y1 - a.y0, 0);
        const Outer cut{std::max(b.x0, 0.), std::max(b.y0, 0.), std::min(b.x1, to.w), std::min(b.y1, to.h)};
        // Drawn again: an edge on the border up to the rounding of float32, and a rectangle in the first pixel (its unit is not defined)
        if(std::abs(cut.x1 - cut.x0) < 0.01 || std::abs(cut.y1 - cut.y0) < 0.01 || (cut.x1 < 1.01 && cut.y1 < 1.01)) {
            --i;
            continue;
        }
        dai::ImgDetection d({dai::Point2f(cx * sx, cy * sy, normalized), dai::Size2f(w * sx, h * sy, normalized), static_cast<float>(angle)},
                            "name",
                            std::array{0.9f, 0.9f, 0.5f, 0.3f}[r.integer(0, 3)],
                            i);
        d.setBoundingBox(*d.boundingBox, from.w, from.h);
        flat->detections.push_back(d);
        deep->detections.emplace_back(*d.boundingBox, dai::Point3f(i, 2, 3), "name", d.confidence, i);
        deep->detections.back().setBoundingBox(*d.boundingBox, from.w, from.h);
        if(cut.x1 > cut.x0 && cut.y1 > cut.y0 && d.confidence >= 0.5 && i != 7) expected[i] = cut;
    }
    Tracker track;
    track.node->setTrackerThreshold(0.5f);
    track.node->setDetectionLabelsToTrack({0, 1, 2, 3, 4, 5, 6});
    track.node->setMaxObjectsToTrack(100);
    track.start();
    const auto tracks = track(to, spatial ? std::shared_ptr<dai::Buffer>(deep) : flat, {}, detectionFrame);
    CHECK(tracks.size() == expected.size());
    for(const auto& t : tracks) {
        REQUIRE(expected.count(t.label));
        const auto& e = expected[t.label];
        CAPTURE(t.label, spatial, e.x0, e.y0, e.x1, e.y1);
        CHECK((t.status == Status::NEW && t.age == 1 && t.roi.isNormalized()));
        const std::array error{t.roi.x * to.w - e.x0, t.roi.y * to.h - e.y0, (t.roi.x + t.roi.width) * to.w - e.x1, (t.roi.y + t.roi.height) * to.h - e.y1};
        for(double d : error) CHECK(std::abs(d) < 0.02);  // float32 at 900 px after 6 matrices and the division by the size
        CHECK(dai::utility::serialize(t.srcImgDetection)
              == dai::utility::serialize(spatial ? deep->detections[t.label].getImgDetection() : flat->detections[t.label]));
        CHECK(dist(t.spatialCoordinates, spatial ? dai::Point3f(t.label, 2, 3) : dai::Point3f()) == 0);
        expected.erase(t.label);  // One track for each detection
    }
}

struct Object {  // The truth: one object in its own lane, and the track that it must have
    float x, speed;
    int born, gone, blindFrom, blindTo;
    int id = -1, age = 0, lost = 0;
    Status status = Status::REMOVED;
    bool seen(int n) const {
        return n >= born && n < gone && !(n >= blindFrom && n < blindTo);
    }
};
static dai::ImgDetection detection(int i, float x, int label) {
    dai::ImgDetection d(dai::RotatedRect(dai::Rect(x, 90.f * i + 10, 60, 40, false)), 0.9f, label);
    d.labelName = std::to_string(i);  // The name is the identity
    return d;
}
TEST_CASE("each object keeps one ID from its birth to its end, and the status follows from the frames in which it was seen") {
    Rand r(seeds(16));
    const auto policy = r.integer(0, 1) ? Policy::UNIQUE_ID : Policy::SMALLEST_ID;
    const int birth = r.integer(1, 4), life = r.integer(0, 1) * r.integer(5, 12);
    const View view(900, 700);
    Tracker track;
    track.node->setTrackerIdAssignmentPolicy(policy);
    track.node->setTrackletBirthThreshold(birth);
    track.node->setTrackletMaxLifespan(life);
    track.start();
    std::vector<Object> objects(r.integer(1, 7));
    for(auto& o : objects) {
        o.x = r.real(200, 600), o.speed = r.real(-2, 2), o.born = &o == &objects[0] ? 0 : r.integer(0, 25), o.gone = o.born + r.integer(1, 60);
        o.blindFrom = r.integer(o.born + 1, o.gone), o.blindTo = o.blindFrom + r.integer(0, life);
    }
    std::set<int> used;
    int reused = 0;
    for(int n = 0; n < 80; ++n) {
        CAPTURE(n, policy, birth, life);
        std::vector<int> remove;
        for(auto& o : objects) {
            const bool gone = o.status == Status::REMOVED, wish = r.integer(0, gone ? 1 : 60) == 0;
            if(o.id >= 0 && wish) remove.push_back(o.id), o.status = Status::REMOVED;
            if(gone || wish) o.id = -1;
        }
        if(r.integer(0, 9) == 0 && n > 0) remove.push_back(777);  // Unknown
        std::set<int> living;
        for(const auto& o : objects) living.insert(o.id);
        auto message = std::make_shared<dai::ImgDetections>();
        message->transformation = view.t;
        std::vector<int> born;
        for(int i = 0; i < static_cast<int>(objects.size()); ++i) {
            auto& o = objects[i];
            if(o.seen(n)) {
                // With one class for each object, the ID of a removed track of a different class is free one frame later: one class for this policy
                message->detections.push_back(detection(i, o.x + o.speed * n, policy == Policy::UNIQUE_ID ? i : 0));
                o.lost = 0;
                if(o.id < 0) {
                    born.push_back(i), o.age = 1, o.status = Status::NEW;
                } else if(++o.age >= birth || o.status == Status::LOST) {
                    o.status = Status::TRACKED;
                }
            } else if(o.id >= 0) {
                o.status = o.status == Status::NEW || ++o.lost > life ? Status::REMOVED : Status::LOST;
            }
        }
        std::shuffle(message->detections.begin(), message->detections.end(), r.g);
        const auto tracks = track(view, message, remove);
        std::set<int> ids, newIds, freeIds;
        size_t expected = born.size();
        for(const auto& o : objects) expected += o.id >= 0;
        REQUIRE(tracks.size() == expected);
        for(const auto& t : tracks) {
            auto& o = objects.at(std::stoi(t.srcImgDetection.labelName));
            CAPTURE(t.id, t.srcImgDetection.labelName);
            CHECK(ids.insert(t.id).second);
            if(o.id < 0) o.id = t.id, newIds.insert(t.id);
            REQUIRE(t.id == o.id);
            REQUIRE(t.status == o.status);
        }
        REQUIRE(newIds.size() == born.size());
        for(int id = 0; freeIds.size() < born.size(); ++id)
            if(policy == Policy::SMALLEST_ID ? !living.count(id) : !used.count(id)) freeIds.insert(id);
        CHECK(newIds == freeIds);
        for(int id : newIds) reused += !used.insert(id).second;
    }
    if(policy == Policy::UNIQUE_ID) CHECK(reused == 0);
}

static std::shared_ptr<dai::ImgDetections> row(const View& view, int count) {
    auto m = std::make_shared<dai::ImgDetections>();
    m->transformation = view.t;
    for(int i = 0; i < count; ++i) m->detections.push_back(detection(i, 100, 0));
    return m;
}
TEST_CASE("an object that changes its class keeps its ID, unless the tracker works for each class alone") {
    const bool perClass = GENERATE(false, true);
    const View view(900, 700);
    Tracker track;
    track.node->setTrackingPerClass(perClass);
    track.start();
    std::vector<int> ids;
    for(int label : {3, 3, 5, 5}) {
        auto message = std::make_shared<dai::ImgDetections>();
        message->transformation = view.t;
        message->detections = {detection(0, 300, label)};
        auto tracks = track(view, message);  // A lost track stays in the list with its last detection
        const auto lost = [](const auto& t) { return t.status != Status::NEW && t.status != Status::TRACKED; };
        tracks.erase(std::remove_if(tracks.begin(), tracks.end(), lost), tracks.end());
        REQUIRE(tracks.size() == 1);
        CHECK(tracks[0].srcImgDetection.label == message->detections[0].label);
        ids.push_back(tracks[0].id);
    }
    CHECK((ids[0] == ids[1] && ids[2] == ids[3] && (ids[1] == ids[2]) == !perClass));
}
TEST_CASE("the tracker follows at most the permitted number of objects, also after a removal") {
    const View view(900, 700);
    Tracker track;
    track.node->setMaxObjectsToTrack(3);
    track.start();
    int id = track(view, row(view, 5)).at(1).id;
    for(int n = 0; n < 10; ++n) {
        const auto tracks = track(view, row(view, 5), n % 3 ? std::vector<int>{} : std::vector<int>{id, id});  // Two times is one removal
        CHECK(tracks.size() == 3);
        id = tracks.at(1).id;
    }
}
static std::shared_ptr<dai::SpatialImgDetections> spatialRow(const View& view, const std::vector<std::pair<float, dai::Point3f>>& objects) {
    auto m = std::make_shared<dai::SpatialImgDetections>();
    m->transformation = view.t;
    for(const auto& [x, point] : objects) m->detections.emplace_back(dai::RotatedRect(dai::Rect(x, 100, 60, 40, false)), point, 0.9f, 0);
    return m;
}
TEST_CASE("an overlap and a distance that are exactly the limit continue the track") {
    const View view(900, 700);
    Tracker track;
    track.node->setSpatialAssociation(true);
    track.node->setSpatialDistanceThreshold(1);
    track.node->setSpatialDepthAwareScale(0);
    track.node->setOcclusionRatioThreshold(0.5f);
    track.start();
    const auto see = [&](const dai::Rect& box, dai::Point3f point) {
        auto m = std::make_shared<dai::SpatialImgDetections>();
        m->transformation = view.t;
        m->detections.emplace_back(dai::RotatedRect(box), point, 0.9f, 0);
        return track(view, m);
    };
    see(dai::Rect(256, 256, 128, 128, false), {0, 0, 2000});
    CHECK(see(dai::Rect(256, 256, 64, 128, false), {600, 800, 2000}).size() == 1);
}
TEST_CASE("detections of a picture without a camera model stop the tracker") {
    const View view(900, 700);
    Tracker track;
    track.start();
    auto message = row(view, 1);
    message->transformation = dai::ImgTransformation();
    track.node->setLogLevel(dai::LogLevel::ERR);
    CHECK_THAT(errorOf([&] { track(view, message); }), Catch::Matchers::ContainsSubstring("ImgTransformation"));
}
TEST_CASE("two objects that change places keep their ID with the depth, and exchange it without the depth") {
    // The boxes overlap by a third (IoU 0.33, the limit is 0.2). The objects are 6 or 7 m apart, the gate is 1.5 * (1 + 0.35 * 5) = 4.1 m
    const View view(900, 700);
    const bool useDepth = GENERATE(false, true);
    // side = 0: the objects stand still. Else they go right side by side and turn back together: the overlap with the predicted boxes is 0.18, only the
    // last boxes are near. The overlaps with them are equal up to 0.017 (1 px) or 0.07 (4 px); up to 0.02 the depth decides, above it the overlap
    const int side = GENERATE(0, 1, 4);
    Tracker track;
    track.node->setSpatialAssociation(useDepth);
    track.node->setTrackletBirthThreshold(10);
    track.start();
    const auto [one, two] = GENERATE(std::pair(dai::Point3f(3500, 0, 5000), dai::Point3f(-3500, 0, 5000)),
                                     std::pair(dai::Point3f(0, 3500, 5000), dai::Point3f(0, -3500, 5000)),
                                     std::pair(dai::Point3f(0, 0, 2000), dai::Point3f(0, 0, 8000)));
    const auto isOne = [a = one, b = two](const dai::Tracklet& t) { return dist(t.spatialCoordinates, a) < dist(t.spatialCoordinates, b); };
    std::map<bool, int> first;
    const auto at = [&, a = one, b = two](float x0, float x1, float closer = 0) {
        return track(view, spatialRow(view, {{x0, {a.x, a.y, a.z - closer}}, {x1, {b.x, b.y, b.z - closer}}}));
    };
    if(side) track(view, spatialRow(view, {{66, one}})), track(view, spatialRow(view, {{83, one}}));  // The first object has a speed when the second one comes
    for(int n = 0; n < 5; ++n)
        for(const auto& t : side ? at(100 + 17 * n, 100 + 17 * n + side) : at(100, 130))
            if(!first.emplace(isOne(t), t.id).second) CHECK(first[isOne(t)] == t.id);
    REQUIRE(first.size() == 2);
    const auto tracks = side ? at(143, 143 + side, 300) : at(130, 100, 300);
    REQUIRE(tracks.size() == 2);
    for(const auto& t : tracks) {
        CHECK((t.id == first[isOne(t)]) == (useDepth && side != 4));
        CHECK(t.status == Status::NEW);
    }
}
TEST_CASE("the velocity of a track is the velocity of its object in m/s, and is less noisy than the difference of two positions") {
    Rand r(seeds(20));
    const View view(900, 700);
    const cv::Vec3d velocity(r.real(-2, 2), r.real(-2, 2), r.real(-0.5, 2));
    const double noise = r.integer(0, 1) * 30;  // mm
    const int first = r.integer(0, 5), step = r.integer(25, 40);
    Tracker track;
    track.time = 1000000;
    track.start();
    cv::Vec3d before, error, filtered, raw;
    for(int n = 0; n < 100; ++n) {
        track.step = step * r.integer(1, 2);
        const bool hidden = n < first || (n > first && r.integer(0, 9) == 0);  // A detection without a depth
        const double ms = track.time + track.step - 1000000;                   // 1 m/s = 1 mm/ms
        const cv::Vec3d at = cv::Vec3d(0, 0, 5000) + velocity * ms + cv::Vec3d(r.real(-noise, noise), r.real(-noise, noise), r.real(-noise, noise));
        const auto t = track(view, spatialRow(view, {{100, hidden ? dai::Point3f() : dai::Point3f(at[0], at[1], at[2])}})).at(0);
        REQUIRE((t.velocity.has_value() == (n >= first) && t.speed.has_value() == (n >= first)));
        if(n >= 60) {
            error = cv::Vec3d(t.velocity->x, t.velocity->y, t.velocity->z) - velocity;
            const cv::Vec3d rawError = (at - before) / static_cast<double>(track.step) - velocity;
            filtered += error.mul(error), raw += rawError.mul(rawError);
            CHECK_THAT(*t.speed, WithinAbs(cv::norm(error + velocity), 1e-5));  // 30 rounding steps of float32 at 3 m/s
        }
        before = at;
    }
    // The filter starts at 0 and swings around the velocity for about 2 s. After 100 frames of 25 ms or more, the swing is over
    if(noise == 0) CHECK(cv::norm(error) < 0.01);
    for(int axis = 0; axis < 3 && noise > 0; ++axis) CHECK(filtered[axis] < raw[axis] / 4);  // Half of the error. Without a filter: the full error
}

static std::vector<int> bestPairs(const cv::Mat1d& score) {  // For each row its column or -1: the largest sum of (score + 0.01) of all possibilities
    std::vector<int> result(score.rows, -1);
    if(score.cols > score.rows) {  // Faster: the time is 2 ^ columns
        const auto rows = bestPairs(score.t());
        for(int c = 0; c < score.cols; ++c)
            if(rows[c] >= 0) result[rows[c]] = c;
        return result;
    }
    const int all = 1 << score.cols;
    std::vector<std::vector<double>> sum(score.rows + 1, std::vector<double>(all, 0));
    for(int r = score.rows - 1; r >= 0; --r)
        for(int used = 0; used < all; ++used) {
            if(static_cast<int>(std::bitset<32>(used).count()) > r) continue;
            sum[r][used] = sum[r + 1][used];
            for(int c = 0; c < score.cols; ++c)
                if(!(used >> c & 1)) sum[r][used] = std::max(sum[r][used], score(r, c) + 0.01 + sum[r + 1][used | 1 << c]);
        }
    for(int r = 0, used = 0; r < score.rows; ++r)
        for(int c = 0; c < score.cols && result[r] < 0 && sum[r][used] != sum[r + 1][used]; ++c)
            if(!(used >> c & 1) && sum[r][used] == score(r, c) + 0.01 + sum[r + 1][used | 1 << c]) result[r] = c, used |= 1 << c;
    return result;
}
TEST_CASE("with the depth alone, the tracker takes the pairs with the smallest sum of distances") {
    Rand r(1);
    const View view(900, 700);
    const int gate = GENERATE(20000, 2000);  // mm
    Tracker track;
    track.node->setSpatialAssociation(true);
    track.node->setSpatialAssociationWeight(1);
    track.node->setSpatialDistanceThreshold(gate / 1000.f);
    track.node->setSpatialDepthAwareScale(0);
    track.start();
    int compared = 0;
    for(int n = 0; n < 300 || (n < 5000 && compared <= 120); ++n) {
        const float mm = std::array{1000, 1}[n % 2];  // 1000: many distances are equal
        const auto place = [&] { return mm * r.integer(-2000 / mm, 2000 / mm); };
        const auto objects = [&] {
            std::vector<std::pair<float, dai::Point3f>> v(r.integer(1, 9));
            for(auto& [x, p] : v) x = 100, p = dai::Point3f(place(), place(), 5000 + place());
            return v;
        };
        const auto from = objects(), to = objects();
        cv::Mat1d score(from.size(), to.size());
        for(int i = 0; i < score.rows; ++i)
            for(int j = 0; j < score.cols; ++j) {
                const double d = dist(from[i].second, to[j].second);
                score(i, j) = d > gate ? -1e6 : 1 - d / gate;
            }
        const auto best = bestPairs(score);
        if(bestPairs(score + 0.05) != best) continue;  // One pair more or a smaller sum: no document says what is better
        double expected = 0, sum = 0;
        for(int i = 0; i < score.rows; ++i)
            if(best[i] >= 0) expected += dist(from[i].second, to[best[i]].second);
        std::map<int, dai::Point3f> before;
        for(const auto& t : track(view, spatialRow(view, from))) before[t.id] = t.spatialCoordinates;
        int pairs = 0;
        for(const auto& t : track(view, spatialRow(view, to)))
            if(t.age == 2) sum += dist(before.at(t.id), t.spatialCoordinates), ++pairs;
        CHECK(pairs == score.rows - std::count(best.begin(), best.end(), -1));
        CHECK_THAT(sum, WithinAbs(expected, 0.03));  // 9 scores with a rounding step of float32 (1.2e-7), times 20000 mm
        track(view, spatialRow(view, {}));           // Removes all tracks: they are NEW
        ++compared;
    }
    CHECK(compared > 120);
}
