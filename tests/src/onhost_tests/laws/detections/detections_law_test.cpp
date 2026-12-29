#include <cfloat>
#include <cstring>

#include "view.hpp"
using dai::ImgDetection;
using dai::SpatialImgDetection;
template <class D>
using Message = std::conditional_t<std::is_same_v<D, ImgDetection>, dai::ImgDetections, dai::SpatialImgDetections>;

static dai::RotatedRect rect(double cx, double cy, double w, double h, double angle, bool normalized) {
    return {dai::Point2f(cx, cy, normalized), dai::Size2f(w, h, normalized), static_cast<float>(angle)};
}
template <class T>
std::vector<T> copies(const T& message) {  // The same message after each format
    std::vector<T> v(3, message);
    v[1] = v[2] = T();
    dai::utility::deserialize(dai::utility::serialize(message), v[1]);
    v[2].deserializeProto(message.serializeProto());
    return v;
}
static double difference(const std::array<float, 4>& bounds, const Outer& o, double w = 1, double h = 1) {
    return std::max({std::abs(bounds[0] * w - o.x0), std::abs(bounds[1] * h - o.y0), std::abs(bounds[2] * w - o.x1), std::abs(bounds[3] * h - o.y1)});
}

template <class D>
void checkBox(const D& d, const Outer& bounds, const dai::RotatedRect& box, double w = 1, double h = 1) {
    const bool inPixels = !box.isNormalized() || w != 1 || h != 1;
    CHECK(difference(d.getOuterBoundingBox(), bounds, w, h) < (inPixels ? 2e-3 : 2e-6));  // 8 rounding steps of float32 at 2000 px, or at 2
    const auto b = d.getBoundingBox();
    CHECK((b.center.hasNormalized && b.size.hasNormalized && b.isNormalized() == box.isNormalized()));
    const std::array values{
        d.getCenterX() - box.center.x, d.getCenterY() - box.center.y, d.getWidth() - box.size.width, d.getHeight() - box.size.height, d.getAngle() - box.angle};
    for(float v : values) CHECK(std::abs(v) <= 2.5e-4 * (box.isNormalized() ? 1e-3 : 1));
}
template <class D>
void checkEverywhere(const D& d, const Outer& bounds, const dai::RotatedRect& box, double w = 1, double h = 1) {
    Message<D> message;
    message.detections = {d};
    for(const auto& copy : copies(message)) {
        checkBox(copy.detections.at(0), bounds, box, w, h);
        if constexpr(std::is_same_v<D, SpatialImgDetection>) {
            const auto flat = copy.detections[0].getImgDetection();
            checkBox(flat, bounds, box, w, h);
            CHECK(std::array{flat.xmin, flat.ymin, flat.xmax, flat.ymax} == flat.getOuterBoundingBox());
        }
    }
}
TEMPLATE_TEST_CASE("a detection gives back its box and the bounds of its corners for each way to set it", "", ImgDetection, SpatialImgDetection) {
    Rand r(seeds(50));
    const int W = r.integer(1, 1920), H = r.integer(1, 1200);
    const double cx = r.real(-0.2, 1.2) * W, cy = r.real(-0.2, 1.2) * H, bw = r.real(0.1, 1) * W, bh = r.real(0.1, 1) * H,
                 angle = r.integer(0, 2) ? r.real(-360, 360) : 0;
    const bool normalized = r.integer(0, 1);
    const double sx = normalized ? 1. / W : 1, sy = normalized ? 1. / H : 1;
    const auto box = rect(cx * sx, cy * sy, bw * sx, bh * sy, angle, normalized);
    const Outer pixels = outer(Mat::eye(), cx, cy, bw, bh, angle);
    const Outer raw =
        outer(Mat::eye(), cx * sx, cy * sy, bw * sx, bh * sy, angle);  // Documented: without the size of the picture, the box is turned in its own units
    CAPTURE(W, H, cx, cy, bw, bh, angle, normalized);

    TestType d;
    d.setBoundingBox(box, W, H);
    checkEverywhere(d, pixels, box, 1 / sx, 1 / sy);
    d = TestType();
    d.setBoundingBox(box);
    checkEverywhere(d, raw, box);
    d = TestType();
    d.boundingBox = box;
    checkEverywhere(d, raw, box);

    // Only the bounds: a bound above 1 means pixels
    const bool small = r.integer(0, 1);
    const int corner = r.integer(0, 3);  // 0: a box in the corner of the picture, 1: only the right bound is not 0
    const float x0 = corner < 2 ? 0 : r.real(-0.1, 0.5) * (small ? 1 : W), y0 = corner < 2 ? 0 : r.real(-0.1, 0.5) * (small ? 1 : H),
                x1 = r.real(0.6, 1) * (small ? 1 : W + 2),
                y1 = corner == 1 ? 0
                     : small     ? r.real(0.6, r.integer(0, 1) ? 1 : 1.2)
                                 : r.real(0.6, 1) * (H + 2);
    const auto parallel = rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0, x1 <= 1 && y1 <= 1);
    d.setOuterBoundingBox(x0, y0, x1, y1);  // Replaces the turned box
    checkEverywhere(d, {x0, y0, x1, y1}, parallel);
    d.setOuterBoundingBox(0, -0.5f, 0, 0);  // Only the upper bound is not 0
    checkEverywhere(d, {0, -0.5, 0, 0}, rect(0, -0.25, 0, 0.5, 0, true));
    d = TestType();
    d.ymin = -0.5f;
    checkEverywhere(d, {0, -0.5, 0, 0}, rect(0, -0.25, 0, 0.5, 0, true));
    d.setOuterBoundingBox(0, 0, 0, 0);
    checkEverywhere(d, {0, 0, 0, 0}, rect(0, 0, 0, 0, 0, true));
    d.xmin = -5;  // The bounds are public, and a program can write only one
    CHECK(d.getOuterBoundingBox() == std::array{-5.f, 0.f, 0.f, 0.f});
    for(float TestType::*bound : {&TestType::xmin, &TestType::ymin, &TestType::xmax, &TestType::ymax}) {
        TestType one;
        one.*bound = 0.1f;
        CHECK_NOTHROW(one.getBoundingBox());
    }
    if constexpr(std::is_same_v<TestType, SpatialImgDetection>) CHECK(d.getImgDetection().getOuterBoundingBox() == d.getOuterBoundingBox());
    d = TestType();
    d.xmin = x0, d.ymin = y0, d.xmax = x1, d.ymax = y1;
    checkEverywhere(d, {x0, y0, x1, y1}, parallel);

    Message<TestType> never;
    never.detections.resize(1);
    for(const auto& copy : copies(never)) {
        CHECK_THROWS_AS(copy.detections[0].getBoundingBox(), std::runtime_error);
        CHECK_THROWS_AS(copy.detections[0].getOuterBoundingBox(), std::runtime_error);
    }
}

// The smallest turned rectangle around 4 points has a side on one of the 4 edges. More than one can be the smallest
static std::vector<dai::RotatedRect> smallestRectangles(const std::array<Vec, 4>& q) {
    std::vector<dai::RotatedRect> all;
    double best = 1e18;
    for(int i = 0; i < 4; ++i) {
        const double angle = std::atan2(q[(i + 1) % 4][1] - q[i][1], q[(i + 1) % 4][0] - q[i][0]) * 180 / CV_PI;
        const double c = std::cos(angle * CV_PI / 180), s = std::sin(angle * CV_PI / 180);
        std::array<Vec, 4> turned;
        std::transform(q.begin(), q.end(), turned.begin(), [&](const Vec& p) { return Mat(c, s, 0, -s, c, 0, 0, 0, 1) * p; });
        const Outer o = outer(turned);
        const double x = (o.x0 + o.x1) / 2, y = (o.y0 + o.y1) / 2;
        all.push_back(rect(c * x - s * y, s * x + c * y, o.x1 - o.x0, o.y1 - o.y0, angle, false));
        best = std::min<double>(best, all.back().size.width * all.back().size.height);
    }
    all.erase(std::remove_if(all.begin(), all.end(), [&](const auto& a) { return a.size.width * a.size.height > best * 1.0005; }), all.end());
    return all;
}
const double PX = 0.02;  // Error of a point in pixels: float32 at 2000 px (1.2e-4) after 4 operations and their inverse, with factors up to 2

template <class D>
void checkMoved(const D& d, const D& before, const std::array<Vec, 4>& q, const std::vector<Vec>& keypoints, const View& to, bool normalized) {
    const double w = normalized ? to.w : 1, h = normalized ? to.h : 1;
    const auto box = d.getBoundingBox();
    REQUIRE(box.isNormalized() == normalized);
    const double bw = box.size.width * w, bh = box.size.height * h;
    const auto expected = smallestRectangles(q);
    CHECK_THAT(bw * bh, WithinAbs(expected[0].size.width * expected[0].size.height, 5e-4 * bw * bh + PX * 2 * (bw + bh)));
    CHECK(std::abs(box.angle - before.getBoundingBox().angle) <= 45.01);
    const Mat toBox = Mat(1, 0, -box.center.x * w, 0, 1, -box.center.y * h, 0, 0, 1);
    const double c = std::cos(box.angle * CV_PI / 180), s = std::sin(box.angle * CV_PI / 180);
    for(const auto& p : q) {
        const Vec v = Mat(c, s, 0, -s, c, 0, 0, 0, 1) * toBox * p;
        CHECK((std::abs(v[0]) <= bw / 2 + 2 * PX && std::abs(v[1]) <= bh / 2 + 2 * PX));
    }
    CHECK(difference(d.getOuterBoundingBox(), outer(Mat::eye(), box.center.x * w, box.center.y * h, bw, bh, box.angle), w, h) < PX);
    CHECK((d.label == before.label && d.labelName == before.labelName && d.confidence == before.confidence && d.getEdges() == before.getEdges()));
    const auto points = d.getKeypoints(), old = before.getKeypoints();
    REQUIRE(points.size() == old.size());
    CHECK(d.keypoints.has_value() == before.keypoints.has_value());
    for(size_t i = 0; i < points.size(); ++i) {
        CHECK(std::hypot(points[i].imageCoordinates.x * w - keypoints[i][0], points[i].imageCoordinates.y * h - keypoints[i][1]) < PX);
        CHECK((points[i].confidence == old[i].confidence && points[i].label == old[i].label && points[i].labelName == old[i].labelName));
    }
}
static View randomView(Rand& r) {
    View v(r.integer(300, 900), r.integer(200, 700));
    for(int n = r.integer(0, 3); n > 0; --n) {
        const int op = r.integer(0, 5);
        if(op == 0) v.crop(r.integer(0, 100), r.integer(0, 50), r.integer(150, 300), r.integer(100, 200));
        if(op == 1) v.scale(r.real(0.5, 2), r.real(0.5, 2));
        if(op == 2) v.flip();
        if(op == 3) v.turn(r.real(-180, 180));
        if(op == 4) v.shear(r.real(-0.7, 0.7));
        if(op == 5) v.turn(r.integer(0, 1) ? 0.001 : -0.001);  // Once this gave 89.999 degrees and exchanged sides
    }
    return v;
}
static Mat place(View& v, Rand& r, Vec& position) {  // The pose of a camera in a rig, in mm. The cameras look in almost the same direction
    Mat turn, tilt;
    cv::Rodrigues(Vec(0, 0, r.real(-3, 3)), turn);
    cv::Rodrigues(Vec(r.real(-0.01, 0.01), r.real(-0.01, 0.01), 0), tilt);
    const Mat pose = tilt * turn;
    position = Vec(r.real(-80, 80), r.real(-80, 80), r.real(-20, 20));
    std::vector<std::vector<float>> rows(3, std::vector<float>(3));
    for(int i = 0; i < 9; ++i) rows[i / 3][i % 3] = pose.val[i];
    v.t.setExtrinsics(dai::Extrinsics(rows, dai::Point3f(position[0] / 10, position[1] / 10, position[2] / 10), dai::CameraBoardSocket::CAM_A));
    return pose;
}
TEST_CASE("a moved detection is the smallest rectangle around its moved corners, and its keypoints move like pixels, also to a different camera") {
    Rand r(seeds(100));
    View from = randomView(r), to = randomView(r);
    Mat fromPose = Mat::eye(), toPose = Mat::eye();
    Vec fromPosition, toPosition;
    if(r.integer(0, 1)) fromPose = place(from, r, fromPosition), toPose = place(to, r, toPosition);
    const Mat rotation = toPose.t() * fromPose;
    const Vec shift = toPose.t() * (fromPosition - toPosition);
    const auto map = [&](double depth) {  // From pixel to pixel for a plane at this depth. Without a depth it is very far away
        Mat m = rotation * (from.m * K).inv();
        for(int i = 0; i < 3 && depth > 0; ++i) m(i, 2) += shift[i] / depth;
        return Mat(to.m * K * m);
    };
    const double angle = r.integer(0, 2) ? r.real(-180, 180) : 0, w = r.real(8, 0.6 * from.w), h = r.real(8, 0.6 * from.h), cx = r.real(0, 1) * from.w,
                 cy = r.real(0, 1) * from.h;
    const bool normalized = r.integer(0, 1);
    const double sx = normalized ? 1 / from.w : 1, sy = normalized ? 1 / from.h : 1, z = r.integer(0, 1) ? 0 : r.real(500, 5000);
    const std::array units{std::pair(dai::LengthUnit::MILLIMETER, 1.), std::pair(dai::LengthUnit::CENTIMETER, 10.), std::pair(dai::LengthUnit::METER, 1000.)};
    const auto [unit, mm] = units[r.integer(0, 2)];
    const auto [pointUnit, pointMm] = units[r.integer(0, 2)];
    CAPTURE(from.w, from.h, to.w, to.h, cx, cy, w, h, angle, normalized, z, mm, pointMm, shift);
    ImgDetection d(rect(cx * sx, cy * sy, w * sx, h * sy, angle, normalized), "name", 0.7f, 5);
    d.setBoundingBox(*d.boundingBox, from.w, from.h);
    std::vector<dai::Keypoint> points;
    for(int i = r.integer(0, 3); i > 0; --i) points.emplace_back(dai::Point3f(r.real(2, from.w) * sx, r.real(2, from.h) * sy, i), 0.1f * i, i, "point");
    if(!points.empty()) d.setKeypoints(points, points.size() > 1 ? std::vector<dai::Edge>{{1, 0}} : std::vector<dai::Edge>{});
    const Vec position(z / 100, z / 200, z);
    SpatialImgDetection s(*d.boundingBox, dai::Point3f(position[0] / mm, position[1] / mm, position[2] / mm), "name", 0.7f, 5);
    s.setBoundingBox(*d.boundingBox, from.w, from.h);
    std::vector<dai::SpatialKeypoint> spatialPoints;
    std::vector<Vec> distant, atBox, own;  // The moved keypoints: without a depth, at the depth of the detection, at their own depth
    for(const auto& p : points) {
        const double depth = std::array{0., 0., -2., 700., 2000.}[r.integer(0, 4)];
        spatialPoints.emplace_back(dai::Point2f(p.imageCoordinates.x, p.imageCoordinates.y),
                                   dai::Point3f(100 / pointMm, 200 / pointMm, depth / pointMm),
                                   p.confidence,
                                   p.label,
                                   p.labelName);
        for(auto [list, at] : {std::pair(&distant, 0.), std::pair(&atBox, z), std::pair(&own, depth > 0 ? depth : z)}) {
            const Vec v = map(at) * Vec(p.imageCoordinates.x / sx, p.imageCoordinates.y / sy, 1);
            list->push_back(v / v[2]);
        }
    }
    if(!points.empty()) s.setKeypoints(spatialPoints, d.getEdges()), s.keypoints->unit = pointUnit;
    CHECK(dai::utility::serialize(d.getKeypoints()) == dai::utility::serialize(points));
    CHECK(dai::utility::serialize(s.getKeypoints()) == dai::utility::serialize(spatialPoints));
    const auto flatCorners = corners(map(0), cx, cy, w, h, angle), q = corners(map(z), cx, cy, w, h, angle);
    if(angle == 0 && (!normalized || (d.xmax <= 1 && d.ymax <= 1)) && r.integer(0, 1)) d.boundingBox.reset(), s.boundingBox.reset();  // Only the bounds
    const auto checkPosition = [&](const dai::Point3f& p, const dai::Point3f& before, double mm) {  // A few rounding steps of float32. No depth: no change
        const Vec old = Vec(before.x, before.y, before.z) * mm, expected = before.z > 0 ? rotation * old + shift : old;
        CHECK(cv::norm(Vec(p.x, p.y, p.z) * mm - expected) <= 1e-6 * (cv::norm(old) + cv::norm(shift)));
    };

    dai::ImgDetections flat;
    dai::SpatialImgDetections spatial;
    dai::Tracklets tracklets;
    spatial.unit = tracklets.unit = unit;
    flat.detections = {d};
    spatial.detections = {s};
    dai::Tracklet tracklet;
    tracklet.srcImgDetection = d;
    tracklet.spatialCoordinates = s.spatialCoordinates;
    tracklet.roi = dai::Rect((cx - w / 2) * sx, (cy - h / 2) * sy, w * sx, h * sy, normalized);
    if(r.integer(0, 1)) tracklet.velocity = dai::Point3f(1, 2, 3);
    tracklets.tracklets = {tracklet};
    CHECK_THROWS_AS(flat.transformTo(to.t), std::runtime_error);
    CHECK_THROWS_AS(spatial.transformTo(to.t), std::runtime_error);
    CHECK_THROWS_AS(tracklets.transformTo(to.t), std::runtime_error);
    flat.transformation = spatial.transformation = tracklets.transformation = from.t;
    for(const auto& copy : copies(spatial)) CHECK(copy.transformation->getExtrinsics().rotationMatrix == from.t.getExtrinsics().rotationMatrix);
    const auto before = dai::utility::serialize(flat);

    const auto movedFlat = flat.transformTo(to.t);
    checkMoved(movedFlat.detections.at(0), d, flatCorners, distant, to, normalized);
    for(size_t i = 0; i < points.size(); ++i) CHECK(movedFlat.detections[0].getKeypoints()[i].imageCoordinates.z == points[i].imageCoordinates.z);
    CHECK(movedFlat.transformation->isAlignedTo(to.t));
    CHECK(dai::utility::serialize(flat) == before);
    const auto movedSpatial = spatial.transformTo(to.t);
    checkMoved(movedSpatial.detections.at(0), s, q, own, to, normalized);
    checkMoved(movedSpatial.detections[0].getImgDetection(), d, q, own, to, normalized);
    CHECK(movedSpatial.transformation->isAlignedTo(to.t));
    checkPosition(movedSpatial.detections[0].spatialCoordinates, s.spatialCoordinates, mm);
    for(size_t i = 0; i < points.size(); ++i)
        checkPosition(movedSpatial.detections[0].getKeypoints()[i].spatialCoordinates, spatialPoints[i].spatialCoordinates, pointMm);
    const auto movedTracklets = tracklets.transformTo(to.t);
    const auto& t = movedTracklets.tracklets.at(0);
    checkMoved(t.srcImgDetection, d, q, atBox, to, normalized);
    CHECK((t.roi.isNormalized() == normalized && t.id == tracklet.id && movedTracklets.transformation->isAlignedTo(to.t)));
    checkPosition(t.spatialCoordinates, tracklet.spatialCoordinates, mm);
    CHECK(t.velocity.has_value() == tracklet.velocity.has_value());
    if(t.velocity) CHECK(cv::norm(Vec(t.velocity->x, t.velocity->y, t.velocity->z) - rotation * Vec(1, 2, 3)) < 1e-5);
    double nearest = 1e9;
    for(const auto& b : smallestRectangles(corners(map(z), cx, cy, w, h, 0)))
        nearest = std::min(nearest,
                           difference({t.roi.x, t.roi.y, t.roi.x + t.roi.width, t.roi.y + t.roi.height},
                                      outer(Mat::eye(), b.center.x, b.center.y, b.size.width, b.size.height, b.angle),
                                      normalized ? to.w : 1,
                                      normalized ? to.h : 1));
    CHECK(nearest < 2 * PX);
}

template <class M>
void checkMask(M& message, const cv::Mat& m) {
    REQUIRE(message.getSegmentationMaskWidth() == size_t(m.cols));
    REQUIRE(message.getSegmentationMaskHeight() == size_t(m.rows));
    const cv::Mat packed = m.clone();
    CHECK(message.getMaskData() == std::vector<uint8_t>(packed.datastart, packed.dataend));
    if(message.getMaskData()->size() == packed.total()) CHECK(cv::countNonZero(*message.getCvSegmentationMask() != m) == 0);
}
TEMPLATE_TEST_CASE("a mask comes back pixel by pixel, by index and by class", "", dai::ImgDetections, dai::SpatialImgDetections) {
    Rand r(seeds(60));
    const int w = r.integer(1, 70), h = r.integer(1, 40), n = std::array{0, 3, 20, 254, 255, 256, 300}[r.integer(0, 6)];
    cv::Mat big = randomImage(r, w + 9, h);
    big.setTo(255, big > 200);
    const cv::Mat padded = big(cv::Rect(4, 0, w, h)), m = padded.clone();
    TestType message;
    message.detections.resize(n);
    for(auto& d : message.detections) d.label = r.integer(0, 3);
    CHECK((message.getSegmentationMaskWidth() == 0 && message.getSegmentationMaskHeight() == 0));
    CHECK((!message.getMaskData() && !message.getSegmentationMask() && !message.getCvSegmentationMask() && !message.getCvSegmentationMaskByIndex(0)
           && !message.getCvSegmentationMaskByClass(0)));
    const int way = r.integer(0, h > 1 ? 3 : 2);  // One row of a larger cv::Mat is continuous
    if(way == 0) message.setSegmentationMask(std::vector<uint8_t>(m.datastart, m.dataend), w, h);
    if(way == 1) message.setSegmentationMask(*frameOf(m));
    if(way == 2) message.setCvSegmentationMask(m);
    if(way == 3) message.setCvSegmentationMask(padded);
    checkMask(message, m);
    message.setSequenceNum(7);
    message.setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(8)));
    message.setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::seconds(9)));
    const auto frame = message.getSegmentationMask();
    CHECK((frame->getType() == dai::ImgFrame::Type::GRAY8 && frame->getWidth() == unsigned(w) && frame->getHeight() == unsigned(h)
           && frame->getSequenceNum() == 7));
    CHECK((frame->getTimestamp() == message.getTimestamp() && frame->getTimestampDevice() == message.getTimestampDevice()));
    CHECK(std::vector<uint8_t>(frame->getData().begin(), frame->getData().end()) == message.getMaskData());

    const int index = r.integer(0, 1) ? m.at<uint8_t>(0, 0) : r.integer(0, 255), label = r.integer(0, 4);
    cv::Mat byIndex(h, w, CV_8U), byClass(h, w, CV_8U);
    for(int i = 0; i < w * h; ++i) {
        const int v = m.data[i];
        byIndex.data[i] = v == index ? 0 : 255;
        byClass.data[i] = v < std::min(n, 255) && int(message.detections[v].label) == label ? 0 : 255;  // 255 is "no detection"
    }
    CHECK(cv::countNonZero(*message.getCvSegmentationMaskByIndex(index) != byIndex) == 0);
    CHECK(cv::countNonZero(*message.getCvSegmentationMaskByClass(label) != byClass) == 0);
    message.getCvSegmentationMask()->setTo(1);
    message.getMaskData()->assign(w * h, 1);
    checkMask(message, m);
    CHECK(message.getCvSegmentationMask(cv::Mat::getStdAllocator())->allocator == cv::Mat::getStdAllocator());
    CHECK_THROWS_AS(message.setSegmentationMask(*frameOf(cv::Mat(h, w, CV_8UC3), dai::ImgFrame::Type::BGR888i)), std::runtime_error);
    CHECK_THROWS_AS(message.setSegmentationMask(std::vector<uint8_t>(w * h + 1), w, h), std::runtime_error);
    CHECK_THROWS_AS(message.setCvSegmentationMask(cv::Mat(h, w, CV_16U)), std::runtime_error);
    checkMask(message, m);
    message.segmentationMaskWidth += 1;
    CHECK_THROWS_AS(message.getCvSegmentationMask(), std::runtime_error);
}

template <class T>
struct PointOf {
    using type = dai::Keypoint;
};
template <>
struct PointOf<dai::SpatialKeypointsList> {
    using type = dai::SpatialKeypoint;
};
template <>
struct PointOf<SpatialImgDetection> {
    using type = dai::SpatialKeypoint;
};
template <class T>
std::vector<float> xs(const T& object) {
    std::vector<float> v;
    for(const auto& p : object.getKeypoints()) v.push_back(p.imageCoordinates.x);
    return v;
}
TEMPLATE_TEST_CASE("an edge joins two different keypoints that exist, or it is refused",
                   "",
                   dai::KeypointsList,
                   dai::SpatialKeypointsList,
                   ImgDetection,
                   SpatialImgDetection) {
    using Point = typename PointOf<TestType>::type;
    Rand r(seeds(60));
    const int n = r.integer(0, 6);
    std::vector<Point> points;
    std::vector<float> x;
    for(int i = 0; i < n; ++i) x.push_back(r.real(0, 1)), points.emplace_back(dai::Point2f(x[i], 0.5f));
    std::vector<dai::Edge> edges;
    bool valid = true;
    for(int i = r.integer(0, 4); i > 0; --i) {
        edges.push_back({static_cast<uint32_t>(r.integer(0, n)), static_cast<uint32_t>(r.integer(0, n))});
        valid = valid && static_cast<int>(edges.back()[0]) < n && static_cast<int>(edges.back()[1]) < n && edges.back()[0] != edges.back()[1];
    }
    CAPTURE(n, edges, valid);
    const std::vector<Point> two(2, Point(dai::Point2f(0.25f, 0.25f)));
    const auto start = [&] {
        TestType object;
        object.setKeypoints(two, {{0, 1}});
        return object;
    };
    TestType a = start(), b = start();
    a.setKeypoints(points);
    CHECK((xs(a) == x && a.getEdges().empty()));
    if(valid) {
        a.setEdges(edges);
        b.setKeypoints(points, edges);
        CHECK((xs(a) == x && a.getEdges() == edges && xs(b) == x && b.getEdges() == edges));
        return;
    }
    CHECK_THROWS_AS(a.setEdges(edges), std::invalid_argument);
    CHECK_THROWS_AS(b.setKeypoints(points, edges), std::invalid_argument);
}
TEMPLATE_TEST_CASE("keypoints from a list or from points replace the points and the edges before", "", ImgDetection, SpatialImgDetection) {
    using List = std::conditional_t<std::is_same_v<TestType, ImgDetection>, dai::KeypointsList, dai::SpatialKeypointsList>;
    using Point = typename PointOf<List>::type;
    List before({Point(dai::Point2f(8, 9)), Point(dai::Point2f(7, 6))}, {{0, 1}});
    for(auto& p : before) p.imageCoordinates.z = 3, p.confidence = 0.5f, p.label = 4, p.labelName = "nose";
    const std::vector<dai::Point3f> points{{1, 2, 3}, {4, 5, 6}, {7, 8, 9}};
    TestType d;
    CHECK_THROWS_AS(d.setEdges({{0, 1}}), std::runtime_error);  // Without keypoints
    d.setKeypoints(before);
    CHECK(dai::utility::serialize(*d.keypoints) == dai::utility::serialize(before));
    d.setKeypoints(points);
    List list = before;
    list.setKeypoints(points);
    CHECK((d.getEdges().empty() && list.getEdges().empty() && d.getKeypoints().size() == 3));
    for(const auto& got : {d.keypoints->getPoints3f(), list.getPoints3f()})
        CHECK(std::equal(got.begin(), got.end(), points.begin(), points.end(), [](auto a, auto b) { return dist(a, b) == 0; }));
    CHECK(dist(list.getPoints2f().at(1), dai::Point2f(4, 5)) == 0);
    if constexpr(std::is_same_v<TestType, ImgDetection>) {
        d.setKeypoints(before);
        d.setKeypoints(std::vector<dai::Point2f>{{7, 8}});
        CHECK((d.getEdges().empty() && dist(d.keypoints->getPoints3f().at(0), dai::Point3f(7, 8, 0)) == 0));
    }
}
