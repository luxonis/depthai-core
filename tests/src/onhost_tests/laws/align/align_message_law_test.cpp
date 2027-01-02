#include <utility>

#include "align_law.hpp"

namespace {

cv::Mat noise(const Cam& c, unsigned seed, int type) {
    Rand r(seed);
    cv::Mat m = randomImage(r, c.w, c.h, type);
    if(type == CV_16UC1) m = m * 8 + 500;
    return m;
}
std::vector<uint8_t> bytesOf(const std::shared_ptr<dai::Buffer>& b) {
    REQUIRE(b != nullptr);
    const auto data = std::as_const(*b).getData();
    return {data.begin(), data.end()};
}
struct Line : dai::TransformableBuffer {
    dai::Point2f end{10, 20};
    std::shared_ptr<dai::TransformableBuffer> transformTo(const dai::ImgTransformation& target) const override {
        auto result = std::make_shared<Line>(*this);
        result->end = getTransformation()->remapPointTo(target, end);
        result->setTransformation(target);
        return result;
    }
};

}  // namespace

TEST_CASE("each message keeps its times and gets the target transformation, without distortion if it has pixels") {
    using namespace std::chrono;
    HostNode<Align> node;
    HostNode<ImageAlign> imageAlign;
    for(unsigned seed = 0; seed < 8; ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        const Cam from = randomCam(r, seed % 2), to = randomCam(r, seed % 4 > 1);
        const auto pose = randomPose(r, 20, {r.real(20, 80), 10, 5});
        const auto source = transformationOf(from, pose), target = transformationOf(to);
        auto flat = target;
        flat.setDistortionCoefficients(std::vector<float>(to.d.size(), 0));
        const auto alignWithTimes = [&](auto& alignNode, auto in) {
            in->setSequenceNum(r.integer(1, 1000000));
            in->setTimestamp(steady_clock::time_point(nanoseconds(r.integer(1, 1 << 30))));
            in->setTimestampDevice(steady_clock::time_point(nanoseconds(r.integer(1, 1 << 30))));
            in->setTimestampSystem(system_clock::time_point(microseconds(r.integer(1, 1 << 30))));
            auto out = alignNode.template operator()<typename decltype(in)::element_type>(in, target);
            CHECK(out->getSequenceNum() == in->getSequenceNum());
            CHECK(out->getTimestamp() == in->getTimestamp());
            CHECK(out->getTimestampDevice() == in->getTimestampDevice());
            CHECK(out->getTimestampSystem() == in->getTimestampSystem());
            return out;
        };
        const auto keeps = [&](auto in, bool pixels) {
            auto out = alignWithTimes(node, in);
            REQUIRE(out->getTransformation());
            CHECK(dai::ImgTransformation(*out->getTransformation()).isEqualTransformation(pixels ? flat : target));
            return out;
        };
        const cv::Mat picture = noise(from, seed, CV_8UC1);
        auto image = std::make_shared<dai::ImgFrame>();
        image->setCvFrame(picture, Type::GRAY8);
        image->transformation = source;
        image->setInstanceNum(7);
        image->category = 3, image->event = dai::FrameEvent::READOUT_END;
        image->cam.exposureTimeUs = 1234;
        const auto a = alignWithTimes(node, image), b = alignWithTimes(imageAlign, image);
        for(const auto& out : {a, b}) {
            CHECK(out->transformation.isEqualTransformation(flat));
            CHECK(out->validateTransformations());
            CHECK((out->category == 3 && out->event == image->event && out->cam.exposureTimeUs == 1234));
        }
        CHECK((a->getData().size() == static_cast<size_t>(to.w * to.h) && b->getData().size() == static_cast<size_t>(to.w * to.h)));
        CHECK((a->getInstanceNum() == 7 && b->getInstanceNum() == 0));

        auto mask = std::make_shared<dai::SegmentationMask>();
        mask->setCvMask(picture);
        mask->setLabels({"a", "b"});
        mask->setTransformation(source);
        const auto alignedMask = keeps(mask, true);
        CHECK(alignedMask->getLabels() == mask->getLabels());

        auto tags = std::make_shared<dai::AprilTags>();
        const auto corner = [&] {
            const double x = r.real(0.3, 0.7) * from.w, y = r.real(0.3, 0.7) * from.h;
            return dai::Point2f(static_cast<float>(x), static_cast<float>(y), false);
        };
        for(int id = 0; id < 3; ++id) {
            dai::AprilTag tag;
            tag.id = id, tag.topLeft = corner(), tag.topRight = corner(), tag.bottomLeft = corner(), tag.bottomRight = corner();
            tags->aprilTags.push_back(tag);
        }
        tags->setTransformation(source);
        const auto alignedTags = keeps(tags, false);
        for(int id = 0; id < 3; ++id) {
            const auto &in = tags->aprilTags[id], &out = alignedTags->aprilTags.at(id);
            CHECK(out.id == id);
            const std::array<std::pair<dai::Point2f, dai::Point2f>, 4> corners{
                {{in.topLeft, out.topLeft}, {in.topRight, out.topRight}, {in.bottomLeft, out.bottomLeft}, {in.bottomRight, out.bottomRight}}};
            for(const auto& [p, q] : corners) {
                const auto expected = to.pixel(pose.r * from.ray({static_cast<double>(p.x), static_cast<double>(p.y)}));
                CHECK(cv::norm(expected - cv::Point2d(static_cast<double>(q.x), static_cast<double>(q.y))) < 0.01);
            }
        }
        for(const bool withMask : {false, true}) {
            auto boxes = std::make_shared<dai::ImgDetections>();
            boxes->detections.emplace_back(dai::RotatedRect(dai::Rect(0.4f, 0.4f, 0.2f, 0.1f)), 0.5f, 9);
            auto spatial = std::make_shared<dai::SpatialImgDetections>();
            spatial->detections.resize(2);
            for(auto& d : spatial->detections) d.setBoundingBox(dai::RotatedRect(dai::Rect(0.4f, 0.4f, 0.2f, 0.1f)));
            boxes->setTransformation(source), spatial->setTransformation(source);
            if(withMask) boxes->setCvSegmentationMask(picture), spatial->setCvSegmentationMask(picture);
            const auto alignedBoxes = keeps(boxes, withMask);
            const auto alignedSpatial = keeps(spatial, withMask);
            CHECK((alignedBoxes->detections.size() == 1 && alignedSpatial->detections.size() == 2));
            const auto direct = boxes->transformTo(withMask ? flat : target).detections[0].getBoundingBox().center;
            const auto center = alignedBoxes->detections[0].getBoundingBox().center;
            CHECK((center.x == direct.x && center.y == direct.y));
            CHECK(alignedBoxes->getMaskData().value_or(std::vector<uint8_t>()) == (withMask ? alignedMask->getMaskData() : std::vector<uint8_t>()));
            CHECK(alignedSpatial->getMaskData() == alignedBoxes->getMaskData());
        }
        auto tracks = std::make_shared<dai::Tracklets>();
        tracks->tracklets.resize(3);
        for(auto& t : tracks->tracklets) t.roi = dai::Rect(0.4f, 0.4f, 0.2f, 0.1f), t.srcImgDetection.setBoundingBox(dai::RotatedRect(t.roi));
        tracks->setTransformation(source);
        CHECK(keeps(tracks, false)->tracklets.size() == 3);
        auto line = std::make_shared<Line>();
        line->setTransformation(source);
        CHECK(dist(keeps(line, false)->end, source.remapPointTo(target, line->end)) == 0);
    }
}

TEST_CASE("a message without pixels and without extrinsics gets the target transformation") {
    const Mat3 k = {{{60, 0, 32}, {0, 60, 24}, {0, 0, 1}}};
    const dai::ImgTransformation source(64, 48, k), target(128, 96, k);
    HostNode<Align> node;
    const auto send = [&](auto message) {
        message->setTransformation(source);
        auto out = node.template operator()<typename decltype(message)::element_type>(message, target);
        REQUIRE(out->getTransformation());
        return out;
    };
    CHECK(send(std::make_shared<dai::AprilTags>())->getTransformation()->isEqualTransformation(target));
    CHECK(send(std::make_shared<dai::Tracklets>())->getTransformation()->isEqualTransformation(target));
    auto line = std::make_shared<Line>();
    const auto aligned = send(line);
    CHECK(aligned->getTransformation()->isEqualTransformation(target));
    CHECK(dist(aligned->end, source.remapPointTo(target, line->end)) == 0);
}

TEST_CASE("an ImageAlign static depth plane changed at run time gives the picture of a new node with that plane") {
    for(const unsigned seed : {3004U, 4U, 11U}) {
        Rand r(seed);
        Cam from = randomCam(r, true), to = randomCam(r, false);
        from.w -= from.w % 4, from.h -= from.h % 4, to.w -= to.w % 4, to.h -= to.h % 4;
        const auto source = transformationOf(from, randomPose(r, 10, {r.real(40, 90), r.real(-5, 5), r.real(-5, 5)}));
        const auto target = transformationOf(to);
        const std::array<uint16_t, 4> planes{0, 600, 1000, 1500};
        for(const Type type : {Type::NV12, Type::YUV420p, Type::GRAY8}) {
            CAPTURE(seed, type);
            const auto in = frameOf(noise(from, seed, type == Type::GRAY8 ? CV_8UC1 : CV_8UC3), type, source);
            std::array<std::vector<uint8_t>, planes.size()> fresh;
            for(size_t i = 0; i < planes.size(); ++i) {
                HostNode<ImageAlign> once;
                fresh[i] = bytesOf(once(in, target, planes[i]));
            }
            HostNode<ImageAlign> node;
            for(const size_t i : {1, 3, 2, 0, 1, 3, 0, 2, 3, 1, 2, 1, 3}) {
                CAPTURE(planes[i]);
                CHECK(bytesOf(node(in, target, planes[i])) == fresh[i]);
            }
        }
    }
}

TEMPLATE_TEST_CASE("the aligned frame does not depend on the frames before it", "", Align, ImageAlign) {
    struct Message {
        std::shared_ptr<dai::Buffer> in;
        dai::ImgTransformation to;
        uint16_t plane = 0;
        std::vector<uint8_t> expected;
    };
    std::vector<Message> messages;
    Rand r(5);
    const Cam to[] = {randomCam(r, false), randomCam(r, false)}, from = randomCam(r, true);
    const Pose poses[] = {randomPose(r, 10, {70, 5, 0}), randomPose(r, 10, {-40, 0, 5})};
    for(int i = 0; i < 24; ++i) {
        Rand s(i / 2);
        const auto type = i % 6 < 4 ? Type::RAW16 : Type::GRAY8;
        const int pose = s.integer(0, 1), target = s.integer(0, 1), plane = s.integer(0, 3), change = i / 2 % 4;
        const double angle = s.real(10, 30) * (s.integer(0, 1) ? 1 : -1), scale = s.real(0.5, 0.8);
        auto source = transformationOf(from, poses[pose]);
        auto plainTo = transformationOf(to[target]), changedTo = plainTo;
        const auto in = frameOf(noise(from, i / 2, type == Type::RAW16 ? CV_16UC1 : CV_8UC1), type, source);
        padRows(*in, 16 * (i % 2));
        if(change == 1) in->transformation.addRotation(static_cast<float>(angle), dai::Point2f(from.w / 2.0f, from.h / 2.0f, false));
        if(change == 2) changedTo.addRotation(static_cast<float>(angle), dai::Point2f(to[target].w / 2.0f, to[target].h / 2.0f, false));
        if(change == 3) changedTo.addScale(static_cast<float>(scale), static_cast<float>(scale));
        const uint16_t planeOf = std::is_same_v<TestType, Align> ? std::array<uint16_t, 4>{0, 0, 1000, 1500}[plane] : uint16_t{0};
        HostNode<TestType> fresh;
        messages.push_back({in, changedTo, planeOf, bytesOf(fresh(in, changedTo, planeOf))});
        CHECK(cv::countNonZero(cv::Mat(messages.back().expected)) > static_cast<int>(messages.back().expected.size() / 8));
        if(change > 0) {
            auto plainIn = frameOf(noise(from, i / 2, type == Type::RAW16 ? CV_16UC1 : CV_8UC1), type, source);
            padRows(*plainIn, 16 * (i % 2));
            HostNode<TestType> plainNode;
            CHECK(bytesOf(plainNode(plainIn, plainTo, planeOf)) != messages.back().expected);
        }
    }
    HostNode<TestType> node;
    for(int i = 0; i < 300; ++i) {
        const auto& m = messages[r.integer(0, 23)];
        CAPTURE(i);
        if(std::is_same_v<TestType, Align> && r.integer(0, 3) == 0) {
            auto tracks = std::make_shared<dai::Tracklets>();
            tracks->setTransformation(transformationOf(from, poses[r.integer(0, 1)]));
            node.template operator()<dai::Tracklets>(tracks, transformationOf(to[r.integer(0, 1)]));
        }
        CHECK(bytesOf(node(m.in, m.to, m.plane)) == m.expected);
    }
}

TEMPLATE_TEST_CASE("the first frame waits for a target, then the last target and the last config are used until new ones arrive", "", Align, ImageAlign) {
    Rand r(3);
    const Cam from = randomCam(r, true), to = randomCam(r, false);
    const auto in = frameOf(noise(from, 1, CV_8UC1), Type::GRAY8, transformationOf(from, {cv::Matx33d::eye(), {60, 0, 0}}));
    const auto target = transformationOf(to);
    HostNode<TestType> fresh500, fresh5000;
    const auto at500 = bytesOf(fresh500(in, target, 500)), at5000 = bytesOf(fresh5000(in, target, 5000));
    CHECK(at500 != at5000);
    HostNode<TestType> node(dai::Interpolation::NEAREST_NEIGHBOR, [](TestType& n) {
        n.initialConfig->staticDepthPlane = 500;
        n.inputConfig.setWaitForMessage(false);
    });
    const auto taken = [](dai::MessageQueue& queue) { return soon([&] { return queue.getSize() == 0; }); };

    node.node->input.send(in);
    REQUIRE(taken(node.node->input));
    node.node->inputAlignTo.send(targetOf(target));
    CHECK(bytesOf(node.out->template get<dai::ImgFrame>()) == at500);
    REQUIRE(node.passthrough->template get<dai::Buffer>() == in);
    CHECK(bytesOf(node.send(in)) == at500);
    if constexpr(std::is_same_v<TestType, Align>) {
        node.sendConfig(5000);
        CHECK(bytesOf(node.send(in)) == at5000);
        CHECK(bytesOf(node.send(in)) == at5000);
    }

    HostNode<TestType> waiting(dai::Interpolation::NEAREST_NEIGHBOR, [](TestType& n) { n.initialConfig->staticDepthPlane = 5000; });
    waiting.node->inputAlignTo.send(targetOf(target));
    waiting.node->input.send(in);
    REQUIRE(taken(waiting.node->input));
    waiting.sendConfig(500);
    CHECK(bytesOf(waiting.out->template get<dai::ImgFrame>()) == at500);
}
