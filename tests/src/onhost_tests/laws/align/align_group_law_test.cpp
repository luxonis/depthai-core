#include "align_law.hpp"

namespace {

using dai::Interpolation;

const std::vector<Type> TYPES{Type::GRAY8, Type::RAW8, Type::RAW16, Type::RGB888i, Type::BGR888i, Type::RGB888p, Type::BGR888p, Type::NV12, Type::YUV420p};

bool isYuv(Type t) {
    return t == Type::NV12 || t == Type::YUV420p;
}

cv::Mat paint(const cv::Mat& depth, Type type) {
    cv::Mat c;
    depth.convertTo(c, CV_8U, 1 / 25.0);
    if(type == Type::RAW16) return depth;
    if(type == Type::GRAY8 || type == Type::RAW8) return c;
    cv::Mat inverse = 255 - c, half = c / 2, bgr;
    inverse.setTo(0, c == 0);
    cv::merge(isYuv(type) ? std::vector<cv::Mat>{c, c, c} : std::vector<cv::Mat>{c, inverse, half}, bgr);
    return bgr;
}

bool aligned(const std::shared_ptr<dai::Buffer>& message, const dai::ImgTransformation& to) {
    HostNode<Align> node;
    try {
        node.operator()<dai::Buffer>(message, to);
        return true;
    } catch(const dai::MessageQueue::QueueException&) {
        return false;
    }
}

}  // namespace

TEST_CASE("each picture of a group equals its standalone alignment, and with nearest neighbour it shows the aligned depth of the group") {
    const auto mode = GENERATE(Interpolation::NEAREST_NEIGHBOR, Interpolation::BILINEAR, Interpolation::BICUBIC);
    CAPTURE(mode);
    HostNode<Align> node(mode);
    int moved = 0;
    size_t covered = 0, area = 0;
    for(unsigned seed = 0; seed < 24; ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        const bool perPixel = seed % 2, otherTarget = !perPixel || seed >= 16;
        const uint16_t plane = perPixel ? 0 : 1000;
        Cam from = randomCam(r, !perPixel), to = otherTarget ? randomCam(r, false) : from;
        from.w &= ~1, from.h &= ~1, to.w &= ~1, to.h &= ~1;
        const Pose moving = perPixel ? Pose{cv::Matx33d::eye(), {r.real(20, 60) * (seed % 4 > 1 ? 1 : -1), 0, 0}} : randomPose(r, 10, {50, 10, 0});
        const Pose pose = seed < 2 ? Pose{} : moving;
        const auto source = transformationOf(from, pose), target = transformationOf(to);
        cv::Mat depth(from.h, from.w, CV_16U);
        for(int i = 0; i < from.w * from.h; ++i) depth.ptr<uint16_t>()[i] = r.integer(0, 4) ? static_cast<uint16_t>(25 * r.integer(20, 120)) : 0;

        auto group = std::make_shared<dai::MessageGroup>();
        group->setSequenceNum(seed + 100);
        group->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(seed + 1)));
        group->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::seconds(seed + 2)));
        group->setTimestampSource(seed % 4 > 1 ? dai::SyncProperties::TimestampSource::HOST : dai::SyncProperties::TimestampSource::DEVICE);
        const auto depthFrame = frameOf(depth, Type::RAW16, source);
        padRows(*depthFrame, 16 * r.integer(0, 2));
        group->add("depth", depthFrame);
        for(size_t i = 0; i < TYPES.size(); ++i) {
            const auto entry = frameOf(paint(depth, TYPES[i]), TYPES[i], source);
            if(TYPES[i] != Type::YUV420p) padRows(*entry, 16 * r.integer(0, 2));
            group->add("entry" + std::to_string(i), entry);
        }
        const auto out = node.template operator()<dai::MessageGroup>(group, target, plane);
        CHECK(out->getSequenceNum() == group->getSequenceNum());
        CHECK(out->getTimestamp() == group->getTimestamp());
        CHECK(out->getTimestampDevice() == group->getTimestampDevice());
        CHECK(out->getTimestampSource() == group->getTimestampSource());
        CHECK(out->getMessageNames() == group->getMessageNames());
        CHECK(out->get<dai::ImgFrame>("depth")->transformation.isEqualTransformation(target));
        const cv::Mat alignedDepth = out->get<dai::ImgFrame>("depth")->getFrame(true);
        CHECK(maxAbs(alignedDepth, node(depthFrame, target, plane)->getFrame(true)) == 0);
        for(size_t i = 0; i < TYPES.size(); ++i) {
            CAPTURE(TYPES[i]);
            const auto name = "entry" + std::to_string(i);
            const auto entry = out->get<dai::ImgFrame>(name);
            CHECK(entry->getType() == TYPES[i]);
            CHECK(entry->transformation.isEqualTransformation(target));
            const bool raw = TYPES[i] == Type::RAW16;
            const cv::Mat picture = raw ? entry->getFrame(true) : entry->getCvFrame();
            if(!perPixel) {
                if(raw) continue;
                CHECK(maxAbs(picture, node(group->get<dai::ImgFrame>(name), target, plane)->getCvFrame()) == 0);
            } else if(mode == Interpolation::NEAREST_NEIGHBOR || seed == 1) {
                CHECK(maxAbs(picture, paint(alignedDepth, TYPES[i])) <= (isYuv(TYPES[i]) ? 3 : 0));
            }
        }
        if(seed == 1) CHECK(maxAbs(alignedDepth, depth) == 0);
        if(!otherTarget) moved += cv::countNonZero(alignedDepth != depth) > from.w * from.h / 2;
        covered += static_cast<size_t>(cv::countNonZero(alignedDepth)), area += alignedDepth.total();
    }
    CHECK(moved == 7);
    CHECK(covered > area / 3);
}

TEST_CASE("a group is aligned exactly when all pictures are complete and have the geometry of the depth, else the node stops") {
    for(unsigned seed = 0; seed < 28; ++seed) {
        Rand r(seed);
        const auto type = TYPES[seed % TYPES.size()];
        const unsigned kind = seed % 14;
        CAPTURE(seed, type, kind);
        Cam c = randomCam(r, true);
        c.w &= ~1, c.h &= ~1;
        const auto geometry = transformationOf(c);
        const auto depth = frameOf(cv::Mat(c.h, c.w, CV_16U, cv::Scalar(1000)), Type::RAW16, geometry);
        const bool yuv = isYuv(type), planar = type == Type::RGB888p || type == Type::BGR888p;
        const int bytes = type == Type::RAW16 ? 2 : type == Type::RGB888i || type == Type::BGR888i ? 3 : 1;
        const int stride = c.w * bytes + 2 * r.integer(0, 20), p1 = r.integer(0, 1) * 7, gap = r.integer(0, 1) * 11;
        const bool noOffsets = seed / TYPES.size() % 2 == 0;
        const int planes = type == Type::NV12 ? 2 : yuv || planar ? 3 : 1;
        int offset[3] = {p1, 0, 0}, last = 0, end = 0;
        for(int plane = 0; plane < planes; ++plane) {
            const bool half = yuv && plane > 0, interleaved = type == Type::NV12;
            const int rowStride = half && !interleaved ? stride / 2 : stride, rows = half ? c.h / 2 : c.h;
            if(plane > 0) offset[plane] = noOffsets ? end : last + 1 + gap;
            end = offset[plane] + rows * rowStride;
            for(int y = 0; y < rows; ++y)
                for(int x = 0; x < (half && !interleaved ? c.w / 2 : c.w * bytes); ++x) last = std::max(last, offset[plane] + y * rowStride + x);
        }
        const auto groupWith = [&](const std::function<void(dai::ImgFrame&)>& change) {
            auto picture = std::make_shared<dai::ImgFrame>();
            picture->setType(type);
            picture->setSize(c.w, c.h);
            picture->fb.stride = stride;
            picture->fb.p1Offset = offset[0], picture->fb.p2Offset = noOffsets ? 0 : offset[1], picture->fb.p3Offset = noOffsets ? 0 : offset[2];
            picture->setTransformation(geometry);
            picture->setData(std::vector<uint8_t>(last + 1));
            if(change) change(*picture);
            auto group = std::make_shared<dai::MessageGroup>();
            group->add("depth", depth);
            group->add("picture", picture);
            return group;
        };
        CHECK(aligned(groupWith({}), geometry));
        const bool otherType = seed >= 14;
        const auto broken = [&](dai::ImgFrame& p) {
            Cam other = c;
            Pose pose;
            if(kind == 0) p.setData(std::vector<uint8_t>(last));
            if(kind == 1) p.fb.stride = c.w * bytes - 2;
            if(kind == 2) p.setWidth(c.w - 2);
            if(kind == 3) p.setHeight(c.h - 2);
            if(kind == 4) p.setType(otherType ? Type::RAW10 : Type::NV21);
            if(kind < 5) return;
            if(kind < 9)
                other.k.val[std::array<int, 4>{0, 2, 4, 5}[kind - 5]] += 1;
            else if(kind == 9)
                other.d[0] += 0.01f;
            else if(kind == 10)
                other.w += 2;
            else
                pose.t[kind - 11] = 1;
            p.setTransformation(transformationOf(other, pose));
        };
        CHECK_FALSE(aligned(groupWith(broken), geometry));
        if(yuv) {
            Cam odd = c;
            odd.w += 1;
            CHECK_FALSE(aligned(groupWith({}), transformationOf(odd)));
            CHECK_FALSE(aligned(groupWith([&](dai::ImgFrame& p) { p.setData(std::vector<uint8_t>(last)); }), geometry));
        }
    }
}

TEST_CASE("a message that cannot be aligned stops the node without an output") {
    const Cam c{64, 48, {60, 0, 32, 0, 60, 24, 0, 0, 1}, {}};
    const cv::Mat gray(48, 64, CV_8U, cv::Scalar(100));
    const auto image = frameOf(gray, Type::GRAY8, transformationOf(c)), wrongSize = frameOf(gray, Type::GRAY8, transformationOf(c)),
               wrongType = frameOf(gray, Type::GRAY8, transformationOf(c));
    wrongSize->setSize(32, 48);
    wrongType->setType(Type::RAW10);
    auto withoutDepth = std::make_shared<dai::MessageGroup>(), grayDepth = std::make_shared<dai::MessageGroup>();
    withoutDepth->add("color", image);
    grayDepth->add("depth", image);
    auto cloud = std::make_shared<dai::PointCloudData>();
    cloud->setTransformation(transformationOf(c));
    const std::vector<std::shared_ptr<dai::Buffer>> refused{
        withoutDepth, grayDepth, cloud, wrongSize, wrongType, std::make_shared<dai::Tracklets>(), std::make_shared<dai::Buffer>()};
    CHECK(aligned(image, transformationOf(c)));
    const auto i = GENERATE_COPY(range(static_cast<size_t>(0), refused.size()));
    CAPTURE(i);
    CHECK_FALSE(aligned(refused[i], transformationOf(c)));
}

TEST_CASE("a group is at most 32766 pixels wide") {
    const int width = GENERATE(32766, 32767);
    const auto geometry = transformationOf({width, 2, {100, 0, 50, 0, 100, 1, 0, 0, 1}, {}});
    auto group = std::make_shared<dai::MessageGroup>();
    group->add("depth", frameOf(cv::Mat(2, width, CV_16U, cv::Scalar(1000)), Type::RAW16, geometry));
    CHECK(aligned(group, geometry) == (width == 32766));
}
