#include "imgframe_layouts.hpp"

namespace {

using Frame = dai::ImgFrame;

bool typeToBppCountsOneChannel(const Layout& l) {
    return l.type == Type::YUV422i || l.type == Type::RGB161616 || l.type == Type::RGBF16F16F16i || l.type == Type::BGRF16F16F16i;
}

Type otherTypeOfPair(Type t) {
    static const std::vector<std::pair<Type, Type>> pairs = {{Type::RGB888i, Type::RGB888p},
                                                             {Type::BGR888i, Type::BGR888p},
                                                             {Type::YUV444i, Type::YUV444p},
                                                             {Type::YUV422i, Type::YUV422p},
                                                             {Type::RGBF16F16F16i, Type::RGBF16F16F16p},
                                                             {Type::BGRF16F16F16i, Type::BGRF16F16F16p}};
    for(const auto& p : pairs) {
        if(p.first == t) return p.second;
        if(p.second == t) return p.first;
    }
    return t;
}

}  // namespace

TEST_CASE("the stride and the plane height of a frame describe its bytes") {
    CHECK(Frame().getStride() == 0);
    CHECK(Frame().getPlaneStride() == 0);
    CHECK(Frame().getPlaneHeight() == 0);
    Rand r(seeds(20));
    for(const auto& l : layouts()) {
        const auto size = randomSize(r, l);
        const unsigned w = size.width, h = size.height, row = w * l.planes[0].halfBytesPerPixel / 2;
        CAPTURE(static_cast<int>(l.type), w, h);
        Frame f;
        f.setCvFrame(noise(r, w, h, l.losslessCvType), l.type);
        CHECK(std::pair(f.getWidth(), f.getHeight()) == std::pair(w, h));
        CHECK(f.getStride() == row);
        CHECK(f.getPlaneStride() == row * h);
        CHECK(f.getPlaneHeight() == h);
        if(!typeToBppCountsOneChannel(l)) CHECK(Frame().setType(l.type).setSize(w, h).getStride() == row);
        const unsigned stride = row + r.integer(1, 64), rows1 = h + r.integer(0, 32), rows2 = h + r.integer(0, 32);
        CHECK(Frame().setStride(stride).setType(l.type).getStride() == stride);
        f.setStride(stride);
        f.fb.p1Offset = r.integer(0, 100);
        f.fb.p2Offset = f.fb.p1Offset + stride * rows1;
        f.fb.p3Offset = f.fb.p2Offset + stride * rows2;
        CHECK(f.getPlaneHeight() == rows1);
        CHECK(f.getPlaneStride(0) == stride * rows1);
        CHECK(f.getPlaneStride(1) == stride * rows2);
    }
}

TEST_CASE("setCvFrame gives the same geometry on a used frame and on a new frame") {
    const cv::Mat image(480, 640, CV_8UC3, cv::Scalar());
    Frame used, fresh;
    used.setCvFrame(image, Type::NV12);
    used.setCvFrame(image, Type::BGR888i);
    fresh.setCvFrame(image, Type::BGR888i);
    CHECK(used.getPlaneStride() == fresh.getPlaneStride());
    CHECK(used.getPlaneHeight() == fresh.getPlaneHeight());
}

TEST_CASE(
    "toPlanar and toInterleaved change only the order of the samples, the stored planes agree with isInterleaved, and a planar 8-bit row has one byte for each "
    "pixel") {
    for(int i = 0; i <= static_cast<int>(Type::NONE); ++i) {
        const auto t = Type(i), other = otherTypeOfPair(t);
        CAPTURE(i);
        CHECK(Frame::toPlanar(t) == (Frame::isInterleaved(t) ? other : t));
        CHECK(Frame::toInterleaved(t) == (Frame::isInterleaved(t) ? t : other));
        if(other != t) CHECK(Frame::isInterleaved(t) != Frame::isInterleaved(other));
        CHECK((Frame::typeToBpp(t) > 0) == (t != Type::NONE));
    }
    for(const auto& l : layouts()) {
        CAPTURE(static_cast<int>(l.type));
        if(l.type != Type::RGB161616) CHECK(Frame::isInterleaved(l.type) == (l.planes.size() == 1 && !l.gray()));
    }
    for(const auto t : {Type::YUV444p, Type::YUV422p, Type::YUV400p}) CHECK(Frame().setType(t).setSize(5, 1).getStride() == 5);
}

TEST_CASE("start, middle and end of the exposure have the distance of the exposure time on each clock") {
    using namespace std::chrono;
    using Offset = dai::CameraExposureOffset;
    Frame f;
    f.cam.exposureTimeUs = 2001;
    const auto check = [&](auto end, const auto& at) {
        CHECK(at(Offset::END) == end);
        CHECK(end - at(Offset::START) == microseconds(2001));
        const auto asymmetry = (end - at(Offset::MIDDLE)) - (at(Offset::MIDDLE) - at(Offset::START));
        CHECK(std::abs(duration<double, std::micro>(asymmetry).count()) <= 1);
    };
    const auto now = steady_clock::now();
    CHECK_FALSE(f.getTimestampSystem(Offset::START).has_value());
    f.setTimestamp(now);
    f.setTimestampDevice(now + 5s);
    f.setTimestampSystem(system_clock::time_point(1000s));
    check(now, [&](Offset o) { return f.getTimestamp(o); });
    check(now + 5s, [&](Offset o) { return f.getTimestampDevice(o); });
    check(system_clock::time_point(1000s), [&](Offset o) { return *f.getTimestampSystem(o); });
}

TEST_CASE("a clone has all metadata and its own bytes, and a copy of the metadata or of the data takes only that part") {
    Rand r(1);
    Frame f(static_cast<size_t>(2));
    CHECK(f.getData().size() == 2);
    CHECK_FALSE(f.getSensorTemperature().has_value());
    f.setInstanceNum(r.g()).setCategory(r.g()).setSourceSize(800, 600).setType(Type::NV12).setSize(4, 2).setStride(8);
    f.fb.p1Offset = r.g();
    f.fb.p2Offset = r.g();
    f.fb.p3Offset = r.g();
    f.cam = {1, 2, 3, 4, 5.5f, Frame::Fsync::PTP, 6, 7.5f, 8.5f};
    f.setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(1)));
    f.setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::seconds(2)));
    f.setTimestampSystem(std::chrono::system_clock::time_point(std::chrono::seconds(3)));
    f.setSequenceNum(9);
    f.transformation.addCrop(1, 1, 4, 2);
    f.event = dai::FrameEvent::READOUT_END;
    const Bytes bytes{1, 2, 3, 4};
    f.setData(bytes);
    const auto metadata = dai::utility::serialize(f);
    const auto copy = f.clone();
    CHECK(dai::utility::serialize(*copy) == metadata);
    CHECK(copy->event == f.event);
    CHECK(std::tuple(copy->getExposureTime().count(), copy->getSensitivity(), copy->getLensPosition(), copy->getColorTemperature(), copy->getLensPositionRaw())
          == std::tuple(1, 2, 3, 4, 5.5f));
    CHECK(std::tuple(copy->getFsync(), copy->getSensorMode(), copy->getFps(), copy->getSensorTemperature()) == std::tuple(Frame::Fsync::PTP, 6, 7.5f, 8.5f));
    copy->getData()[0] = 99;
    CHECK(Bytes(f.getData().begin(), f.getData().end()) == bytes);
    CHECK(Bytes(copy->getData().begin(), copy->getData().end()) == Bytes{99, 2, 3, 4});

    Frame target;
    target.setData(Bytes{5});
    target.setMetadata(std::make_shared<Frame>(f));
    CHECK(dai::utility::serialize(target) == metadata);
    CHECK(Bytes(target.getData().begin(), target.getData().end()) == Bytes{5});
    CHECK_THROWS_AS(target.setMetadata(std::shared_ptr<Frame>()), std::invalid_argument);

    for(const bool fromPointer : {false, true}) {
        Frame dataOnly;
        const auto ownMetadata = dai::utility::serialize(dataOnly);
        if(fromPointer) {
            dataOnly.copyDataFrom(std::make_shared<Frame>(f));
        } else {
            dataOnly.copyDataFrom(f);
        }
        CHECK(Bytes(dataOnly.getData().begin(), dataOnly.getData().end()) == bytes);
        CHECK(dai::utility::serialize(dataOnly) == ownMetadata);
    }

    dai::Buffer buffer;
    buffer.setBufferMetadataFrom(std::make_shared<Frame>(f));
    CHECK(buffer.getSequenceNum() == 9);
    CHECK(buffer.getTimestamp() == f.getTimestamp());
    CHECK(buffer.getTimestampDevice() == f.getTimestampDevice());
    CHECK(buffer.getTimestampSystem() == f.getTimestampSystem());
}

TEST_CASE("the transformation is valid when it has the size and the source size of the frame") {
    Frame f;
    f.setSourceSize(800, 600).setSize(800, 600);
    CHECK(f.validateTransformations());
    f.setSize(799, 600);
    CHECK_FALSE(f.validateTransformations());
    f.setSize(800, 599);
    CHECK_FALSE(f.validateTransformations());
    f.setSize(std::tuple(800u, 600u));
    CHECK(f.validateTransformations());
    f.sourceFb.width = 799;
    CHECK_FALSE(f.validateTransformations());
}
