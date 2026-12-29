#include <depthai/pipeline/node/AprilTag.hpp>

#include "../../../helpers/law_test.hpp"
#include "../../../helpers/rss.hpp"
using Type = dai::ImgFrame::Type;
using Family = dai::AprilTagConfig::Family;

namespace {

struct Detector {
    HostPipeline p;
    std::shared_ptr<dai::node::AprilTag> node = p.create<dai::node::AprilTag>();
    std::shared_ptr<dai::InputQueue> image = node->inputImage.createInputQueue(), config = node->inputConfig.createInputQueue();
    std::shared_ptr<dai::MessageQueue> out = node->out.createOutputQueue(), passthrough = node->passthroughInputImage.createOutputQueue();
    explicit Detector(bool wait = false) {
        node->setWaitForConfigInput(wait);
        node->initialConfig->quadDecimate = 1;
        p.start();
    }
    void configure(const std::function<void(dai::AprilTagConfig&)>& change) {
        const auto message = std::make_shared<dai::AprilTagConfig>(*node->initialConfig);
        change(*message);
        config->send(message);
    }
    std::shared_ptr<dai::ImgFrame> passed() {
        bool timedOut = false;
        const auto frame = passthrough->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        REQUIRE(frame != nullptr);
        return frame;
    }
    std::vector<dai::AprilTag> detect(const std::shared_ptr<dai::ImgFrame>& f) {
        image->send(f);
        return result(f);
    }
    std::vector<dai::AprilTag> result(const std::shared_ptr<dai::ImgFrame>& f) {
        bool timedOut = false;
        const auto tags = out->get<dai::AprilTags>(std::chrono::seconds(10), timedOut);
        REQUIRE(tags != nullptr);
        CHECK(tags->getSequenceNum() == f->getSequenceNum());
        REQUIRE(tags->transformation);
        CHECK(tags->transformation->isEqualTransformation(f->transformation));
        return tags->aprilTags;
    }
};

cv::Mat drawTag(const cv::Matx23d& m, cv::Size size) {  // m: cells of the tag to pixels; the black border is the square 0..8
    const uint64_t id0 = 0xd5d628584;                   // Tag 36h11 id 0, row by row, 1 is white (AprilTag 2, tag36h11.c)
    cv::Mat tag(10, 10, CV_8U, 255), big, out;          // One cell of white margin
    tag(cv::Rect(1, 1, 8, 8)) = 0;
    for(int i = 0; i < 36; ++i)
        if(id0 >> (35 - i) & 1) tag.at<uint8_t>(2 + i / 6, 2 + i % 6) = 255;
    cv::resize(tag, tag, {}, 32, 32, cv::INTER_NEAREST);
    // 8 samples in each pixel. warpAffine uses pixel centres: x_big + 0.5 = 8 * m * ((x_tag + 0.5) / 32 - 1)
    const cv::Matx33d toCells(1 / 32., 0, 0.5 / 32 - 1, 0, 1 / 32., 0.5 / 32 - 1, 0, 0, 1);
    cv::Matx23d a = 8 * m * toCells;
    a(0, 2) -= 0.5, a(1, 2) -= 0.5;
    cv::warpAffine(tag, big, a, size * 8, cv::INTER_NEAREST, cv::BORDER_CONSTANT, 255);
    cv::resize(big, out, size, 0, 0, cv::INTER_AREA);
    return out;
}

std::shared_ptr<dai::ImgFrame> store(const cv::Mat& gray, Type type, int padding, int offset) {
    cv::Mat pixels = gray;
    if(type == Type::BGR888i) cv::cvtColor(gray, pixels, cv::COLOR_GRAY2BGR);
    const size_t row = pixels.cols * pixels.elemSize(), stride = row + padding;
    std::vector<uint8_t> bytes(offset + stride * pixels.rows * (type == Type::NV12 ? 3 : 2) / 2, 128);
    for(int y = 0; y < pixels.rows; ++y) std::copy_n(pixels.ptr(y), row, bytes.begin() + offset + y * stride);
    auto f = std::make_shared<dai::ImgFrame>();
    f->setSize(gray.cols, gray.rows).setType(type).setStride(stride);
    f->fb.p1Offset = offset;
    f->setData(bytes);
    f->setSequenceNum(42);
    f->transformation = dai::ImgTransformation(gray.cols, gray.rows);
    return f;
}

std::shared_ptr<dai::ImgFrame> upright(const cv::Matx23d& m = {12, 0, 100, 0, 12, 70}) {
    return store(drawTag(m, {320, 240}), Type::GRAY8, 0, 0);
}
void blind(dai::AprilTagConfig& c) {
    c.quadThresholds.minClusterPixels = 1'000'000;
}

}  // namespace

TEST_CASE("AprilTag finds a drawn tag with its id and its corners in order, for each storage of the image") {
    Rand r(1);
    Detector detector;
    for(auto type : {Type::GRAY8, Type::RAW8, Type::NV12}) {
        CHECK(detector.detect(store(cv::Mat(16, 24, CV_8U, 255), type, 7, 13)).empty());
        detector.passed();
    }
    for(int pose = 0; pose < 10; ++pose) {
        const double cell = r.real(8, 16), angle = r.real(-CV_PI, CV_PI), c = cell * cos(angle), s = cell * sin(angle);
        const double x = 160 + r.real(-20, 20), y = 120 + r.real(-5, 5);  // The centre of the tag
        const cv::Matx23d m(c, -s, x - 4 * (c - s), s, c, y - 4 * (s + c));
        const cv::Mat gray = drawTag(m, {320, 240});
        std::vector<dai::AprilTag> first;
        for(auto [type, padding, offset] :
            {std::tuple{Type::GRAY8, 0, 0}, {Type::GRAY8, 7, 13}, {Type::RAW8, 7, 13}, {Type::NV12, 64, 0}, {Type::BGR888i, 0, 0}, {Type::BGR888i, 6, 0}}) {
            CAPTURE(pose, cell, angle, type, padding, offset);
            const auto frame = store(gray, type, padding, offset);
            const std::vector<uint8_t> before(frame->getData().begin(), frame->getData().end());
            const auto tags = detector.detect(frame);
            const auto passed = detector.passed();
            CHECK(std::vector<uint8_t>(passed->getData().begin(), passed->getData().end()) == before);
            REQUIRE(tags.size() == 1);
            CHECK(tags[0].id == 0);
            CHECK(tags[0].hamming == 0);
            const std::array corners = {tags[0].topLeft, tags[0].topRight, tags[0].bottomRight, tags[0].bottomLeft};
            for(int i = 0; i < 4; ++i) {
                const auto truth = m * cv::Vec3d(i == 1 || i == 2 ? 8 : 0, i >= 2 ? 8 : 0, 1);
                CHECK(dist(corners[i], dai::Point2f(float(truth[0]), float(truth[1]))) < 0.25f);  // Measured: up to 0.13 pixel
            }
            if(first.empty()) first = tags;
            CHECK(dist(first[0].topLeft, tags[0].topLeft) == 0);
        }
    }
}

TEST_CASE("each image waits for its config when the user wants that, and else a new config is valid from a later image") {
    const auto frame = upright();
    Detector waiting(true);
    waiting.image->send(frame), waiting.image->send(frame);
    waiting.configure(blind), waiting.configure([](auto&) {});
    CHECK(waiting.result(frame).empty());
    CHECK(waiting.result(frame).size() == 1);

    Detector free;
    CHECK(free.detect(frame).size() == 1);
    const auto config = std::make_shared<dai::AprilTagConfig>(*free.node->initialConfig);
    blind(*config);
    free.node->inputConfig.send(config);
    free.detect(frame);  // The node can wait for this image already, with the old config
    CHECK(free.detect(frame).empty());
}

TEST_CASE("a tag with an angle below criticalDegree is rejected") {
    Detector detector(true);
    Rand r(1);
    for(int i = 0; i < 5; ++i) {
        const double angle = r.real(40, 80), x = 12 * std::cos(angle * CV_PI / 180), y = 12 * std::sin(angle * CV_PI / 180);
        const auto frame = upright({12, x, 60, 0, y, 60});
        for(double difference : {-1., 1.}) {  // The detector measures the angle with an error of up to about 0.4 degrees
            CAPTURE(angle, difference);
            detector.configure([&](auto& c) { c.quadThresholds.criticalDegree = static_cast<float>(angle + difference); });
            CHECK(detector.detect(frame).size() == size_t(difference < 0));
        }
    }
}

#ifdef __linux__
TEST_CASE("a new tag family replaces the decoder of the old one in memory") {
    if(dai::test::sanitized) SKIP("a sanitizer keeps freed memory");
    const auto frame = upright();
    Detector detector(true);
    long before = 0;
    for(int i = 0; i < 10; ++i) {
        detector.configure([=](auto& c) { c.family = i % 2 ? Family::TAG_36H11 : Family::TAG_16H5; });
        CHECK(detector.detect(frame).size() == size_t(i % 2));
        if(i == 3) before = dai::test::rssAnonMiB();
    }
    CHECK(dai::test::rssAnonMiB() < before + 40);  // The decoder of 36h11 has 36 MB
}
#endif
