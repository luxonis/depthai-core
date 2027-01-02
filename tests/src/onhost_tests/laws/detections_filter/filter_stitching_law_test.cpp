#include "filter_model.hpp"

TEST_CASE("the box of an object encloses the pixels of this object in the picture of the Stitching node") {
    const auto surface = GENERATE(dai::CameraModel::Perspective, dai::CameraModel::Cylindrical, dai::CameraModel::Equirectangular);
    Rand r(seeds(3));
    CAPTURE(dai::toString(surface));
    HostPipeline p;
    auto stitching = p.create<dai::node::Stitching>()->build(2);
    stitching->setCameraModel(surface);
    stitching->setUseInputCalibration(true);
    stitching->setSeamFinder(dai::node::Stitching::SeamFinder::NONE);
    auto filter = p.create<dai::node::ImgDetectionsFilter>();
    stitching->out.link(filter->inputReference);
    auto picture = stitching->out.createOutputQueue();
    auto out = filter->out.createOutputQueue();
    std::vector<std::shared_ptr<dai::InputQueue>> images;
    for(const char* name : {"input0", "input1"}) {
        images.push_back(stitching->inputs[name].createInputQueue());
        filter->inputs[name].createInputQueue();
    }
    p.start();

    Round round;
    for(int i = 0; i < 2; ++i) {
        const double yaw = (i ? 1 : -1) * r.real(.45, .5), pitch = r.real(-.15, .15);
        auto e = pose(yaw, pitch, r.real(-.2, .2));
        e.toDeviceId = "rig";
        const float fx = static_cast<float>(r.real(640, 740)), cx = static_cast<float>(r.real(300, 340)), fy = static_cast<float>(r.real(640, 740)),
                    cy = static_cast<float>(r.real(180, 220));
        const View camera(640, 400, {{{fx, 0, cx}, {0, fy, cy}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, e);
        const int x = r.integer(120, 250), y = r.integer(60, 150), w = r.integer(60, 250);
        const cv::Rect area(x, y, w, r.integer(60, 180));
        cv::Mat pixels(400, 640, CV_8UC3, cv::Scalar(0, 0, 0));
        cv::rectangle(pixels, area, i ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), cv::FILLED);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::BGR888i);
        frame->setTransformation(camera);
        frame->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(10)));
        images[i]->send(frame);
        dai::ImgDetection d;
        d.label = i;
        d.setBoundingBox({dai::Rect(area.x / 640.f, area.y / 400.f, area.width / 640.f, area.height / 400.f, true)});
        round.push_back(std::make_shared<dai::ImgDetections>());
        round.back()->setTransformation(camera);
        round.back()->detections = {d};
    }
    bool timedOut = false;
    const auto panorama = picture->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE(panorama != nullptr);
    REQUIRE(soon([&] { return filter->inputReference.getSize() > 0; }));
    for(int i = 0; i < 2; ++i) filter->inputs[i ? "input1" : "input0"].send(round[i]);
    const auto got = out->get<dai::ImgDetections>(std::chrono::seconds(20), timedOut);
    REQUIRE(got != nullptr);
    REQUIRE(got->transformation->isEqualTransformation(panorama->getTransformation()));
    REQUIRE(got->detections.size() == 2);
    const auto pixels = panorama->getCvFrame();
    for(int i = 0; i < 2; ++i) {
        CAPTURE(i);
        const auto b = pixelBox(got->detections[i], got->transformation->getSize());
        const double a = b.angle * std::acos(-1.0) / 180;
        int count = 0;
        std::array<double, 4> sides{-1e9, -1e9, -1e9, -1e9};
        for(int y = 0; y < pixels.rows; ++y) {
            for(int x = 0; x < pixels.cols; ++x) {
                if(pixels.at<cv::Vec3b>(y, x)[i ? 1 : 2] < 128) continue;
                ++count;
                const double dx = x + .5 - b.x, dy = y + .5 - b.y, u = dx * std::cos(a) + dy * std::sin(a), v = dy * std::cos(a) - dx * std::sin(a);
                sides = {std::max(sides[0], -u - b.w / 2), std::max(sides[1], u - b.w / 2), std::max(sides[2], -v - b.h / 2), std::max(sides[3], v - b.h / 2)};
            }
        }
        REQUIRE(count > 500);
        CAPTURE(sides[0], sides[1], sides[2], sides[3]);
        for(const double s : sides) REQUIRE_THAT(s, WithinAbs(0, 1.5));
    }
}
