#include "../../../helpers/law_test.hpp"
#include "../../pipeline/node/img_detections_filter_test_harness.hpp"
using namespace filtertest;
using Socket = dai::CameraBoardSocket;

TEST_CASE("two cameras can be compared when they are on the same device and one of them has no socket or both have the same") {
    const auto on = [](dai::ImgTransformation t, Socket socket, const std::string& device) {
        auto e = t.getExtrinsics();
        e.toCameraSocket = socket, e.toDeviceId = device;
        return t.setExtrinsics(e);
    };
    for(const auto from : {Socket::AUTO, Socket::CAM_A, Socket::CAM_B})
        for(const auto to : {Socket::AUTO, Socket::CAM_A, Socket::CAM_B})
            for(const std::string device : {"one", "two"})
                for(const int count : {0, 1}) {  // A message without detections has a camera too
                    CAPTURE(int(from), int(to), device, count);
                    FilterSettings settings;
                    settings.reference = on(cropped(transformation(), 8, 0, 256, 256), to, device);
                    FilterHarness h(settings);
                    h.node->setLogLevel(dai::LogLevel::OFF);
                    h.pipeline.start();
                    h.send(message(on(transformation(), from, "one"), std::vector<ExpectedDetection>(count, {100, 100, 64, 64})));
                    if(device == "one" && (from == Socket::AUTO || to == Socket::AUTO || from == to))
                        CHECK(int(h.receive()->detections.size()) == count);
                    else
                        CHECK_THROWS_AS(h.receive(), dai::MessageQueue::QueueException);
                    h.pipeline.stop();
                    h.pipeline.wait();  // The thread of the stopped node must not release the pipeline
                }
}

TEST_CASE("a box stays when the centre of a visible pixel is in it or on its border") {
    FilterSettings settings;
    settings.reference = transformation(8, 4);
    FilterHarness h(settings);
    h.linkMask();
    h.pipeline.start();
    const auto kept = [&](float x0, float y0, float x1, float y1, bool all = false) {
        cv::Mat visible(4, 8, CV_8U, cv::Scalar(all ? 1 : 0));
        visible.at<uint8_t>(1, 2) = 1;  // Its centre is (2.5, 1.5)
        const auto mask = frameOf(visible);
        mask->transformation = *settings.reference;
        h.sendMask(mask);
        h.send(message(*settings.reference, {{(x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0}}));
        return h.receive()->detections.size() == 1;
    };
    CHECK((kept(2, 1, 3, 2) && kept(0, 0, 8, 4) && !kept(3, 1, 8, 4) && !kept(2, 2, 8, 4)));
    CHECK((kept(2.5f, 1, 4, 2) && kept(1, 1, 2.5f, 2) && kept(2, 1.5f, 3, 3) && kept(2, 0, 3, 1.5f)));
    CHECK((!kept(2.5f, 0, 2.5f, 4, true) && !kept(0, 1.5f, 8, 1.5f, true) && !kept(-4, 0, 0, 4, true)));  // Boxes without an area in the picture
}
