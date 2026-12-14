#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <depthai/depthai.hpp>
#include <memory>
#include <opencv2/imgproc.hpp>
#include <thread>
#include <vector>

using namespace dai;
using beta::MultiDeviceCalibrationControl;
using beta::MultiDeviceCalibrationResult;
using Method = beta::node::MultiDeviceCalibration::Method;

namespace {

constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
constexpr float FOCAL = 800.0f;
constexpr double BASELINE_M = 0.075;

using Vec = std::array<double, 3>;
using Mat3 = std::array<Vec, 3>;

Vec rotate(const Mat3& r, const Vec& v) {
    return {
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2], r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2], r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2]};
}

// A closed room about 2.5 m deep, every surface covered in random texture.
class Room {
   public:
    Room() {
        cv::RNG rng(1);
        for(auto& texture : textures) {
            texture = cv::Mat(2048, 2048, CV_8U);
            rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
            cv::GaussianBlur(texture, texture, cv::Size(0, 0), 2.0);
            cv::normalize(texture, texture, 0, 255, cv::NORM_MINMAX);
        }
    }

    // Image of a pinhole camera at center with camera-to-world rotation.
    cv::Mat render(const Mat3& rotation, const Vec& center) const {
        static const std::array<std::pair<int, double>, 6> planes = {{{2, 2.5}, {2, -2.0}, {1, 0.9}, {1, -1.2}, {0, -1.8}, {0, 2.0}}};
        cv::Mat image(HEIGHT, WIDTH, CV_8U);
        for(int y = 0; y < HEIGHT; ++y) {
            for(int x = 0; x < WIDTH; ++x) {
                const Vec d = rotate(rotation, {(x - WIDTH / 2.0) / FOCAL, (y - HEIGHT / 2.0) / FOCAL, 1.0});
                double nearest = 1e9;
                int hit = 0;
                for(int p = 0; p < 6; ++p) {
                    const double t = (planes[p].second - center[planes[p].first]) / d[planes[p].first];
                    if(t > 1e-6 && t < nearest) {
                        nearest = t;
                        hit = p;
                    }
                }
                const int axis = planes[hit].first;
                const auto texel = [&](int k) { return static_cast<int>(std::floor((center[k] + nearest * d[k]) * 300.0)) & 2047; };
                image.at<uint8_t>(y, x) = textures[hit].at<uint8_t>(texel((axis + 2) % 3), texel((axis + 1) % 3));
            }
        }
        return image;
    }

   private:
    std::array<cv::Mat, 6> textures;
};

// Sends one still image as a 30 fps stream; frames with the same sequence number share a timestamp.
class StillCamera : public NodeCRTP<node::ThreadedHostNode, StillCamera> {
   public:
    constexpr static const char* NAME = "StillCamera";
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};
    cv::Mat image;
    std::chrono::steady_clock::time_point start;

    void run() override {
        const std::array<std::array<float, 3>, 3> K = {{{FOCAL, 0.0f, WIDTH / 2.0f}, {0.0f, FOCAL, HEIGHT / 2.0f}, {0.0f, 0.0f, 1.0f}}};
        for(int64_t sequence = 0; mainLoop(); ++sequence) {
            auto frame = std::make_shared<ImgFrame>();
            frame->setCvFrame(image, ImgFrame::Type::GRAY8);
            frame->setTransformation(ImgTransformation(WIDTH, HEIGHT, K));
            frame->setSequenceNum(sequence);
            frame->setTimestamp(start + std::chrono::milliseconds(33) * sequence);
            out.send(frame);
            std::this_thread::sleep_for(std::chrono::milliseconds(33));
        }
    }
};

CalibrationHandler stereoCalibration() {
    const std::vector<std::vector<float>> K = {{FOCAL, 0.0f, WIDTH / 2.0f}, {0.0f, FOCAL, HEIGHT / 2.0f}, {0.0f, 0.0f, 1.0f}};
    CalibrationHandler calibration;
    for(const auto socket : {CameraBoardSocket::CAM_B, CameraBoardSocket::CAM_C}) {
        calibration.setCameraIntrinsics(socket, K, WIDTH, HEIGHT);
        calibration.setDistortionCoefficients(socket, std::vector<float>(14, 0.0f));
    }
    // right -> left, so the left camera is the calibration origin
    calibration.setCameraExtrinsics(
        CameraBoardSocket::CAM_C, CameraBoardSocket::CAM_B, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {static_cast<float>(BASELINE_M * 100.0), 0, 0});
    return calibration;
}

struct Device {
    std::string id;
    Mat3 rotation;  // camera to world
    Vec center;
};

// A rough distance between two devices, in metres.
struct Hint {
    std::string a, b;
    double meters;
};

// Runs the node on still stereo devices in the room; returns its result.
std::shared_ptr<MultiDeviceCalibrationResult> calibrate(const std::vector<Device>& devices, bool stereoPairs, const std::vector<Hint>& hints = {}) {
    const Room room;
    Pipeline pipeline(false);
    auto node = pipeline.create<beta::node::MultiDeviceCalibration>();
    node->setMethod(Method::STEREO_REGISTRATION);
    node->setSampleCount(3);
    const auto start = std::chrono::steady_clock::now();
    for(const auto& hint : hints) node->setApproximateDistance(hint.a, hint.b, static_cast<float>(hint.meters), 0.3f, LengthUnit::METER);
    for(const auto& device : devices) {
        for(const auto& [socket, offset] : {std::pair{CameraBoardSocket::CAM_B, 0.0}, std::pair{CameraBoardSocket::CAM_C, BASELINE_M}}) {
            auto camera = pipeline.create<StillCamera>();
            const Vec right = rotate(device.rotation, {offset, 0.0, 0.0});
            camera->image = room.render(device.rotation, {device.center[0] + right[0], device.center[1] + right[1], device.center[2] + right[2]});
            camera->start = start;
            node->addCamera(device.id, socket, camera->out);
        }
        node->setDeviceCalibration(device.id, stereoCalibration());
        if(stereoPairs) node->setStereoPair(device.id, CameraBoardSocket::CAM_B, CameraBoardSocket::CAM_C);
    }
    auto results = node->calibrationOutput.createOutputQueue();
    auto control = node->inputControl.createInputQueue();
    pipeline.start();
    control->send(MultiDeviceCalibrationControl::start());
    bool timedOut = false;
    auto result = results->get<MultiDeviceCalibrationResult>(std::chrono::seconds(240), timedOut);
    pipeline.stop();
    pipeline.wait();
    REQUIRE_FALSE(timedOut);
    return result;
}

const Device REFERENCE{"device-a", {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}, {0.0, 0.0, 0.0}};
// beside the reference, turned 25 degrees inwards
const Device OTHER{"device-b", {{{std::cos(-0.4363), 0, std::sin(-0.4363)}, {0, 1, 0}, {-std::sin(-0.4363), 0, std::cos(-0.4363)}}}, {0.5, 0.05, 0.2}};
// A chain: device-c looks away from the reference camera and overlaps only device-m.
const Device MIDDLE{"device-m", {{{std::cos(-0.7854), 0, std::sin(-0.7854)}, {0, 1, 0}, {-std::sin(-0.7854), 0, std::cos(-0.7854)}}}, {0.4, 0.0, 0.3}};
const Device THIRD{"device-c", {{{std::cos(-1.6581), 0, std::sin(-1.6581)}, {0, 1, 0}, {-std::sin(-1.6581), 0, std::cos(-1.6581)}}}, {0.6, -0.05, 0.9}};

double distance(const Device& a, const Device& b) {
    return std::hypot(a.center[0] - b.center[0], a.center[1] - b.center[1], a.center[2] - b.center[2]);
}

// The edge of the device must be its camera-to-world pose: the reference camera is the world.
void checkEdge(const MultiDeviceCalibrationResult& result, const Device& device) {
    REQUIRE(result.graph.has_value());
    const auto edge = std::find_if(result.graph->begin(), result.graph->end(), [&](const auto& e) { return e.fromDeviceId == device.id; });
    REQUIRE(edge != result.graph->end());
    REQUIRE(edge->extrinsics.toDeviceId == REFERENCE.id);
    const auto translation = edge->extrinsics.getTranslationVector(false, LengthUnit::METER);
    for(int k = 0; k < 3; ++k) {
        CHECK(translation[k] == Catch::Approx(device.center[k]).margin(0.005));
        for(int c = 0; c < 3; ++c) CHECK(edge->extrinsics.rotationMatrix[k][c] == Catch::Approx(device.rotation[k][c]).margin(0.004));
    }
}

}  // namespace

TEST_CASE("Multi-device calibration STEREO_REGISTRATION recovers the pose of a second stereo device") {
    const auto result = calibrate({REFERENCE, OTHER}, true);

    INFO(result->info);
    REQUIRE(result->passed);
    REQUIRE(result->graph->size() == 1);
    checkEdge(*result, OTHER);
    CHECK(result->dataConfidence > 0.5);
}

TEST_CASE("Multi-device calibration STEREO_REGISTRATION places a device that overlaps only another device") {
    const auto result = calibrate({REFERENCE, MIDDLE, THIRD}, true, {{REFERENCE.id, THIRD.id, distance(REFERENCE, THIRD) + 0.1}});

    INFO(result->info);
    REQUIRE(result->passed);
    REQUIRE(result->graph->size() == 2);
    checkEdge(*result, MIDDLE);
    checkEdge(*result, THIRD);
}

TEST_CASE("Multi-device calibration STEREO_REGISTRATION refuses a chained pose that contradicts the approximate distance") {
    // device-c is placed through device-m, so only the jointly solved poses can contradict the distance to device-c
    const auto result = calibrate({REFERENCE, MIDDLE, THIRD}, true, {{REFERENCE.id, THIRD.id, distance(REFERENCE, THIRD) + 1.0}});

    REQUIRE_FALSE(result->passed);
    REQUIRE_THAT(result->info, Catch::Matchers::ContainsSubstring("No device pose passed"));
}

TEST_CASE("Multi-device calibration STEREO_REGISTRATION refuses a pose that contradicts the approximate distance") {
    const auto result = calibrate({REFERENCE, OTHER}, true, {{OTHER.id, REFERENCE.id, distance(REFERENCE, OTHER) + 1.0}});

    REQUIRE_FALSE(result->passed);
    REQUIRE_THAT(result->info, Catch::Matchers::ContainsSubstring("No device pose passed"));
}

TEST_CASE("Multi-device calibration STEREO_REGISTRATION refuses an approximate distance to a device without cameras") {
    const auto result = calibrate({REFERENCE, OTHER}, true, {{REFERENCE.id, "device-z", 1.0}});

    REQUIRE_FALSE(result->passed);
    REQUIRE_THAT(result->info, Catch::Matchers::ContainsSubstring("approximate-distance devices must both have registered cameras"));
}

TEST_CASE("Multi-device calibration STEREO_REGISTRATION needs a stereo pair on every device") {
    const auto result = calibrate({REFERENCE, OTHER}, false);

    REQUIRE_FALSE(result->passed);
    REQUIRE_THAT(result->info, Catch::Matchers::ContainsSubstring("setStereoPair"));
}

TEST_CASE("Multi-device calibration validates the approximate distance") {
    Pipeline pipeline(false);
    auto node = pipeline.create<beta::node::MultiDeviceCalibration>();

    REQUIRE(node->getMethod() == Method::FEATURE_GRAPH);
    node->setMethod(Method::STEREO_REGISTRATION);
    REQUIRE(node->getMethod() == Method::STEREO_REGISTRATION);
    REQUIRE_NOTHROW(node->setApproximateDistance("device-a", "device-b", 60.0f, 30.0f));
    REQUIRE_THROWS_AS(node->setApproximateDistance("device-a", "device-a", 60.0f, 30.0f), std::runtime_error);
    REQUIRE_THROWS_AS(node->setApproximateDistance("device-a", "device-b", 0.0f, 30.0f), std::runtime_error);
    REQUIRE_THROWS_AS(node->setApproximateDistance("device-a", "device-b", 60.0f, 0.0f), std::runtime_error);
}
