#pragma once
// Three cameras in front of a textured scene, and the DynamicCalibration node that sees their images
#include <opencv2/calib3d.hpp>

#include "../../../helpers/fake_helpers.hpp"
using Control = dai::DynamicCalibrationControl;
using dai::node::DynamicCalibration;
constexpr int W = 320, H = 200, F = 200;      // Of the images, F: focal length
constexpr int TW = 450, TH = 280, TILE = 50;  // Of the textures: F pixels for each unit of X / Z
const std::vector<std::pair<std::string, Socket>> INPUTS = {{"left", Socket::CAM_B}, {"right", Socket::CAM_C}, {"rgb", Socket::CAM_A}};

template <auto Member, typename Tag>
struct Open {  // An explicit instantiation may name a private member: the test runs the loop of the node turn by turn
    friend auto open(Tag) {
        return Member;
    }
};
struct DoWork {
    friend auto open(DoWork);
};
struct OnStart {
    friend auto open(OnStart);
};
struct Initialize {
    friend auto open(Initialize);
};
struct Run {
    friend auto open(Run);
};
template struct Open<&DynamicCalibration::doWork, DoWork>;
template struct Open<&DynamicCalibration::onStart, OnStart>;
template struct Open<&DynamicCalibration::initializePipeline, Initialize>;
template struct Open<&DynamicCalibration::run, Run>;

struct Camera {  // A point p of the housing is at r * p + t in the camera, in meters
    cv::Matx33d k, r;
    cv::Vec3d t;
    dai::CameraModel model;
    std::vector<float> lens;
};
inline cv::Matx33d turn(Rand& r, double degrees) {                      // About a random axis
    const cv::Vec3d axis{r.real(-1, 1), r.real(-1, 1), r.real(-1, 1)};  // Braces keep the order of the random numbers on each compiler, parentheses do not
    cv::Matx33d m;
    cv::Rodrigues(axis * (degrees * CV_PI / 180 / cv::norm(axis)), m);
    return m;
}
inline double angle(const cv::Matx33d& a, const cv::Matx33d& b) {  // Degrees between two rotations
    cv::Vec3d v;
    cv::Rodrigues(a * b.t(), v);
    return cv::norm(v) * 180 / CV_PI;
}

struct Rig {
    std::map<Socket, Camera> cameras;
    std::vector<std::pair<double, std::array<cv::Mat, 2>>> planes;  // Distance, texture and mask, the far plane first
    explicit Rig(Rand& r, bool lenses = true) {
        for(const auto& [socket, x] : {std::pair{Socket::CAM_A, 0.03}, {Socket::CAM_B, 0.}, {Socket::CAM_C, 0.075}}) {  // On one line, as on an OAK
            const auto rotation = turn(r, 1);
            const cv::Matx33d k{r.real(190, 210), 0, r.real(150, 170), 0, r.real(210, 230), r.real(90, 110), 0, 0, 1};
            cameras[socket] = {k, rotation, rotation * cv::Vec3d(-x, 0, 0), dai::CameraModel::Perspective, {}};
        }
        if(lenses) {
            cameras[Socket::CAM_B].lens = {0.1f, 0.05f, 0.002f, -0.003f, 0.01f};
            cameras[Socket::CAM_C].lens = {0.4f, 0.05f, 0.01f, 0}, cameras[Socket::CAM_C].model = dai::CameraModel::Fisheye;
        }
        for(const double z : {2.0, 1.2, 0.6}) {
            cv::Mat texture(TH, TW, CV_32F, cv::Scalar(0)), mask(texture.size(), CV_8U, cv::Scalar(z == 2.0 ? 255 : 0)), layer;
            for(const int cell : {4, 8}) {
                cv::resize(randomImage(r, TW / cell, TH / cell), layer, texture.size(), 0, 0, cv::INTER_CUBIC);
                layer.convertTo(layer, CV_32F, 0.5);
                texture += layer;
            }
            texture.convertTo(texture, CV_8U);
            for(int y = 0; y < TH / TILE && z < 2; ++y) {  // Panels on a third of the tiles
                for(int x = (y + static_cast<int>(z)) % 3; x < TW / TILE; x += 3) mask(cv::Rect(TILE * x + 5, TILE * y + 5, TILE - 10, TILE - 10)) = 255;
            }
            planes.push_back({z, {texture, mask}});
        }
    }
    cv::Mat view(Socket socket) const {
        const auto& c = cameras.at(socket);
        const cv::Vec3d o = -(c.r.t() * c.t);
        cv::Mat image;
        for(const auto& [z, plane] : planes) {
            // Pixel p -> ray d = r^T k^-1 p -> point o * d.z + (z - o.z) d on the plane (times d.z) -> texture pixel
            const cv::Matx33d onPlane = cv::Matx33d(z - o[2], 0, o[0], 0, z - o[2], o[1], 0, 0, z);
            const cv::Matx33d h = cv::Matx33d(F, 0, TW / 2., 0, F, TH / 2., 0, 0, 1) * onPlane * c.r.t() * c.k.inv();
            cv::Mat layer, mask;
            cv::warpPerspective(plane[0], layer, h, {W, H}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
            cv::warpPerspective(plane[1], mask, h, {W, H}, cv::INTER_NEAREST | cv::WARP_INVERSE_MAP);
            layer.copyTo(image, mask);
        }
        if(c.lens.empty()) return image;
        std::vector<cv::Point2f> pixels, straight;
        for(int y = 0; y < H; ++y) {
            for(int x = 0; x < W; ++x) pixels.emplace_back(static_cast<float>(x), static_cast<float>(y));
        }
        if(c.model == dai::CameraModel::Fisheye)
            cv::fisheye::undistortPoints(pixels, straight, c.k, c.lens, cv::noArray(), c.k);
        else
            cv::undistortPoints(pixels, straight, c.k, c.lens, cv::noArray(), c.k, cv::TermCriteria(cv::TermCriteria::COUNT, 20, 0));
        cv::remap(image, image, cv::Mat(straight).reshape(2, H), cv::noArray(), cv::INTER_CUBIC);
        return image;
    }
    dai::CalibrationHandler calibration(bool housing = true) const {  // Chain A -> B -> C, centimeters
        dai::EepromData eeprom;
        const auto rows = [](const cv::Matx33d& m) {
            std::vector<std::vector<float>> v(3, std::vector<float>(3));
            for(int i = 0; i < 9; ++i) v[i / 3][i % 3] = static_cast<float>(m.val[i]);
            return v;
        };
        const auto& a = cameras.at(Socket::CAM_A);
        if(housing) eeprom.housingExtrinsics.toCameraSocket = Socket::CAM_A;
        eeprom.housingExtrinsics.rotationMatrix = rows(a.r);
        eeprom.housingExtrinsics.translation = {static_cast<float>(100 * a.t[0]), static_cast<float>(100 * a.t[1]), static_cast<float>(100 * a.t[2])};
        dai::CalibrationHandler c(eeprom);
        for(const auto& [socket, camera] : cameras) {
            c.setCameraIntrinsics(socket, rows(camera.k), W, H);
            c.setCameraType(socket, camera.model);
            c.setDistortionCoefficients(socket, camera.lens);
        }
        for(const auto& [from, to] : {std::pair{Socket::CAM_A, Socket::CAM_B}, {Socket::CAM_B, Socket::CAM_C}}) {
            const cv::Matx33d r = cameras.at(to).r * cameras.at(from).r.t();
            const cv::Vec3d t = 100 * (cameras.at(to).t - r * cameras.at(from).t);
            const std::vector<float> translation = {static_cast<float>(t[0]), static_cast<float>(t[1]), static_cast<float>(t[2])};
            c.setCameraExtrinsics(from, to, rows(r), translation, translation);
        }
        return c;
    }
    std::shared_ptr<dai::MessageGroup> images(size_t count = 2, bool color = false) const {
        auto group = std::make_shared<dai::MessageGroup>();
        for(size_t i = 0; i < count; ++i) {
            const auto& [name, socket] = INPUTS[i];
            const auto& c = cameras.at(socket);
            auto image = view(socket);
            if(color) cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
            auto f = frameOf(image, color ? dai::ImgFrame::Type::BGR888i : dai::ImgFrame::Type::GRAY8);
            f->setInstanceNum(static_cast<unsigned>(socket));
            f->setTimestamp({});  // The same time for all
            const Mat3 matrix = {{{static_cast<float>(c.k(0, 0)), 0, static_cast<float>(c.k(0, 2))},
                                  {0, static_cast<float>(c.k(1, 1)), static_cast<float>(c.k(1, 2))},
                                  {0, 0, 1}}};
            f->transformation = dai::ImgTransformation(W, H, matrix, c.model, c.lens);
            group->add(name, f);
        }
        return group;
    }
};
inline std::pair<cv::Matx33d, cv::Vec3d> poseOf(const dai::CalibrationHandler& c, Socket from, Socket to) {
    const auto m = c.getCameraExtrinsics(from, to);
    return {{m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]}, {m[0][3], m[1][3], m[2][3]}};
}
// Each camera turns about its own centre: CAM_C the other way than CAM_B, so their pair is wrong by 1 to 2 degrees. The centre of CAM_C turns about CAM_B
inline dai::CalibrationHandler knocked(Rand& r, Rig rig, double turned = 0, bool housing = true) {
    cv::Matx33d knock;
    for(auto& [socket, c] : rig.cameras) {
        knock = socket == Socket::CAM_C ? knock.t() : turn(r, r.real(0.5, 1));
        c.r = knock * c.r;
        c.t = knock * c.t;
    }
    auto& c = rig.cameras[Socket::CAM_C];
    const double a = r.real(0, 2 * CV_PI);
    cv::Matx33d m;
    cv::Rodrigues(cv::Vec3d(0, std::cos(a), std::sin(a)) * (turned * CV_PI / 180), m);  // Perpendicular to the baseline, which is the x axis
    c.t = c.r * m * c.r.t() * c.t;
    return rig.calibration(housing);
}

// In degrees. 0.04 is 0.15 px. A turn d about the vertical axis moves a point (x, y) = (X / Z, Y / Z) only by x * y * d across its epipolar line, below 0.3 d
// in most of the image, so the images show it much worse: over 2000 solutions of random scenes the largest error was 0.02 about x and z, and 0.11 about y
inline void checkRotation(const cv::Matx33d& r, const cv::Matx33d& expected) {
    cv::Vec3d error;
    cv::Rodrigues(r * expected.t(), error);
    error *= 180 / CV_PI;
    CAPTURE(error[0], error[1], error[2]);
    CHECK((std::abs(error[0]) < 0.04 && std::abs(error[1]) < 0.2 && std::abs(error[2]) < 0.04));
}
// Direction: the library keeps the baseline perpendicular to the optical axis, and the cameras of the rig are turned by 1 degree. 0.2: as for the rotation
inline void checkTruePose(const dai::DynamicCalibrationResult& result,
                          const dai::CalibrationHandler& truth,
                          Socket from = Socket::CAM_B,
                          Socket to = Socket::CAM_C) {
    CAPTURE(result.info, from, to);
    REQUIRE(result.calibrationData);
    const auto& data = *result.calibrationData;
    const auto [r, t] = poseOf(data.newCalibration, from, to);
    const auto [trueR, trueT] = poseOf(truth, from, to);
    checkRotation(r, trueR);
    CHECK(t.dot(trueT) > 0);
    CHECK(cv::norm(t.cross(trueT)) / cv::norm(t) / cv::norm(trueT) < std::sin(1.2 * CV_PI / 180));
    CHECK_THAT(cv::norm(t) / cv::norm(trueT), WithinAbs(1, 0.01));
    CHECK(data.dataConfidence > 0);
    // The reported change is the angle between the old and the new rotation. 0.02: three angles in place of one rotation vector, for up to 2 degrees
    const auto& change = data.calibrationDifference.pairwiseRotationDifference.at({Socket::CAM_B, Socket::CAM_C});
    const auto moved =
        angle(poseOf(data.currentCalibration, Socket::CAM_B, Socket::CAM_C).first, poseOf(data.newCalibration, Socket::CAM_B, Socket::CAM_C).first);
    CHECK_THAT(std::hypot(change[0], change[1], change[2]), WithinAbs(moved, 0.02 * moved + 1e-3));
    CHECK(std::equal(change.begin(), change.end(), data.calibrationDifference.rotationChange.begin()));
    if(moved > 0.5) CHECK(data.calibrationDifference.sampsonErrorNew < data.calibrationDifference.sampsonErrorCurrent);
}

struct Trace {
    std::vector<std::shared_ptr<dai::DynamicCalibrationResult>> results;
    std::vector<std::shared_ptr<dai::CoverageData>> coverages;
    std::vector<std::shared_ptr<dai::CalibrationMetrics>> metrics;
    size_t qualities = 0;
};
struct Driver {
    FakeCamera camera;
    std::optional<dai::Pipeline> pipeline;
    std::shared_ptr<DynamicCalibration> node;
    std::shared_ptr<dai::MessageGroup> images;
    std::shared_ptr<dai::MessageQueue> results, coverages, metrics, qualities;
    std::chrono::steady_clock::time_point previous = std::chrono::steady_clock::now() - 1h;
    int64_t steps = 0;
    Driver(
        const std::shared_ptr<dai::MessageGroup>& images,
        const std::optional<dai::CalibrationHandler>& factory,
        const dai::CalibrationHandler& start,
        const std::function<void(Driver&)>& setup = [](Driver&) {},
        XLinkPlatform_t platform = X_LINK_RVC4)
        : camera(platform), images(images) {
        std::vector<dai::CameraFeatures> sensors;
        for(const auto& input : INPUTS) sensors.push_back(FakeCamera::sensor(input.second, dai::CameraSensorType::MONO, {{W, H}}));
        camera.on("getConnectedCameraFeatures", sensors);
        camera.setCalibration(start);
        camera.on("readFromEepromFactory", nlohmann::json::array({factory.has_value(), "No factory calibration", factory.value_or(start).getEepromData()}));
        for(const auto* call : {"setCalibration", "storeToEeprom"}) camera.on(call, nlohmann::json::array({true, ""}));
        pipeline.emplace(std::make_shared<dai::Device>(camera.info()));
        node = pipeline->create<DynamicCalibration>();
        setup(*this);
        results = node->calibrationOutput.createOutputQueue();
        coverages = node->coverageOutput.createOutputQueue();
        metrics = node->metricsOutput.createOutputQueue();
        qualities = node->qualityOutput.createOutputQueue();
        ((*node).*open(OnStart()))();
        node->syncInput.send(images);
        ((*node).*open(Run()))();  // Without a thread: the start of the node, and no turn of its loop
    }
    std::vector<std::string> calls(const std::string& name) const {  // The names of the calibrations that the device got
        std::vector<std::string> names;
        for(const auto& call : camera.calls(name)) names.push_back(call.args.at(0).at("boardName"));
        return names;
    }
    Trace step(const std::shared_ptr<Control>& command = nullptr) {  // One turn of the main loop of the node, with one new pair of images
        ++steps;
        for(auto& [name, image] : *images) std::static_pointer_cast<dai::ImgFrame>(image)->setTimestamp(std::chrono::steady_clock::time_point(steps * 1s));
        node->syncInput.tryGetAll<dai::MessageGroup>();
        node->syncInput.send(std::make_shared<dai::MessageGroup>(*images));  // A copy: get() adds a missing name
        if(command) {
            command->setSequenceNum(steps), command->setTimestamp(previous), command->setTimestampDevice(previous + 1s);
            auto received = command;  // LIBNOP: as over the link to a node on the device
            for(const auto type : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK}) {
                const auto copy = std::make_shared<Control>();
                REQUIRE(dai::utility::deserialize(dai::utility::serialize(*received, type), *copy, type));
                // The fields without an effect on the node. The tests see the effect of the others
                CHECK(copy->getSequenceNum() == command->getSequenceNum());
                CHECK(copy->getTimestamp() == command->getTimestamp());
                CHECK(copy->getTimestampDevice() == command->getTimestampDevice());
                if(const auto* start = std::get_if<Control::Commands::StartCalibration>(&command->command))
                    CHECK(std::get<Control::Commands::StartCalibration>(copy->command).calibrationPeriod == start->calibrationPeriod);
                if(const auto* quality = std::get_if<Control::Commands::CalibrationQuality>(&command->command))
                    CHECK(std::get<Control::Commands::CalibrationQuality>(copy->command).force == quality->force);
                received = copy;
            }
            node->inputControl.send(received);
        }
        ((*node).*open(DoWork()))(previous);
        return {results->tryGetAll<dai::DynamicCalibrationResult>(),
                coverages->tryGetAll<dai::CoverageData>(),
                metrics->tryGetAll<dai::CalibrationMetrics>(),
                qualities->tryGetAll<dai::CalibrationQuality>().size()};
    }
};
