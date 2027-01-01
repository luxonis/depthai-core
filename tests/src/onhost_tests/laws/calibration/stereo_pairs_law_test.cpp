#include "../../../helpers/fake_camera.hpp"
#include "rig.hpp"
using Calib = dai::CalibrationHandler;
using Sensor = dai::CameraSensorType;
using dai::StereoPair;

namespace {
struct Camera {
    FakeCamera camera;
    dai::Device device{camera.info()};
    std::vector<StereoPair> pairs(const Calib& calib, const std::vector<dai::CameraFeatures>& sensors) {
        camera.setCalibration(calib);
        camera.on("getConnectedCameraFeatures", sensors);
        return device.getStereoPairs();
    }
};
dai::CameraFeatures sensor(S socket, const std::string& name, Sensor type = Sensor::MONO) {
    dai::CameraFeatures f;
    f.socket = socket, f.sensorName = name, f.supportedTypes = {type};
    return f;
}
void setLens(Calib& c, S socket, double focalLength) {
    const float f = static_cast<float>(focalLength);
    c.setCameraIntrinsics(socket, {{f, 0, 640}, {0, f, 400}, {0, 0, 1}}, 1280, 800);
}
struct Rig {
    Calib calib;
    std::vector<dai::CameraFeatures> sensors;
    std::vector<StereoPair> expected;
    std::map<S, D4> pose;

    void add(S socket, const std::string& name, double focalLength, Sensor type, const D4& place, S parent) {
        pose[socket] = place;
        sensors.push_back(sensor(socket, name, type));
        setLens(calib, socket, focalLength);
        const D4 t = pose.at(parent == S::AUTO ? socket : parent).inv() * place;
        calib.setCameraExtrinsics(socket, parent, rotationOf(t), translationOf(t));
    }
    Rig(Rand& r, unsigned forced) {
        enum { PARALLEL, DEEP, TURNED };
        enum { NONE, OTHER_SENSOR, THERMAL };
        add(S::CAM_A, "root", 1000, Sensor::COLOR, D4::eye(), S::AUTO);
        std::vector<S> parents = {S::CAM_A};
        const int count = forced % 5 == 0 ? 1 : r.integer(1, 3);
        for(int p = 0; p < count; ++p) {
            const double yaw = r.real(0, 2 * CV_PI), pitch = r.real(-1, 1), baseline = r.real(2, 20), roll = r.real(-0.08, 0.08);
            const cv::Vec3d forward(std::sin(yaw) * std::cos(pitch), std::sin(pitch), std::cos(yaw) * std::cos(pitch));
            const cv::Vec3d down = cv::normalize(cv::Vec3d(0, 1, 0) - forward[1] * forward), right = down.cross(forward);
            const bool vertical = (p == 0 ? forced / 18 % 2 : r.g() % 2) == 1, ownTree = r.integer(0, 3) == 0;
            const cv::Vec3d side = vertical ? down : right, at{r.real(-50, 50), r.real(-50, 50), r.real(-50, 50)};
            const double upsideDown = ownTree ? 0 : CV_PI * r.integer(0, 1);
            const std::array<double, 2> f = {r.real(400, 2000), r.real(400, 2000)};
            const unsigned combination = p == 0 ? forced : r.g();
            const unsigned limit = combination % 3, fault = combination / 3 % 3;
            const bool outside = combination / 9 % 2 == 1;
            const double load = outside ? 1.1 : 0.9, narrowHalfFov = std::atan(640 / std::max(f[0], f[1]));
            const double depth = limit == DEEP ? load * baseline * std::cos(roll) : 0, angle = limit == TURNED ? load * narrowHalfFov : 0;
            D4 look = D4::eye();
            for(int i = 0; i < 3; ++i) look(i, 0) = right[i], look(i, 1) = down[i], look(i, 2) = forward[i];
            look = look * rigid({0, 0, upsideDown + roll}, {});
            const std::array<D4, 2> places = {rigid({}, at) * look, rigid(side * angle, at + baseline * side + depth * forward) * look};
            const std::array<S, 2> sockets = {static_cast<S>(1 + 2 * p), static_cast<S>(2 + 2 * p)};
            const S parent = ownTree ? S::AUTO : parents[r.g() % parents.size()];
            for(const size_t i : r.integer(0, 1) ? std::array<size_t, 2>{0, 1} : std::array<size_t, 2>{1, 0}) {
                const bool second = pose.count(sockets[1 - i]) > 0;
                const std::string name = (i == 1 && fault == OTHER_SENSOR ? "other" : "sensor") + std::to_string(p);
                const auto type = i == 1 && fault == THERMAL ? Sensor::THERMAL : r.integer(0, 1) ? Sensor::MONO : Sensor::COLOR;
                add(sockets[i], name, f[i], type, places[i], second ? sockets[1 - i] : parent);
            }
            if(!ownTree) parents.insert(parents.end(), sockets.begin(), sockets.end());
            if(fault == NONE && (limit == PARALLEL || !outside))
                expected.push_back({sockets[0], sockets[1], static_cast<float>(baseline * std::cos(roll)), vertical});
        }
        add(S::CAM_H, "sensor0", 1000, Sensor::MONO, D4::eye(), S::AUTO);
        sensors.push_back(sensor(S::CAM_I, "sensor0"));
        for(size_t i = sensors.size() - 1; i > 0; --i) std::swap(sensors[i], sensors[r.g() % (i + 1)]);
        std::sort(expected.begin(), expected.end(), [](const auto& a, const auto& b) { return a.baseline > b.baseline; });
    }
};
Calib oakD() {
    Calib c;
    for(const S s : {S::CAM_A, S::CAM_B, S::CAM_C}) setLens(c, s, 1000);
    c.setCameraExtrinsics(S::CAM_B, S::CAM_C, IDENTITY, {-7.5f, 0, 0});
    c.setCameraExtrinsics(S::CAM_C, S::CAM_A, IDENTITY, {3.75f, 0, 0});
    return c;
}
const std::vector<dai::CameraFeatures> OAK_D = {sensor(S::CAM_A, "IMX378", Sensor::COLOR), sensor(S::CAM_B, "OV9282"), sensor(S::CAM_C, "OV9282")};
}  // namespace

TEST_CASE("the stereo pairs of a device are its linked parallel cameras, and left is left in the upright view") {
    Camera camera;
    int pairs = 0, vertical = 0, empty = 0;
    for(unsigned seed = 0; seed < 150 * fromEnvironment("LAW_SEEDS", 1); ++seed) {
        Rand r(seed);
        const Rig rig(r, seed);
        const auto got = camera.pairs(rig.calib, rig.sensors);
        CAPTURE(seed, got, rig.expected);
        REQUIRE(got.size() == rig.expected.size());
        for(size_t i = 0; i < got.size(); ++i) {
            const auto& expected = rig.expected[i];
            CHECK((got[i].left == expected.left && got[i].right == expected.right && got[i].isVertical == expected.isVertical));
            CHECK_THAT(got[i].baseline, WithinAbs(expected.baseline, 1e-3));
            ++pairs, vertical += expected.isVertical;
        }
        empty += got.empty();
    }
    CHECK((vertical >= 16 && pairs - vertical >= 19 && empty >= 22));
}

TEST_CASE("a pair that looks straight down takes the order of its link, for each order of the sensors") {
    Camera camera;
    auto down = oakD();
    down.setCameraExtrinsics(S::CAM_C, S::CAM_A, {{1, 0, 0}, {0, 0, 1}, {0, -1, 0}}, {3, 0, 0});
    for(const auto& sensors : {OAK_D, std::vector<dai::CameraFeatures>(OAK_D.rbegin(), OAK_D.rend())}) {
        const auto pairs = camera.pairs(down, sensors);
        REQUIRE(pairs.size() == 1);
        CHECK((pairs[0].left == S::CAM_B && pairs[0].right == S::CAM_C));
    }
}

TEST_CASE("three equal cameras in a chain are three pairs, and a camera with a link to nowhere is in no pair") {
    Camera camera;
    auto chain = oakD();
    chain.setCameraExtrinsics(S::CAM_B, S::CAM_C, IDENTITY, {-15, 0, 0});
    chain.setCameraExtrinsics(S::CAM_C, S::CAM_A, IDENTITY, {5, 0, 0});
    auto sensors = OAK_D;
    sensors[0].sensorName = "OV9282";
    const std::vector<StereoPair> expected = {{S::CAM_B, S::CAM_C, 15, false}, {S::CAM_B, S::CAM_A, 10, false}, {S::CAM_A, S::CAM_C, 5, false}};
    CHECK(nlohmann::json(camera.pairs(chain, sensors)) == nlohmann::json(expected));
    chain.setCameraExtrinsics(S::CAM_B, S::CAM_J, IDENTITY, {-5, 0, 0});
    CHECK(nlohmann::json(camera.pairs(chain, sensors)) == nlohmann::json(std::vector<StereoPair>{expected[2]}));
}

TEST_CASE("the factory calibration gives the stereo pairs when the calibration in use has no cameras or cannot be read") {
    Camera camera;
    enum { READ, EMPTY, FAILS };
    const auto answer = [&](const std::string& call, int kind, float baseline) {
        auto calib = oakD();
        calib.setCameraExtrinsics(S::CAM_B, S::CAM_C, IDENTITY, {-baseline, 0, 0});
        camera.camera.on(call, nlohmann::json::array({kind != FAILS, "broken", kind == READ ? calib.getEepromData() : dai::EepromData{}}));
    };
    for(const int inUse : {READ, EMPTY, FAILS}) {
        for(const int factory : {READ, EMPTY, FAILS}) {
            CAPTURE(inUse, factory);
            camera.camera.on("getConnectedCameraFeatures", OAK_D);
            answer("getCalibration", inUse, 10);
            answer("readFromEepromFactory", factory, 20);
            const auto pairs = camera.device.getStereoPairs();
            REQUIRE(pairs.size() == (inUse == READ || factory == READ ? 1u : 0u));
            if(!pairs.empty()) CHECK(pairs[0].baseline == (inUse == READ ? 10.f : 20.f));
            camera.camera.on("getConnectedCameraFeatures",
                             FakeCamera::Answer([](const nlohmann::json&) -> nlohmann::json { throw std::runtime_error("broken"); }));
            CHECK(camera.device.getStereoPairs().empty());
        }
    }
}
