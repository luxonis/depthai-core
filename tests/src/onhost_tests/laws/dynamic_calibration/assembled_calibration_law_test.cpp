#include <opencv2/calib3d.hpp>

#include "../../../helpers/law_test.hpp"
#include "pipeline/node/DynamicCalibrationTransforms.hpp"
using Socket = dai::CameraBoardSocket;
using Rows = std::vector<std::vector<float>>;

namespace {
struct Pose {  // p' = r * p + t, in meters
    cv::Matx33d r = cv::Matx33d::eye();
    cv::Vec3d t;
    Pose operator*(const Pose& b) const {
        return {r * b.r, r * b.t + t};
    }
    Pose inverse() const {
        return {r.t(), -(r.t() * t)};
    }
    Rows rotation() const {
        Rows m(3, std::vector<float>(3));
        for(size_t i = 0; i < 9; ++i) m[i / 3][i % 3] = static_cast<float>(r.val[i]);
        return m;
    }
    std::vector<float> centimeters() const {
        return {static_cast<float>(100 * t[0]), static_cast<float>(100 * t[1]), static_cast<float>(100 * t[2])};
    }
    Rows matrix() const {
        auto m = rotation();
        for(int i = 0; i < 3; ++i) m[static_cast<size_t>(i)].push_back(static_cast<float>(t[i]));
        m.push_back({0, 0, 0, 1});
        return m;
    }
};
using Rig = std::map<Socket, Pose>;  // Housing to camera

Pose randomPose(Rand& r) {                                              // 0 to 180 degrees, up to 20 cm in each axis
    const cv::Vec3d axis{r.real(-1, 1), r.real(-1, 1), r.real(-1, 1)};  // Braces keep the order of the random numbers on each compiler, parentheses do not
    Pose p;
    cv::Rodrigues(axis * (r.real(0, CV_PI) / cv::norm(axis)), p.r);
    p.t = {r.real(-0.2, 0.2), r.real(-0.2, 0.2), r.real(-0.2, 0.2)};
    return p;
}
bool equal(const Rows& a, const Pose& b) {
    const auto m = b.matrix();
    for(size_t i = 0; i < 16; ++i)
        if(!(std::abs(a[i / 4][i % 4] - m[i / 4][i % 4]) <= 1e-5f))
            return false;  // About 40 float32 roundings (6e-8) of values below 1 (rotation) and 0.7 (meters)
    return true;
}
dai::CalibrationHandler write(Rand& r, const Rig& rig, const std::vector<Socket>& chain, Socket housing) {
    dai::EepromData e;
    e.housingExtrinsics.toCameraSocket = housing;
    e.housingExtrinsics.rotationMatrix = rig.at(housing).rotation();
    const auto t = rig.at(housing).centimeters();
    e.housingExtrinsics.translation = {t[0], t[1], t[2]};
    e.boardName = "board";
    dai::CalibrationHandler c(e);
    for(const auto s : chain) {
        c.setCameraIntrinsics(s, {{static_cast<float>(r.real(700, 900)), 0, 640}, {0, static_cast<float>(r.real(700, 900)), 400}, {0, 0, 1}}, 1280, 800);
        c.setDistortionCoefficients(s, {static_cast<float>(r.real(-1, 1))});
        c.setFov(s, static_cast<float>(r.real(50, 90)));
    }
    for(size_t i = 0; i + 1 < chain.size(); ++i) {
        const auto link = rig.at(chain[i + 1]) * rig.at(chain[i]).inverse();
        c.setCameraExtrinsics(chain[i], chain[i + 1], link.rotation(), link.centimeters(), {20, 30, 40});
    }
    dai::DistortionRefinement refinement;
    refinement.nx = 4, refinement.ny = 5, refinement.gridBounds = {-1, -1, 1, 1}, refinement.coefficients.assign(40, r.real(0, 0.01));
    c.setDistortionRefinement(chain[0], refinement);
    return c;
}
std::map<Socket, nlohmann::json> withoutPoses(const dai::CalibrationHandler& c) {  // The order of the cameras in the EEPROM data is not fixed
    std::map<Socket, nlohmann::json> parts;
    auto e = c.getEepromData();
    for(auto& [s, camera] : e.cameraData) camera.extrinsics.rotationMatrix.clear(), camera.extrinsics.translation = {}, parts[s] = camera;
    e.cameraData.clear(), e.housingExtrinsics.rotationMatrix.clear(), e.housingExtrinsics.translation = {}, parts[Socket::AUTO] = e;
    return parts;
}
}  // namespace

// The function is private: through the node, each of these camera layouts needs its own images and a solution of the calibration library
TEST_CASE("a new calibration is the pose graph of the observed poses and the factory links to the reference camera of the first usable stereo pair") {
    int whole = 0, partial = 0, refused = 0, right = 0, withoutA = 0;
    const auto rare = [&] { return std::min({whole, partial, refused, right, withoutA}) < 3; };
    for(unsigned seed = 0; seed < 150 || (rare() && seed < 3000); ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        std::vector<Socket> chain = {Socket::CAM_B, Socket::CAM_C, Socket::CAM_D};
        const bool hasA = r.integer(0, 3) != 0;
        if(hasA) chain.push_back(Socket::CAM_A);
        const int last = static_cast<int>(chain.size()) - 1;
        const auto camera = [&](int from, int to) { return chain[static_cast<size_t>(r.integer(from, to))]; };
        for(int i = last; i > 0; --i) std::swap(chain[static_cast<size_t>(i)], chain[static_cast<size_t>(r.integer(0, i))]);
        Rig factory, user, observed;
        for(const auto s : chain) factory[s] = randomPose(r), user[s] = randomPose(r);
        const int mask = r.integer(1, (2 << last) - 1);
        std::map<Socket, Rows> solved;
        for(int i = 0; i <= last; ++i) {
            const auto s = chain[static_cast<size_t>(i)];
            if(mask >> i & 1) solved[s] = (observed[s] = randomPose(r)).matrix();
        }
        std::vector<dai::StereoPair> pairs(static_cast<size_t>(r.integer(0, 2)));
        for(auto& p : pairs) p.left = camera(0, 1), p.right = camera(2, last);
        const bool housing = r.integer(0, 1) != 0, complete = observed.size() == chain.size();
        const auto platform = r.integer(0, 1) ? dai::Platform::RVC4 : dai::Platform::RVC2;

        std::optional<Socket> anchor;
        for(const auto& p : pairs) {  // RVC4: the right camera when it is closer to CAM_A than 80 percent of the left distance, the left one without a CAM_A
            const auto distance = [&](Socket s) { return cv::norm((user.at(Socket::CAM_A) * user.at(s).inverse()).t); };
            const bool useRight = hasA && platform == dai::Platform::RVC4 && distance(p.right) < 0.8 * distance(p.left);
            const auto reference = useRight ? p.right : p.left;
            if(!anchor && observed.count(reference)) anchor = reference, right += useRight;
        }
        const auto factoryHandler = write(r, factory, chain, camera(0, last)), current = write(r, user, chain, camera(0, last));
        const auto make = [&](const std::map<Socket, Rows>& poses, const dai::CalibrationHandler& links) {
            return dai::node::detail::assembleDynamicCalibration(current, links, chain, poses, housing, pairs, platform);
        };
        CHECK_THROWS_AS(make({}, factoryHandler), std::invalid_argument);
        if(!complete && !anchor) {
            CHECK_THROWS_WITH(
                make(solved, factoryHandler),
                Catch::Matchers::ContainsSubstring(pairs.empty() ? "requires a stereo pair to anchor" : "reference camera is a calibration input"));
            ++refused;
            continue;
        }
        if(!complete) CHECK_THROWS(make(solved, {}));  // Only a rig that is seen whole needs no factory calibration
        ++(complete ? whole : partial);
        withoutA += !hasA && !complete && platform == dai::Platform::RVC4;
        auto expected = observed;
        for(const auto s : chain)
            if(!observed.count(s)) expected[s] = factory.at(s) * factory.at(*anchor).inverse() * observed.at(*anchor);
        const auto result = dai::CalibrationHandler::fromJson(make(solved, complete ? dai::CalibrationHandler() : factoryHandler).eepromToJson());
        for(const auto a : chain) {
            for(const auto b : chain) {
                if(a != b) CHECK(equal(result.getCameraExtrinsics(a, b, false, dai::LengthUnit::METER), expected.at(b) * expected.at(a).inverse()));
            }
            if(housing)
                CHECK(equal(result.getHousingCalibration(a, dai::HousingCoordinateSystem::AUTO, false, dai::LengthUnit::METER), expected.at(a).inverse()));
        }
        CHECK((withoutPoses(result) == withoutPoses(current)));
        if(!housing) CHECK(nlohmann::json(result.getEepromData().housingExtrinsics) == nlohmann::json(current.getEepromData().housingExtrinsics));
    }
    CHECK_FALSE(rare());
}
