#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/pipeline/node/PointCloud.hpp"

// Two cameras 90 degrees apart look at a box on a floor. Depth is rendered exactly, then degraded the way
// real sensors are: a per-camera depth scale bias, noise proportional to the depth (stereo) or constant (ToF),
// and flying pixels at depth discontinuities. The fused cloud must be at least as accurate as the best single
// camera where both see the scene.

namespace {

constexpr unsigned W = 320, H = 240;
constexpr float F = 300.f, CX = 160.f, CY = 120.f;
constexpr float MAX_DEPTH = 3000.f;
constexpr std::array<float, 3> BOX_HALF = {100.f, 75.f, 75.f};
constexpr std::array<float, 3> BOX_CENTER = {0.f, 0.f, 75.f};  // Box stands on the floor z = 0
constexpr float REGION_RADIUS = 350.f;                         // Region around the box

using Vec = std::array<float, 3>;
using Mat = std::array<Vec, 3>;  // Rows

Vec sub(const Vec& a, const Vec& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vec cross(const Vec& a, const Vec& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
Vec normalize(const Vec& a) {
    const float n = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    return {a[0] / n, a[1] / n, a[2] / n};
}

struct Camera {
    Mat rotation;  // Camera -> world (columns are the camera axes)
    Vec center;
};

Camera lookAt(const Vec& center, const Vec& target) {
    const Vec z = normalize(sub(target, center));
    const Vec x = normalize(cross(z, {0.f, 0.f, 1.f}));
    const Vec y = cross(z, x);
    return {Mat{Vec{x[0], y[0], z[0]}, Vec{x[1], y[1], z[1]}, Vec{x[2], y[2], z[2]}}, center};
}

/// Exact depth (camera z, mm) of every pixel; 0 where nothing is hit within MAX_DEPTH.
std::vector<float> render(const Camera& cam) {
    std::vector<float> depth(W * H, 0.f);
    for(unsigned v = 0; v < H; ++v) {
        for(unsigned u = 0; u < W; ++u) {
            const Vec local = {(u - CX) / F, (v - CY) / F, 1.f};  // z = 1: the ray parameter is the depth
            Vec dir{};
            for(int r = 0; r < 3; ++r) dir[r] = cam.rotation[r][0] * local[0] + cam.rotation[r][1] * local[1] + cam.rotation[r][2] * local[2];
            float t = dir[2] < 0.f ? -cam.center[2] / dir[2] : MAX_DEPTH + 1.f;
            float tNear = -1e9f, tFar = 1e9f;  // Slab intersection with the box
            for(int a = 0; a < 3; ++a) {
                const float lo = BOX_CENTER[a] - BOX_HALF[a] - cam.center[a], hi = BOX_CENTER[a] + BOX_HALF[a] - cam.center[a];
                if(std::abs(dir[a]) < 1e-9f) {
                    if(lo > 0.f || hi < 0.f) tNear = 1e9f;
                    continue;
                }
                const float t0 = lo / dir[a], t1 = hi / dir[a];
                tNear = std::max(tNear, std::min(t0, t1));
                tFar = std::min(tFar, std::max(t0, t1));
            }
            if(tNear <= tFar && tNear > 0.f) t = std::min(t, tNear);
            if(t <= MAX_DEPTH) depth[v * W + u] = t;
        }
    }
    return depth;
}

struct Noise {
    float scaleBias;      // Relative depth scale error
    float relativeSigma;  // Noise proportional to depth (stereo)
    float constantSigma;  // Constant noise in mm (ToF)
    float flyingShare;    // Share of discontinuity pixels that become mixed pixels
};

std::vector<uint16_t> degrade(const std::vector<float>& exact, const Noise& noise, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> gauss(0.f, 1.f);
    std::uniform_real_distribution<float> uniform(0.f, 1.f);
    std::vector<uint16_t> out(W * H, 0);
    for(unsigned v = 0; v < H; ++v) {
        for(unsigned u = 0; u < W; ++u) {
            const float z = exact[v * W + u];
            if(z <= 0.f) continue;
            float lo = z, hi = z;
            for(int dv = -1; dv <= 1; ++dv) {
                for(int du = -1; du <= 1; ++du) {
                    const int vv = static_cast<int>(v) + dv, uu = static_cast<int>(u) + du;
                    if(vv < 0 || uu < 0 || vv >= static_cast<int>(H) || uu >= static_cast<int>(W)) continue;
                    const float n = exact[vv * W + uu];
                    if(n <= 0.f) continue;
                    lo = std::min(lo, n);
                    hi = std::max(hi, n);
                }
            }
            float measured = z;
            if(hi - lo > 0.03f * z && uniform(rng) < noise.flyingShare) measured = lo + uniform(rng) * (hi - lo);  // Mixed pixel
            measured = measured * (1.f + noise.scaleBias) + gauss(rng) * (noise.relativeSigma * z + noise.constantSigma);
            out[v * W + u] = static_cast<uint16_t>(std::clamp(std::lround(measured), 1L, 65535L));
        }
    }
    return out;
}

/// A RAW16 depth frame, or with `gray` an RGB888i frame of that value, as seen by `cam`.
std::shared_ptr<dai::ImgFrame> makeFrame(const std::vector<uint16_t>& depth,
                                         const Camera& cam,
                                         std::chrono::steady_clock::time_point timestamp,
                                         int gray = -1) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setWidth(W);
    frame->setHeight(H);
    if(gray < 0) {
        frame->setType(dai::ImgFrame::Type::RAW16);
        std::vector<uint8_t> bytes(depth.size() * sizeof(uint16_t));
        std::memcpy(bytes.data(), depth.data(), bytes.size());
        frame->setData(std::move(bytes));
    } else {
        frame->setType(dai::ImgFrame::Type::RGB888i);
        frame->setData(std::vector<uint8_t>(W * H * 3, static_cast<uint8_t>(gray)));
    }
    std::vector<std::vector<float>> rotation(3, std::vector<float>(3));
    for(int r = 0; r < 3; ++r)
        for(int c = 0; c < 3; ++c) rotation[r][c] = cam.rotation[r][c];
    // The world (floor) frame stands in for CAM_A of the device: every stream is expressed in it
    dai::Extrinsics extrinsics(rotation, {cam.center[0], cam.center[1], cam.center[2]}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    extrinsics.toDeviceId = "dev0";
    const std::array<std::array<float, 3>, 3> intrinsics = {{{F, 0.f, CX}, {0.f, F, CY}, {0.f, 0.f, 1.f}}};
    frame->setTransformation(dai::ImgTransformation(W, H, intrinsics, dai::CameraModel::Perspective, {}, extrinsics));
    frame->setTimestamp(timestamp);
    return frame;
}

/// Points of one camera in world coordinates, as the node computes them for a single stream.
std::vector<dai::Point3f> deproject(const std::vector<uint16_t>& depth, const Camera& cam) {
    std::vector<dai::Point3f> points;
    for(unsigned v = 0; v < H; ++v) {
        for(unsigned u = 0; u < W; ++u) {
            const float z = depth[v * W + u];
            if(z <= 0.f) continue;
            const Vec local = {(u - CX) / F * z, (v - CY) / F * z, z};
            Vec world{};
            for(int r = 0; r < 3; ++r) world[r] = cam.rotation[r][0] * local[0] + cam.rotation[r][1] * local[1] + cam.rotation[r][2] * local[2] + cam.center[r];
            points.push_back({world[0], world[1], world[2]});
        }
    }
    return points;
}

/// Closest point of the scene surface (floor z = 0 or the box) to `p`.
dai::Point3f closestSurfacePoint(const dai::Point3f& p) {
    const Vec rel = {p.x - BOX_CENTER[0], p.y - BOX_CENTER[1], p.z - BOX_CENTER[2]};
    Vec onBox{};
    bool inside = true;
    for(int a = 0; a < 3; ++a) {
        onBox[a] = std::clamp(rel[a], -BOX_HALF[a], BOX_HALF[a]);
        inside = inside && onBox[a] == rel[a];
    }
    if(inside) {  // Push to the nearest face
        int axis = 0;
        for(int a = 1; a < 3; ++a)
            if(BOX_HALF[a] - std::abs(rel[a]) < BOX_HALF[axis] - std::abs(rel[axis])) axis = a;
        onBox[axis] = std::copysign(BOX_HALF[axis], rel[axis]);
    }
    const dai::Point3f box{onBox[0] + BOX_CENTER[0], onBox[1] + BOX_CENTER[1], onBox[2] + BOX_CENTER[2]};
    const float toBox = std::hypot(p.x - box.x, p.y - box.y, p.z - box.z);
    if(std::abs(p.z) < toBox && (std::abs(p.x) > BOX_HALF[0] || std::abs(p.y) > BOX_HALF[1])) return {p.x, p.y, 0.f};
    return box;
}

struct Accuracy {
    float mean, p95, outlierShare;
};

/// True where camera `cam` sees the surface point `p`: it projects into the image and is the first surface along that ray.
bool sees(const Camera& cam, const std::vector<float>& exact, const dai::Point3f& p) {
    const Vec rel = {p.x - cam.center[0], p.y - cam.center[1], p.z - cam.center[2]};
    Vec local{};
    for(int c = 0; c < 3; ++c) local[c] = cam.rotation[0][c] * rel[0] + cam.rotation[1][c] * rel[1] + cam.rotation[2][c] * rel[2];
    if(local[2] <= 0.f) return false;
    const long u = std::lround(F * local[0] / local[2] + CX), v = std::lround(F * local[1] / local[2] + CY);
    if(u < 0 || v < 0 || u >= static_cast<long>(W) || v >= static_cast<long>(H)) return false;
    const float z = exact[v * W + u];
    return z > 0.f && std::abs(z - local[2]) < 0.01f * z;
}

/// Point-to-surface accuracy near the box, on the surfaces every camera sees (where fusion can help). A point counts
/// where its closest surface point is seen by all cameras, so flying pixels count against the camera that made them.
Accuracy accuracy(const std::vector<dai::Point3f>& points, const std::vector<Camera>& cams, const std::vector<std::vector<float>>& exact) {
    std::vector<float> errors;
    for(const auto& p : points) {
        const auto surface = closestSurfacePoint(p);
        if(std::hypot(surface.x - BOX_CENTER[0], surface.y - BOX_CENTER[1]) >= REGION_RADIUS) continue;
        bool seenByAll = true;
        for(size_t i = 0; i < cams.size() && seenByAll; ++i) seenByAll = sees(cams[i], exact[i], surface);
        if(seenByAll) errors.push_back(std::hypot(p.x - surface.x, p.y - surface.y, p.z - surface.z));
    }
    REQUIRE(errors.size() > 1000);
    std::sort(errors.begin(), errors.end());
    double sum = 0.0;
    for(float e : errors) sum += e;
    const auto outliers = std::count_if(errors.begin(), errors.end(), [](float e) { return e > 10.f; });
    return {static_cast<float>(sum / errors.size()), errors[errors.size() * 95 / 100], static_cast<float>(outliers) / errors.size()};
}

/// Runs the node on one group of frames; with `colored` every stream also gets a color frame of gray value 100 + 50 * index.
std::shared_ptr<dai::PointCloudData> runNode(dai::node::PointCloud::Fusion fusion,
                                             const std::vector<std::vector<uint16_t>>& depths,
                                             const std::vector<Camera>& cams,
                                             const std::vector<float>& noise,
                                             bool colored = false) {
    dai::Pipeline pipeline(false);
    auto pc = pipeline.create<dai::node::PointCloud>();
    pc->setRunOnHost(true);
    pc->sync->setRunOnHost(true);
    pc->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);
    pc->setFusion(fusion);
    std::vector<std::shared_ptr<dai::InputQueue>> queues, colorQueues;
    for(size_t i = 0; i < depths.size(); ++i) {
        const std::string name = i == 0 ? "" : "cam" + std::to_string(i);
        pc->setDepthNoise(name, noise[i]);
        queues.push_back(pc->getDepthInput(name).createInputQueue());
        if(colored) colorQueues.push_back(pc->getColorInput(name).createInputQueue());
    }
    auto out = pc->outputPointCloud.createOutputQueue(4, false);
    pipeline.start();
    const auto now = std::chrono::steady_clock::now();
    for(size_t i = 0; i < depths.size(); ++i) {
        queues[i]->send(makeFrame(depths[i], cams[i], now));
        if(colored) colorQueues[i]->send(makeFrame(depths[i], cams[i], now, 100 + 50 * static_cast<int>(i)));
    }
    bool timedOut = false;
    auto pcd = out->get<dai::PointCloudData>(std::chrono::seconds(10), timedOut);
    pipeline.stop();
    REQUIRE_FALSE(timedOut);
    REQUIRE(pcd != nullptr);
    return pcd;
}

void requireFusionBeatsBestCamera(const std::vector<Noise>& noise, const std::vector<float>& noiseSetting) {
    const std::vector<Camera> cams = {lookAt({0.f, -900.f, 800.f}, BOX_CENTER), lookAt({900.f, 0.f, 800.f}, BOX_CENTER)};
    std::vector<std::vector<float>> exact;
    std::vector<std::vector<uint16_t>> depths;
    for(size_t i = 0; i < cams.size(); ++i) {
        exact.push_back(render(cams[i]));
        depths.push_back(degrade(exact[i], noise[i], 7 + static_cast<uint32_t>(i)));
    }
    std::vector<Accuracy> single;
    for(size_t i = 0; i < cams.size(); ++i) single.push_back(accuracy(deproject(depths[i], cams[i]), cams, exact));
    const auto best = *std::min_element(single.begin(), single.end(), [](const Accuracy& a, const Accuracy& b) { return a.p95 < b.p95; });
    const auto concatenated = accuracy(runNode(dai::node::PointCloud::Fusion::NONE, depths, cams, noiseSetting)->getPoints(), cams, exact);
    const auto fused = accuracy(runNode(dai::node::PointCloud::Fusion::CONSENSUS, depths, cams, noiseSetting)->getPoints(), cams, exact);
    INFO("best single mean " << best.mean << " p95 " << best.p95 << " outliers " << best.outlierShare);
    INFO("concatenated mean " << concatenated.mean << " p95 " << concatenated.p95 << " outliers " << concatenated.outlierShare);
    INFO("fused mean " << fused.mean << " p95 " << fused.p95 << " outliers " << fused.outlierShare);
    CHECK(concatenated.p95 > best.p95);  // The problem fusion solves: concatenation is worse than the best camera
    CHECK(fused.p95 <= best.p95);
    // Never worse on average; a systematic (scale) error of the best camera stays after averaging, hence 1 %
    CHECK(fused.mean <= 1.01f * best.mean);
    CHECK(fused.outlierShare < 0.5f * concatenated.outlierShare);  // Flying pixels and see-through outliers are removed
}

}  // namespace

TEST_CASE("Consensus fusion of two stereo cameras is at least as accurate as the best one", "[PointCloud][Fusion]") {
    // Stereo: noise and scale error proportional to depth, half of the discontinuity pixels mixed
    requireFusionBeatsBestCamera({{0.004f, 0.005f, 0.f, 0.5f}, {-0.003f, 0.006f, 0.f, 0.5f}}, {0.006f, 0.006f});
}

TEST_CASE("Consensus fusion of a stereo and a ToF camera is at least as accurate as the best one", "[PointCloud][Fusion]") {
    // ToF: constant noise, a small scale error, every discontinuity pixel mixed; stereo as above
    requireFusionBeatsBestCamera({{0.004f, 0.005f, 0.f, 0.5f}, {0.002f, 0.f, 3.f, 1.f}}, {0.01f, 0.003f});
}

TEST_CASE("Consensus fusion keeps the color of each stream", "[PointCloud][Fusion]") {
    const std::vector<Camera> cams = {lookAt({0.f, -900.f, 800.f}, BOX_CENTER), lookAt({900.f, 0.f, 800.f}, BOX_CENTER)};
    const std::vector<std::vector<uint16_t>> depths = {degrade(render(cams[0]), {0.f, 0.005f, 0.f, 0.5f}, 1),
                                                       degrade(render(cams[1]), {0.f, 0.005f, 0.f, 0.5f}, 2)};
    const auto plain = runNode(dai::node::PointCloud::Fusion::CONSENSUS, depths, cams, {0.01f, 0.01f})->getPoints();
    const auto pcd = runNode(dai::node::PointCloud::Fusion::CONSENSUS, depths, cams, {0.01f, 0.01f}, true);
    REQUIRE(pcd->isColor());
    const auto points = pcd->getPointsRGB();
    REQUIRE(points.size() == plain.size());
    size_t fromFirst = 0;
    for(size_t k = 0; k < points.size(); ++k) {
        REQUIRE(points[k].x == plain[k].x);
        REQUIRE(points[k].z == plain[k].z);
        REQUIRE((points[k].r == 100 || points[k].r == 150));
        fromFirst += points[k].r == 100;
    }
    REQUIRE(fromFirst > 0);
    REQUIRE(fromFirst < points.size());
}

TEST_CASE("Consensus fusion drops points another camera sees through", "[PointCloud][Fusion]") {
    const std::vector<Camera> cams = {lookAt({0.f, -900.f, 800.f}, BOX_CENTER), lookAt({900.f, 0.f, 800.f}, BOX_CENTER)};
    const Noise clean = {0.f, 0.f, 0.f, 0.f};
    std::vector<std::vector<uint16_t>> depths = {degrade(render(cams[0]), clean, 1), degrade(render(cams[1]), clean, 2)};
    // An outlier blob floating in front of the box in camera 0; camera 1 looks through that space from the side
    for(unsigned v = CY - 7; v <= CY + 7; ++v)
        for(unsigned u = CX - 7; u <= CX + 7; ++u) depths[0][v * W + u] = static_cast<uint16_t>(depths[0][v * W + u] * 7 / 10);
    const auto floating = [](const std::vector<dai::Point3f>& points) {
        return std::count_if(points.begin(), points.end(), [](const dai::Point3f& p) {
            const auto s = closestSurfacePoint(p);
            return std::hypot(p.x - s.x, p.y - s.y, p.z - s.z) > 100.f;
        });
    };
    REQUIRE(floating(runNode(dai::node::PointCloud::Fusion::NONE, depths, cams, {0.01f, 0.01f})->getPoints()) >= 81);
    REQUIRE(floating(runNode(dai::node::PointCloud::Fusion::CONSENSUS, depths, cams, {0.01f, 0.01f})->getPoints()) == 0);
}

TEST_CASE("Fusion settings", "[PointCloud][Fusion]") {
    dai::Pipeline pipeline(false);
    auto pc = pipeline.create<dai::node::PointCloud>();
    REQUIRE(pc->getFusion() == dai::node::PointCloud::Fusion::NONE);
    pc->setFusion(dai::node::PointCloud::Fusion::CONSENSUS);
    REQUIRE(pc->getFusion() == dai::node::PointCloud::Fusion::CONSENSUS);
    REQUIRE_THROWS_AS(pc->setDepthNoise("", 0.f), std::invalid_argument);
    REQUIRE_THROWS_AS(pc->setDepthNoise("", std::numeric_limits<float>::infinity()), std::invalid_argument);

    SECTION("fusion runs on the host only") {
        pc->setRunOnHost(false);
        REQUIRE_THROWS_WITH(pipeline.build(), Catch::Matchers::ContainsSubstring("host only"));
    }
    SECTION("noise of an unknown stream is rejected") {
        pc->setRunOnHost(true);
        pc->sync->setRunOnHost(true);
        pc->setDepthNoise("typo", 0.01f);
        REQUIRE_THROWS_WITH(pipeline.build(), Catch::Matchers::ContainsSubstring("typo"));
    }
}
