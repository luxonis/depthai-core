#include "imgproc/Stitch.hpp"

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <string>
#include <vector>

#include "golden.hpp"

namespace {

using dai::imgproc::Elem;
using dai::imgproc::Mat3f;
using dai::imgproc::SeamMethod;
using dai::imgproc::WarpKind;
using golden::Plane;
using golden::Result;

const char* const KINDS[] = {"plane", "cylindrical", "spherical"};
const char* const SEAMS[] = {"none", "voronoi", "dp_color", "dp_color_grad", "graphcut_color", "graphcut_color_grad"};

struct Quat {
    double x, y, z;
};

Mat3f rotation(Quat q) {
    const double n = std::sqrt(1 + q.x * q.x + q.y * q.y + q.z * q.z);
    const double w = 1 / n, x = q.x / n, y = q.y / n, z = q.z / n;
    const double m[9] = {1 - 2 * (y * y + z * z),
                         2 * (x * y - w * z),
                         2 * (x * z + w * y),
                         2 * (x * y + w * z),
                         1 - 2 * (x * x + z * z),
                         2 * (y * z - w * x),
                         2 * (x * z - w * y),
                         2 * (y * z + w * x),
                         1 - 2 * (x * x + y * y)};
    Mat3f r{};
    for(int i = 0; i < 9; ++i) r[static_cast<std::size_t>(i)] = static_cast<float>(m[i]);
    return r;
}

void addInts(Result& r, std::initializer_list<int> values) {
    for(const int v : values) r.add(&v, sizeof v);
}

void addImage(Result& r, const dai::imgproc::ConstImageView& image) {
    for(int y = 0; y < image.height(); ++y) r.add(image.row<std::uint8_t>(y), image.rowBytes(), image.elem());
}

struct WarpCase {
    WarpKind kind;
    int width, height;
    double focal, aspect, ppx, ppy;
    Quat q;
    float scale;
};

golden::Case warpCase(const std::string& name, const WarpCase& p) {
    return {"stitch.warp/" + std::string(KINDS[static_cast<int>(p.kind)]) + "/" + name, [p] {
                const Mat3f K{static_cast<float>(p.focal),
                              0.f,
                              static_cast<float>(p.ppx),
                              0.f,
                              static_cast<float>(p.focal * p.aspect),
                              static_cast<float>(p.ppy),
                              0.f,
                              0.f,
                              1.f};
                const Mat3f R = rotation(p.q);
                Result r;
                const auto roi = dai::imgproc::warpRoi(p.kind, p.scale, K, R, {p.width, p.height});
                addInts(r, {roi.x, roi.y, roi.width, roi.height});
                dai::imgproc::Image xmap, ymap;
                dai::imgproc::buildMaps(p.kind, p.scale, K, R, {p.width, p.height}, xmap, ymap);
                addImage(r, xmap.view());
                addImage(r, ymap.view());
                return r;
            }};
}

std::vector<golden::Case> warpCases(bool libm) {
    std::vector<golden::Case> cases;
    for(const auto kind : {WarpKind::Plane, WarpKind::Cylindrical, WarpKind::Spherical}) {
        if((kind != WarpKind::Plane) != libm) continue;
        cases.push_back(warpCase("1x1", {kind, 1, 1, 2.0, 1.0, 0.5, 0.5, {0, 0, 0}, 2.f}));
        cases.push_back(warpCase("2x3", {kind, 2, 3, 4.0, 1.0, 1.0, 1.5, {0, 0.1, 0}, 4.f}));
        cases.push_back(warpCase("63x47", {kind, 63, 47, 70.0, 1.1, 28.5, 25.0, {0.05, 0.3, -0.02}, 63.f}));
        cases.push_back(warpCase("640x480", {kind, 640, 480, 520.0, 1.0, 320.0, 240.0, {0, 0.4, 0}, 520.f}));
    }
    return cases;
}

struct ViewSet {
    std::vector<Plane> images, masks;
    std::vector<dai::imgproc::PointI> corners;
};

struct ViewsCase {
    int count, width, height, step, dy;
    bool hole;
};

ViewSet makeViews(const ViewsCase& p, std::uint64_t seed) {
    Plane scene((p.count - 1) * p.step + p.width, p.height + p.dy, 3, Elem::U8, 0, seed);
    golden::fillSmooth(scene, seed);
    golden::Rng noise(seed + 1);
    ViewSet v;
    for(int i = 0; i < p.count; ++i) {
        const int x0 = i * p.step, y0 = (i % 2) * p.dy, gain = 256 - 24 * i;
        Plane image(p.width, p.height, 3, Elem::U8, 4 * i, seed + 2 + i);
        Plane mask(p.width, p.height, 1, Elem::U8, 8 * i, seed + 9 + i);
        for(int y = 0; y < p.height; ++y) {
            for(int x = 0; x < p.width * 3; ++x) {
                const int value = scene.row(y0 + y)[x0 * 3 + x] * gain / 256 + noise.below(7) - 3;
                image.row(y)[x] = static_cast<std::uint8_t>(std::clamp(value, 0, 255));
            }
            for(int x = 0; x < p.width; ++x) {
                const int dx = 2 * x - p.width, dyc = 2 * y - p.height;
                mask.row(y)[x] = p.hole && i == 1 && dx * dx + dyc * dyc < p.height * p.height / 4 ? 0 : 255;
            }
        }
        v.images.push_back(std::move(image));
        v.masks.push_back(std::move(mask));
        v.corners.push_back({x0, y0});
    }
    return v;
}

golden::Case seamCase(SeamMethod method, const std::string& config, const ViewsCase& views) {
    return {"stitch.seams/" + std::string(SEAMS[static_cast<int>(method)]) + "/" + config, [method, views] {
                ViewSet v = makeViews(views, 17);
                std::vector<std::vector<std::uint8_t>> outside;
                std::vector<dai::imgproc::ConstImageView> images;
                std::vector<dai::imgproc::ImageView> masks;
                for(std::size_t i = 0; i < v.images.size(); ++i) {
                    outside.push_back(v.masks[i].outside());
                    images.push_back(v.images[i].view());
                    masks.push_back(v.masks[i].view());
                }
                dai::imgproc::findSeams(method, images, v.corners, masks);
                Result r;
                for(std::size_t i = 0; i < v.masks.size(); ++i) r.add(v.masks[i], outside[i]);
                return r;
            }};
}

std::vector<golden::Case> seamCases() {
    const std::pair<const char*, ViewsCase> configs[] = {
        {"pair", {2, 40, 30, 25, 0, false}}, {"three", {3, 33, 25, 22, 3, true}}, {"apart", {2, 20, 16, 30, 0, false}}, {"tiny", {2, 2, 3, 1, 0, false}}};
    std::vector<golden::Case> cases{seamCase(SeamMethod::None, configs[0].first, configs[0].second)};
    for(int method = 1; method < 6; ++method)
        for(const auto& [name, views] : configs) cases.push_back(seamCase(static_cast<SeamMethod>(method), name, views));
    return cases;
}

struct ComposeCase {
    WarpKind warper;
    SeamMethod seam;
    int bands;
    ViewsCase views;
};

dai::imgproc::Image compose(const ComposeCase& p) {
    const ViewSet v = makeViews(p.views, 29);
    std::vector<dai::imgproc::ConstImageView> images;
    std::vector<dai::imgproc::CameraParams> cameras;
    const double focal = 1.2 * std::max(p.views.width, p.views.height);
    for(std::size_t i = 0; i < v.images.size(); ++i) {
        images.push_back(v.images[i].view());
        dai::imgproc::CameraParams camera;
        camera.focal = focal;
        camera.ppx = p.views.width / 2.0;
        camera.ppy = p.views.height / 2.0;
        const Mat3f R = rotation({0.01 * static_cast<double>(i), 0.2 * (static_cast<double>(i) - (p.views.count - 1) / 2.0), 0});
        for(int k = 0; k < 9; ++k) camera.R(k / 3, k % 3) = R[static_cast<std::size_t>(k)];
        cameras.push_back(camera);
    }
    dai::imgproc::ComposeSettings settings;
    settings.warper = p.warper;
    settings.seam = p.seam;
    settings.bands = p.bands;
    const double area = static_cast<double>(p.views.width) * p.views.height;
    settings.workScale = std::min(1.0, std::sqrt(0.6e6 / area));
    settings.seamScale = std::min(1.0, std::sqrt(0.1e6 / area));
    settings.warpedImageScale = static_cast<float>(focal);
    return dai::imgproc::composePanorama(images, cameras, settings);
}

golden::Case composeCase(const ComposeCase& p) {
    const auto name = "stitch.compose/" + std::string(KINDS[static_cast<int>(p.warper)]) + "/" + SEAMS[static_cast<int>(p.seam)] + "/bands"
                      + std::to_string(p.bands) + "/" + std::to_string(p.views.count) + "x" + std::to_string(p.views.width) + "x"
                      + std::to_string(p.views.height);
    return {name, [p] {
                Result r;
                addImage(r, compose(p).view());
                return r;
            }};
}

std::vector<golden::Case> composeCases(bool libm) {
    const ViewsCase three{3, 48, 40, 30, 2, false};
    std::vector<ComposeCase> list;
    if(libm) {
        list = std::vector<ComposeCase>{{WarpKind::Cylindrical, SeamMethod::GraphCutColor, 3, three}, {WarpKind::Spherical, SeamMethod::DpColor, 0, three}};
    } else {
        list = std::vector<ComposeCase>{{WarpKind::Plane, SeamMethod::None, 0, three},
                                        {WarpKind::Plane, SeamMethod::GraphCutColorGrad, 2, three},
                                        {WarpKind::Plane, SeamMethod::GraphCutColor, 5, {2, 37, 29, 25, 1, true}},
                                        {WarpKind::Plane, SeamMethod::Voronoi, 4, {3, 420, 300, 280, 4, false}}};
    }
    std::vector<golden::Case> cases;
    for(const auto& p : list) cases.push_back(composeCase(p));
    return cases;
}

std::vector<golden::Case> stitchCases(bool libm) {
    auto cases = warpCases(libm);
    if(!libm) {
        const auto seams = seamCases();
        cases.insert(cases.end(), seams.begin(), seams.end());
    }
    const auto composed = composeCases(libm);
    cases.insert(cases.end(), composed.begin(), composed.end());
    return cases;
}

}  // namespace

TEST_CASE("stitch: warpers, seams and composed panoramas equal the recorded OpenCV 4.11 hashes", "[imgproc][stitch]") {
    CHECK_THAT(golden::failures(stitchCases(false), DAI_IMGPROC_TEST_DATA_DIR "/stitch.tsv"), Catch::Matchers::IsEmpty());
}

#ifdef GOLDEN_GLIBC_MATH
TEST_CASE("stitch: cylindrical and spherical warpers equal the recorded hashes (glibc sinf, cosf, atan2f, acosf)", "[imgproc][stitch]") {
    CHECK_THAT(golden::failures(stitchCases(true), DAI_IMGPROC_TEST_DATA_DIR "/stitch_libm.tsv"), Catch::Matchers::IsEmpty());
}
#endif

TEST_CASE("stitch: invalid arguments throw with the function name", "[imgproc][stitch]") {
    const Mat3f K{100, 0, 50, 0, 100, 40, 0, 0, 1}, R{1, 0, 0, 0, 1, 0, 0, 0, 1}, singular{};
    REQUIRE_NOTHROW(dai::imgproc::warpRoi(WarpKind::Spherical, 100.f, K, R, {100, 80}));
    REQUIRE_THROWS_WITH(dai::imgproc::warpRoi(static_cast<WarpKind>(7), 100.f, K, R, {100, 80}), Catch::Matchers::ContainsSubstring("warpRoi"));
    REQUIRE_THROWS_WITH(dai::imgproc::warpRoi(WarpKind::Plane, 0.f, K, R, {100, 80}), Catch::Matchers::ContainsSubstring("warpRoi"));
    REQUIRE_THROWS_WITH(dai::imgproc::warpRoi(WarpKind::Plane, 100.f, singular, R, {100, 80}), Catch::Matchers::ContainsSubstring("warpRoi"));
    REQUIRE_THROWS_WITH(dai::imgproc::warpRoi(WarpKind::Plane, 100.f, K, R, {0, 80}), Catch::Matchers::ContainsSubstring("warpRoi"));
    Plane image(10, 10, 3, Elem::U8, 0, 1), mask(10, 10, 1, Elem::U8, 0, 2), small(9, 10, 1, Elem::U8, 0, 3);
    REQUIRE_THROWS_WITH(dai::imgproc::findSeams(SeamMethod::GraphCutColor, {image.view(), image.view()}, {{0, 0}, {5, 0}}, {mask.view(), small.view()}),
                        Catch::Matchers::ContainsSubstring("graphCutSeams"));
    REQUIRE_THROWS_WITH(dai::imgproc::findSeams(SeamMethod::GraphCutColor, {image.view(), image.view()}, {{0, 0}, {5, 0}}, {mask.view(), mask.view()}),
                        Catch::Matchers::ContainsSubstring("overlaps"));
}
