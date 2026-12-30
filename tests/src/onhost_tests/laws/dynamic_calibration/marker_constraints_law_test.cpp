#include <sys/resource.h>

#include <fstream>

#include "rig.hpp"
constexpr int CELL = 8, SIDE = 8 * CELL;  // Pixels of a marker in the texture: 6 cells and a white border

struct Scene {  // Two ArUco markers (DICT_4X4_50: 0 and 1), 0.6 and 1.2 m away
    Rand r{21};
    Rig rig{r, false};
    std::array<cv::Vec3d, 2> markers = addMarkers();  // The centres in the housing, in meters
    dai::CalibrationHandler truth = rig.calibration(), start = knocked(r, rig);
    std::shared_ptr<dai::MessageGroup> images = rig.images();
    double distance = cv::norm(markers[0] - markers[1]);
    double toA = cv::norm(markers[0] - cv::Vec3d(0.03, 0, 0));  // CAM_A is not an input of the node
    double size = 6 * CELL * 1.2 / F;                           // Marker 1

    std::array<cv::Vec3d, 2> addMarkers() {
        const std::array<std::string, 2> codes = {"1011010100110010", "0000111110011010"};
        std::array<cv::Vec3d, 2> centers;
        for(int id = 0; id < 2; ++id) {
            const auto& [z, plane] = rig.planes[2 - id];
            auto [texture, mask] = plane;
            const cv::Rect place(id == 0 ? 130 : 270, 108, SIDE, SIDE);
            if(id == 1) rig.planes[2].second[1](cv::Rect(place.x - 40, place.y - 20, SIDE + 80, SIDE + 40)) = 0;  // Nothing in front of it
            mask(place) = 255, texture(place) = 255;
            texture(cv::Rect(place.x + CELL, place.y + CELL, 6 * CELL, 6 * CELL)) = 0;
            for(int i = 0; i < 16; ++i)
                if(codes[id][i] == '1') texture(cv::Rect(place.x + (2 + i % 4) * CELL, place.y + (2 + i / 4) * CELL, CELL, CELL)) = 255;
            const double middle = 4 * CELL - 0.5;
            centers[id] = cv::Vec3d((place.x + middle - TW / 2.) / F, (place.y + middle - TH / 2.) / F, 1) * z;
        }
        return centers;
    }
    cv::Point pixel(Socket socket, const cv::Vec3d& point) const {
        const auto& c = rig.cameras.at(socket);
        const cv::Vec3d p = c.k * (c.r * point + c.t);
        return {static_cast<int>(p[0] / p[2]), static_cast<int>(p[1] / p[2])};
    }
};

TEST_CASE("an image set counts for the calibration only when two cameras see each marker one time and large enough") {
    Scene s;
    dai::WorldConstraints c;
    c.markerDistances = {{0, 1, static_cast<float>(s.distance)}};
    Driver d(s.images, s.truth, s.start, [&](Driver& x) { x.node->setWorldConstraints(c); });
    const auto whole = s.images;
    enum View { SEEN, HIDDEN, SMALL, TWICE };
    int sets = 0;
    std::shared_ptr<dai::CoverageData> last;
    Rand r(5);
    std::vector<std::array<View, 2>> cases(4, {SEEN, SEEN});  // Of marker 1 in left and right: each combination, and some more good ones
    for(int n = 0; n < 16; ++n) cases.push_back({View(n / 4), View(n % 4)});
    for(int n = static_cast<int>(cases.size()) - 1; n > 0; --n) std::swap(cases[static_cast<size_t>(n)], cases[static_cast<size_t>(r.integer(0, n))]);
    for(size_t i = 0; i < cases.size(); ++i) {
        const auto& views = cases[i];
        double smallPx = 0;
        d.images = std::make_shared<dai::MessageGroup>();
        for(size_t side = 0; side < 2; ++side) {
            const auto& [name, socket] = INPUTS[side];
            const auto view = views[side];
            const auto seen = std::static_pointer_cast<dai::ImgFrame>(whole->group.at(name));
            auto image = seen->getCvFrame().clone();
            const cv::Rect place(s.pixel(socket, s.markers[1]) - cv::Point(SIDE / 2, SIDE / 2), cv::Size(SIDE, SIDE));
            const cv::Mat marker = image(place).clone();
            if(view == TWICE) marker.copyTo(image(place - cv::Point(SIDE, 0)));
            if(view == HIDDEN || view == SMALL) image(place + cv::Size(8, 8) - cv::Point(4, 4)) = 128;
            if(view == SMALL) {
                const int inner = 3 * CELL + 1;
                cv::resize(marker, image(cv::Rect(place.tl(), cv::Size(inner, inner))), {inner, inner}, 0, 0, cv::INTER_AREA);
                smallPx = std::max(smallPx, 6 * CELL * s.rig.cameras.at(socket).k(0, 0) / F * inner / SIDE);  // The width: the height has more pixels
            }
            auto f = std::make_shared<dai::ImgFrame>(*seen);
            f->setCvFrame(image, dai::ImgFrame::Type::GRAY8);
            d.images->add(name, f);
        }
        const int command = r.integer(0, 2);  // Load, calibrate continuously, or forget the older sets first
        CAPTURE(i, views[0], views[1], command);
        if(command == 2) d.step(Control::resetData()), sets = 0;
        const auto t = d.step(command == 1 ? Control::startCalibration(0) : Control::loadImage());
        if(command == 1) d.node->inputControl.send(Control::stopCalibration()), d.step();
        const bool accepted = views[0] == SEEN && views[1] == SEEN;
        const bool small = smallPx > 0;
        sets += accepted;
        REQUIRE(t.coverages.size() == 1);
        REQUIRE(t.coverages[0]->markers);
        const auto& m = *t.coverages[0]->markers;
        CHECK((m.accepted == accepted && m.requiredMarkers == std::vector<int32_t>{0, 1}));
        CHECK(m.missingMarkers == (accepted ? std::vector<int32_t>{} : std::vector<int32_t>{1}));
        CHECK(m.observationSets == uint32_t(sets));
        std::vector<Socket> seen;
        for(size_t side = 0; side < 2; ++side)
            if(views[side] == SEEN) seen.push_back(INPUTS[side].second);
        CHECK((m.seenBy.at(0).size() == 2 && (m.seenBy.count(1) ? m.seenBy.at(1) : std::vector<Socket>{}) == seen));
        CHECK(m.tooSmallPx.size() == size_t(small));
        if(small) CHECK_THAT(m.tooSmallPx.at(1), WithinAbs(smallPx, 2));  // Each of the two corners is less than 1 px off
        if(!accepted) {                                                   // Both messages come, and the data stays as it was
            REQUIRE(t.results.size() == 1);
            CHECK(t.results[0]->info == std::string("Image set skipped: markers not seen by two cameras: 1") + (small ? " (too small: 1)" : ""));
            const auto numbers = [](const dai::CoverageData& x) {
                return std::tuple(x.coveragePerCellA, x.coveragePerCellB, x.coveragePerCell, x.meanCoverage, x.coverageAcquired, x.dataAcquired);
            };
            CHECK(numbers(*t.coverages[0]) == numbers(last ? *last : dai::CoverageData{}));
        } else {
            CHECK(t.results.size() == size_t(command == 1));
            last = t.coverages[0];
        }
    }
}

TEST_CASE("a calibration that contradicts a measured length is refused, and the message names the length") {
    Scene s;
    for(const auto& wrong : std::vector<std::array<double, 3>>{{1, 1, 1}, {1.3, 1, 1}, {1, 1.3, 1}, {1, 1, 0.7}, {1.3, 1.3, 1}}) {
        CAPTURE(wrong);
        const std::array<std::string, 3> names = {"the distance between markers 0 and 1", "the distance between marker 0 and CAM_A", "the size of marker 1"};
        dai::WorldConstraints c;
        c.markerDistances = {{0, 1, static_cast<float>(wrong[0] * s.distance)}};
        c.socketDistances = {{0, Socket::CAM_A, static_cast<float>(wrong[1] * s.toA)},
                             {1, Socket::CAM_B, static_cast<float>(cv::norm(s.markers[1]))}};  // CAM_B is the origin
        c.markerSizes = {{1, static_cast<float>(wrong[2] * s.size)}};
        Driver d(s.images, s.truth, s.start, [&](Driver& x) { x.node->setWorldConstraints(c); });
        d.step(Control::loadImage());
        const auto result = d.step(Control::calibrate(true)).results.at(0);
        CAPTURE(result->info);
        const bool fits = wrong == std::array<double, 3>{1, 1, 1};
        REQUIRE(result->calibrationData.has_value() == fits);
        if(fits) {
            const auto [r, t] = poseOf(result->calibrationData->newCalibration, Socket::CAM_B, Socket::CAM_C);
            checkRotation(r, poseOf(s.truth, Socket::CAM_B, Socket::CAM_C).first);
            continue;
        }
        CHECK_THAT(result->info, Catch::Matchers::StartsWith("World constraints could not be validated: the "));
        for(size_t i = 0; i < 3; ++i) CHECK((result->info.find(names[i] + " is configured as") != std::string::npos) == (wrong[i] != 1));
        CHECK((result->info.find("; ") != std::string::npos) == (wrong[0] * wrong[1] > 1.4));  // Two names in one message
    }
}

TEST_CASE("a constraint with a camera that has no calibration stops the start and names the calibrated cameras") {
    Scene s;
    dai::WorldConstraints c;
    c.socketDistances = {{0, Socket::CAM_D, 1}};
    CHECK_THROWS_WITH(Driver(s.images, s.truth, s.start, [&](Driver& x) { x.node->setWorldConstraints(c); }),
                      Catch::Matchers::ContainsSubstring("socket CAM_D") && Catch::Matchers::ContainsSubstring("CAM_A, CAM_B, CAM_C"));
}

// The last case: the policy stays for the whole process
TEST_CASE("the threads of the calibration library have the number, the niceness and the CPUs of the thread policy") {
    Scene s;
    cpu_set_t all, first;
    REQUIRE(sched_getaffinity(0, sizeof(all), &all) == 0);
    uint32_t cpu = 0;
    while(!CPU_ISSET(cpu, &all)) ++cpu;
    CPU_ZERO(&first);
    CPU_SET(cpu, &first);
    const auto check = [&](const dai::DynamicCalibrationThreadPolicy& policy, const cpu_set_t& cpus, int niceness) {
        Driver d(s.images, s.truth, s.start, [&](Driver& x) { x.node->setThreadPolicy(policy); });
        d.step(Control::loadImage());
        int workers = 0;
        for(const auto& thread : std::filesystem::directory_iterator("/proc/self/task")) {
            std::string name;
            std::getline(std::ifstream(thread.path() / "comm"), name);
            if(name != "dcl-worker") continue;
            const auto id = static_cast<pid_t>(std::stoi(thread.path().filename()));
            cpu_set_t own;
            REQUIRE(sched_getaffinity(id, sizeof(own), &own) == 0);
            CHECK((CPU_EQUAL(&own, &cpus) && getpriority(PRIO_PROCESS, id_t(id)) == niceness));
            ++workers;
        }
        return workers;
    };
    const int cpus = static_cast<int>(std::thread::hardware_concurrency()), threads = std::clamp(cpus, 2, 3), before = getpriority(PRIO_PROCESS, 0);
    CHECK(check({std::nullopt, 1, std::nullopt, std::vector<uint32_t>{cpu}}, first, before) == 2);
    CHECK(check({threads, 1, 19, std::nullopt}, first, 19) == threads);
    CHECK(check({0, cpus + 1, std::nullopt, std::vector<uint32_t>{}}, all, 19) == threads);  // A count that is not possible and an empty field change nothing
}
