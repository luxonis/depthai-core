#include "point_cloud_host.hpp"

namespace {
int warningsIn(const Logs& logs) {
    std::lock_guard<std::mutex> lock(logs.state->mtx);
    const auto& all = logs.state->all;
    return static_cast<int>(std::count_if(all.begin(), all.end(), [](const auto& m) { return m.level >= dai::LogLevel::WARN; }));
}
Scene sceneUpTo(Rand& r, int maxW, int maxH) {
    const int w = r.integer(1, maxW), h = r.integer(1, maxH);
    return Scene(r, w, h);
}
std::array<float, 6> boxOf(const std::vector<dai::Point3f>& points) {
    std::array<float, 6> box{};
    if(points.empty()) return box;
    box = {points[0].x, points[0].y, points[0].z, points[0].x, points[0].y, points[0].z};
    for(const auto& p : points)
        for(size_t axis = 0; axis < 3; ++axis) {
            const float v = axis == 0 ? p.x : axis == 1 ? p.y : p.z;
            box[axis] = std::min(box[axis], v), box[axis + 3] = std::max(box[axis + 3], v);
        }
    return box;
}
}  // namespace

TEST_CASE("the cloud of the node is the clouds of its depth streams one after the other, each in the reference frame") {
    const unsigned seed = seeds(12);
    Rand r(seed);
    Host host;
    const int streams = r.integer(1, 4), colorMode = static_cast<int>(seed / 5 % 3);
    const std::function<void()> backends[] = {[] {},
                                              [&] { host.node->setNumThreads(3); },
                                              [&] { host.node->useCPUMT(5); },
                                              [&] { host.node->setBackend(dai::Backend::AUTO).setNumThreads(3); },
                                              [&] { host.node->setBackend(dai::Backend::GPU); }};
    const auto backend = seed % 5;
    if(seed == 0) {
        dai::Pipeline idle(false);
        auto& late = idle.create<Cloud>()->getDepthInput("late");
        for(int64_t n = 1; n <= 6; ++n) late.send(numbered(n));
        CHECK(drain(late) == std::vector<int64_t>{3, 4, 5, 6});
    }
    backends[backend]();
    CHECK(host.node->getBackend() == (backend >= 3 ? dai::Backend::GPU : dai::Backend::CPU));
    for(int group = 0; group < 3; ++group) {
        std::vector<Input> in;
        std::vector<Matx44d> poses;
        bool colored = colorMode > 0, sameWidth = true;
        const int width = r.integer(1, 64);
        unsigned height = 0;
        std::vector<std::string> names;
        for(int n = 0; n < streams; ++n) {
            const int w = r.integer(0, 2) ? width : r.integer(1, 64), h = r.integer(1, 40);
            const Scene s(r, w, h);
            poses.push_back(r.integer(0, 3) ? pose(r, 500) : Matx44d::eye());
            names.push_back(n ? "stream" + std::to_string(n) : "");
            in.push_back({names[n], s, extrinsicsOf(poses[n], Socket::CAM_A, "dev0")});
            if(colorMode) in[n].color = rawFrame(s.color, dai::ImgFrame::Type::RGB888i);
            int bad = 0;
            if(colorMode == 2) bad = n == 0 && seed % 12 >= 10 ? static_cast<int>(seed % 12) - 9 : r.integer(0, 2) == 0 ? r.integer(1, 2) : 0;
            if(bad) {
                in[n].color =
                    bad == 1 ? rawFrame(s.color, dai::ImgFrame::Type::BGR888i) : rawFrame(randomImage(r, s.w + 1, s.h, CV_8UC3), dai::ImgFrame::Type::RGB888i);
                colored = false;
            }
            sameWidth = sameWidth && s.w == in[0].scene.w;
            height += s.h;
        }
        const auto [unit, k] = UNITS[r.integer(0, 4)];
        const bool organized = r.integer(0, 1), clipped = r.integer(0, 1);
        const double low = clipped ? r.integer(1, 30000) : 0, high = clipped ? r.integer(30000, 65535) : 65535;
        dai::PointCloudConfig config;
        config.setOrganized(organized)
            .setLengthUnit(unit)
            .setMinDistance(clipped ? static_cast<float>(low * k) : 0)
            .setMaxDistance(clipped ? static_cast<float>(high * k) : 0);
        if(group == 0)
            *host.node->initialConfig = config;
        else
            host.node->inputConfig.send(std::make_shared<dai::PointCloudConfig>(config));

        const auto cloud = host.cloud(in);
        CHECK(host.node->getDepthInputNames() == names);
        CHECK(&host.node->getDepthInput("") == &host.node->inputDepth);
        CHECK(cloud->isColor() == colored);
        CHECK(wrongPoints(in, *cloud, poses, k, organized, low, high) == 0);

        const auto points = cloud->getPoints();
        const bool rows = organized && sameWidth;
        CHECK(cloud->getWidth() == (rows ? static_cast<size_t>(in[0].scene.w) : points.size()));
        CHECK(cloud->getHeight() == (rows ? height : 1u));
        CHECK(cloud->getTimestamp() == host.sent.back()->getTimestamp());
        for(const auto& frame : host.sent) {
            bool timedOut = false;
            const auto passed = host.passed->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
            REQUIRE(passed != nullptr);
            CHECK(passed == frame);
        }
        const auto reference = cloud->getTransformation().getExtrinsics();
        CHECK(reference.toDeviceId == "dev0");
        CHECK(reference.toCameraSocket == Socket::CAM_A);
        CHECK(std::array{cloud->getMinX(), cloud->getMinY(), cloud->getMinZ(), cloud->getMaxX(), cloud->getMaxY(), cloud->getMaxZ()} == boxOf(points));
        CHECK(cloud->getInstanceNum() == host.sent[0]->getInstanceNum());
        const auto size = cloud->getTransformation().getSize();
        if(streams == 1) {
            CHECK(cloud->getSequenceNum() == host.sent[0]->getSequenceNum());
            CHECK(size == host.sent[0]->transformation.getSize());
            CHECK(cloud->getTransformation().getIntrinsicMatrix() == host.sent[0]->transformation.getIntrinsicMatrix());
        } else {
            CHECK(size == std::pair<size_t, size_t>(cloud->getWidth(), cloud->getHeight()));
        }
        CHECK(maxDiff(reference.getTransformationMatrix(false, Unit::MILLIMETER), toMat4(streams == 1 ? poses[0] : Matx44d::eye())) < 1e-3);
        if(group < 2) continue;

        auto shorter = in;
        for(auto& i : shorter) {
            i.transformation = transformationOf(i.scene, i.extrinsics);
            i.scene.h = (i.scene.h + 1) / 2;
            i.scene.depth = i.scene.depth.rowRange(0, i.scene.h);
            if(i.color) i.color = rawFrame(i.scene.color.rowRange(0, i.scene.h), dai::ImgFrame::Type::RGB888i);
        }
        for(const auto& inputs : {shorter, in}) CHECK(wrongPoints(inputs, *host.cloud(inputs), poses, k, organized, low, high) == 0);
    }
}

TEST_CASE("six pixels 200 mm behind the reference with depth limits of 100 and 110 mm give two cells of 20 mm with the mean point and colour") {
    Rand r(1);
    Scene s(r, 6, 1);
    s.lens.clear();
    s.change = Matx33d::eye();
    s.lensMatrix = Matx33d(100, 0, 2, 0, 100, 0, 0, 0, 1);
    s.depth = (cv::Mat_<uint16_t>(1, 6) << 99, 100, 102, 110, 111, 0);
    s.color = cv::Mat(1, 6, CV_8UC3, cv::Scalar(0, 0, 0));
    const uint8_t colors[4][3] = {{0, 0, 0}, {10, 20, 30}, {20, 40, 60}, {40, 80, 100}};
    for(int x = 0; x < 4; ++x) s.color.at<cv::Vec3b>(0, x) = cv::Vec3b(colors[x][0], colors[x][1], colors[x][2]);
    Matx44d behind = Matx44d::eye();
    behind(2, 3) = 200;
    Input in{"", s, extrinsicsOf(behind, Socket::CAM_A, "dev0")};
    in.color = rawFrame(s.color, dai::ImgFrame::Type::RGB888i);
    Host host;
    host.node->initialConfig->setMinDistance(100).setMaxDistance(110).setVoxelSize(20);
    auto cells = host.cloud({in})->getPointsRGB();
    VoxelModel::sort(cells);
    REQUIRE(cells.size() == 2);
    CHECK_THAT(static_cast<double>(cells[0].x), WithinAbs(-1, 1e-4));
    CHECK(cells[0].z == 300);
    CHECK_THAT(static_cast<double>(cells[1].x), WithinAbs(0.55, 1e-4));
    CHECK(cells[1].z == 306);
    CHECK((cells[0].r == 10 && cells[0].g == 20 && cells[0].b == 30 && cells[0].a == 255));
    CHECK((cells[1].r == 30 && cells[1].g == 60 && cells[1].b == 80 && cells[1].a == 255));
}

TEST_CASE("the voxel size gives the mean of the points of each cell over all streams, and organized clouds ignore it") {
    const unsigned seed = seeds(12);
    Rand r(seed);
    Host host;
    const int streams = seed < 6 ? 1 : r.integer(1, 3);
    const bool colored = r.integer(0, 1), organized = seed == 6 || (seed > 6 && r.integer(0, 3) == 0);
    std::vector<Input> in;
    for(int n = 0; n < streams; ++n) {
        in.push_back({n ? "stream" + std::to_string(n) : "", sceneUpTo(r, 64, 40), extrinsicsOf(pose(r, 500), Socket::CAM_A, "dev0")});
        if(colored) in[n].color = rawFrame(in[n].scene.color, dai::ImgFrame::Type::RGB888i);
    }
    auto& config = *host.node->initialConfig;
    config.setOrganized(organized).setMinDistance(1);
    const auto all = host.cloud(in);
    for(const auto edge : {static_cast<float>(r.real(2000, 20000)), static_cast<float>(r.real(20000, 60000))}) {
        host.node->inputConfig.send(std::make_shared<dai::PointCloudConfig>(dai::PointCloudConfig(config).setVoxelSize(edge)));
        const auto merged = host.cloud(in);
        CHECK(merged->isColor() == colored);
        const auto check = [&](const auto& points, auto got) {
            if(!organized) VoxelModel::sort(got);
            CHECK(
                sameBytes(got, organized ? points : VoxelModel().add(points, edge).template centroids<typename std::decay_t<decltype(points)>::value_type>()));
        };
        colored ? check(all->getPointsRGB(), merged->getPointsRGB()) : check(all->getPoints(), merged->getPoints());
    }
}

TEST_CASE("a pose that only moves along x is applied, as the pose of the frame and as the config matrix") {
    Rand r(1);
    const Scene s(r, 9, 7);
    Matx44d shift = Matx44d::eye();
    shift(0, 3) = 75;
    for(const bool asConfig : {false, true}) {
        CAPTURE(asConfig);
        Host host;
        if(asConfig) host.node->initialConfig->setTransformationMatrix(toMat4(shift));
        const std::vector<Input> in = {{"", s, extrinsicsOf(asConfig ? Matx44d::eye() : shift, Socket::CAM_A, "dev0")}};
        CHECK(wrongPoints(in, *host.cloud(in), {shift}, 1, false) == 0);
    }
}

TEST_CASE("the thread count of the node is 1 for the CPU method, else the set count and at least 1") {
    dai::Pipeline pipeline(false);
    const auto node = pipeline.create<Cloud>();
    node->useCPUMT(5);
    CHECK(node->getNumThreads() == 5);
    node->useCPU();
    CHECK(node->getNumThreads() == 1);
    node->setBackend(dai::Backend::GPU).setNumThreads(3);
    CHECK(node->getNumThreads() == 3);
    node->useCPUMT(0);
    CHECK(node->getNumThreads() == 1);
    node->setBackend(dai::Backend::CPU).setNumThreads(4);
    CHECK(node->getNumThreads() == 4);
}

TEST_CASE("each route to the target frame gives the pose that the calibrations multiply to") {
    using Housing = dai::HousingCoordinateSystem;
    const unsigned seed = seeds(30);
    Rand r(seed);
    const auto [unit, k] = UNITS[r.integer(0, 4)];
    const int kind = seed == 0 ? 2 : seed < 3 ? 1 : seed == 3 ? 0 : r.integer(0, 3), from = r.integer(0, 1);
    const int target = seed == 1 ? 1 - from : seed == 2 ? from : r.integer(0, 1), first = r.integer(0, 1);
    const bool named = seed < 3 || (seed > 3 && kind != 3 && r.integer(0, 1));
    const bool spec = seed == 3 || (seed > 3 && !named && kind != 3 && r.integer(0, 1));
    const auto housing = r.integer(0, 1) ? Housing::VESA_B : Housing::AUTO;
    const auto withDesign = [&](dai::Extrinsics e, Matx44d& m) {
        e.specTranslation = {static_cast<float>(r.real(1, 50)), static_cast<float>(r.real(1, 50)), static_cast<float>(r.real(1, 50))};
        const double mm = e.lengthUnit == Unit::CENTIMETER ? 10 : 1;
        if(spec) {
            const auto design = xyzOf(e.specTranslation);
            for(int i = 0; i < 3; ++i) m(i, 3) = design[i] * mm;
        }
        return e;
    };
    Matx44d bToA[2], housingToA[2];
    Host host;
    for(int d = 0; d < 2; ++d) {
        bToA[d] = pose(r, 100);
        housingToA[d] = pose(r, 100);
        dai::EepromData eeprom;
        eeprom.cameraData[Socket::CAM_A].extrinsics.toCameraSocket = Socket::AUTO;
        auto& camera = eeprom.cameraData[Socket::CAM_B].extrinsics = dai::Extrinsics(toMat4(scaled(bToA[d], 0.1)), Socket::CAM_A);
        if(kind == 2)
            camera.specTranslation = camera.translation;
        else
            camera = withDesign(camera, bToA[d]);
        eeprom.housingExtrinsics = dai::Extrinsics(toMat4(scaled(housingToA[d], 0.1)), Socket::CAM_A);
        eeprom.housingExtrinsics.specTranslation = eeprom.housingExtrinsics.translation;
        if(housing == Housing::VESA_B) {
            eeprom.productName = "OAK-4-D-AF";
            const auto p = housingToA[d] * cv::Vec4d(37.5, -11.23, -64.03, 0);
            for(int i = 0; i < 3; ++i) housingToA[d](i, 3) = p[i];
        }
        host.node->setDeviceCalibration("dev" + std::to_string(d), dai::CalibrationHandler(eeprom));
    }
    const auto link = pose(r, 500), custom = pose(r, 500);
    host.pipeline.setMultiDeviceCalibration(
        {{"dev" + std::to_string(from), Socket::CAM_A, extrinsicsOf(link, Socket::CAM_A, "dev" + std::to_string(1 - from))}});

    const std::string device = "dev" + std::to_string(named ? target : first);
    const Socket sockets[] = {Socket::CAM_A, Socket::CAM_B};
    auto& config = *host.node->initialConfig;
    if(kind == 3)
        config.setTransformationMatrix(toMat4(scaled(custom, k)));
    else
        host.node->setTargetCoordinateSystem("dev7", Socket::CAM_D);
    if(kind == 2)
        named  ? host.node->setTargetCoordinateSystem(device, housing)
        : spec ? host.node->setTargetCoordinateSystem(housing, true)
               : host.node->setTargetCoordinateSystem(housing);
    else if(kind != 3)
        named  ? host.node->setTargetCoordinateSystem(device, sockets[kind])
        : spec ? host.node->setTargetCoordinateSystem(sockets[kind], true)
               : host.node->setTargetCoordinateSystem(sockets[kind]);
    if(spec && (seed == 3 || r.integer(0, 1))) kind == 2 ? host.node->setTargetCoordinateSystem(housing) : host.node->setTargetCoordinateSystem(sockets[kind]);
    config.setLengthUnit(unit);

    std::vector<Input> in;
    std::vector<Matx44d> total, route;
    const int streams = seed < 3 ? 2 : r.integer(1, 2);
    for(int n = 0; n < streams; ++n) {
        const int reference = seed == 0 ? n : seed < 3 ? (n ? 1 - from : from) : named ? r.integer(0, 1) : first, goal = named ? target : reference;
        const int socket = kind == 3 ? 0 : r.integer(0, 1);
        auto toRef = pose(r, 500);
        const auto extrinsics = withDesign(extrinsicsOf(toRef, sockets[socket], "dev" + std::to_string(reference)), toRef);
        const auto toA = socket ? bToA[reference] : Matx44d::eye();
        const auto across = reference == goal ? Matx44d::eye() : reference == from ? link : link.inv();
        const auto toGoal = kind == 0 ? Matx44d::eye() : kind == 1 ? bToA[goal].inv() : housingToA[goal].inv();
        route.push_back(kind == 3 ? custom : toGoal * across * toA);
        total.push_back(route[n] * toRef);
        in.push_back({n ? "second" : "", sceneUpTo(r, 20, 20), extrinsics});
    }
    const auto cloud = host.cloud(in);
    CHECK(wrongPoints(in, *cloud, total, k, false) == 0);
    const auto metadata = cloud->getTransformation().getExtrinsics();
    CHECK(metadata.toDeviceId == device);
    CHECK(metadata.toCameraSocket == (kind == 3 ? Socket::CAM_A : kind == 2 ? Socket::AUTO : sockets[kind]));
    CHECK(maxDiff(metadata.getTransformationMatrix(false, Unit::MILLIMETER), toMat4(route[0])) < 20 * 1.2e-7 * 1000);
}

TEST_CASE("a new config or calibration is used from the next group, also when the camera did not change") {
    Rand r(seeds(12));
    const bool own = r.integer(0, 1);
    Host host;
    const auto T = pose(r, 500);
    const std::vector<Input> in = {{"", Scene(r, 9, 7), extrinsicsOf(T, Socket::CAM_A, r.integer(0, 1) ? "dev0" : "")}};
    Matx44d bToA;
    const auto calibrate = [&] {
        bToA = pose(r, 100);
        dai::EepromData eeprom;
        eeprom.cameraData[Socket::CAM_A].extrinsics.toCameraSocket = Socket::AUTO;
        eeprom.cameraData[Socket::CAM_B].extrinsics = dai::Extrinsics(toMat4(scaled(bToA, 0.1)), Socket::CAM_A);
        const dai::CalibrationHandler calibration(eeprom);
        own ? host.node->setDeviceCalibration(in[0].extrinsics.toDeviceId, calibration) : host.pipeline.setCalibrationData(calibration);
    };
    if(own) host.pipeline.setCalibrationData(dai::CalibrationHandler());
    calibrate();
    host.node->setTargetCoordinateSystem(Socket::CAM_B);
    auto [unit, k] = UNITS[0];
    for(int group = 0; group < 8; ++group) {
        const int change = r.integer(0, 2);
        if(change == 1) calibrate();
        if(change == 2) {
            std::tie(unit, k) = UNITS[r.integer(0, 4)];
            host.node->inputConfig.send(std::make_shared<dai::PointCloudConfig>(dai::PointCloudConfig(*host.node->initialConfig).setLengthUnit(unit)));
        }
        CHECK(wrongPoints(in, *host.cloud(in), {bToA.inv() * T}, k, false) == 0);
    }
}

TEST_CASE("a group that has no correct cloud gives no cloud, and the next group gives its own") {
    const std::string reason = GENERATE("another reference in stream 3",
                                        "no reference",
                                        "short data",
                                        "wrong type",
                                        "no group",
                                        "empty group",
                                        "no picture",
                                        "no link",
                                        "no link to the target",
                                        "no link from the reference",
                                        "two separate links");
    CAPTURE(reason);
    Rand r(1);
    Host host;
    host.node->setLogLevel(dai::LogLevel::WARN);
    const Logs logs;
    const bool link = reason.find("link") != std::string::npos;
    const auto T = pose(r, 100), L = pose(r, 100);
    std::vector<Input> good = {{"", Scene(r, 9, 7), extrinsicsOf(T, Socket::CAM_A, "dev0")}};
    if(reason == "another reference in stream 3")
        for(const auto name : {"second", "third"}) good.push_back({name, Scene(r, 9, 7), good[0].extrinsics});
    auto bad = good;
    if(reason == "another reference in stream 3") bad[2].extrinsics.toDeviceId = "dev1";
    if(reason == "no reference") bad[0].extrinsics.toCameraSocket = Socket::AUTO;
    if(reason == "short data") bad[0].missingBytes = 1;
    if(reason == "wrong type") bad[0].type = dai::ImgFrame::Type::GRAYF16;
    const auto linked = [&](const std::string& from, const std::string& to) {
        return dai::MultiDeviceExtrinsics{from, Socket::CAM_A, extrinsicsOf(L, Socket::CAM_A, to)};
    };
    if(link) {
        host.node->setTargetCoordinateSystem("dev1", Socket::CAM_A);
        dai::EepromData eeprom;
        eeprom.cameraData[Socket::CAM_A];
        host.node->setDeviceCalibration("dev1", dai::CalibrationHandler(eeprom));
        if(reason == "no link to the target") host.pipeline.setMultiDeviceCalibration({linked("dev0", "dev2")});
        if(reason == "no link from the reference") host.pipeline.setMultiDeviceCalibration({linked("dev1", "dev2")});
        if(reason == "two separate links") host.pipeline.setMultiDeviceCalibration({linked("dev0", "dev2"), linked("dev1", "dev3")});
    }
    auto group = std::make_shared<dai::MessageGroup>();
    if(reason == "no picture") group->add("depth", std::make_shared<dai::Buffer>());
    const bool direct = reason == "no group" || reason == "empty group" || reason == "no picture";
    if(direct) {
        host.cloud(good);
        host.node->getInputRef("inSync")->send(reason == "no group" ? std::make_shared<dai::Buffer>() : std::static_pointer_cast<dai::Buffer>(group));
    } else {
        host.send(bad);
    }
    if(reason != "no group") logs.wait("PointCloud: ");
    const std::map<std::string, std::string> told = {{"no link", "requires a multi-device calibration on the pipeline"},
                                                     {"no link to the target", "device 'dev1' is not part of the multi-device calibration"},
                                                     {"no link from the reference", "device 'dev0' is not part of the multi-device calibration"},
                                                     {"two separate links", "devices 'dev0' and 'dev1' are not connected"}};
    if(link) CHECK(logs.count(told.at(reason)) == 1);
    if(link) host.pipeline.setMultiDeviceCalibration({linked("dev0", "dev1")});
    const auto cloud = host.cloud(good);
    CHECK(wrongPoints(good, *cloud, std::vector<Matx44d>(3, link ? L * T : T), 1, false) == 0);
    CHECK(cloud->getTimestamp() == host.sent.back()->getTimestamp());
}

TEST_CASE("a problem that stops the clouds is told once each time it begins, each other problem at least once, and a good group gives no warning") {
    using Type = dai::ImgFrame::Type;
    const auto [name, text] = GENERATE(table<std::string, std::string>({{"nothing", ""},
                                                                        {"other device", "is expressed relative to"},
                                                                        {"no reference", "cannot initialize depth stream"},
                                                                        {"colour type", "not every depth stream has a usable color"},
                                                                        {"colour size", "does not match depth"},
                                                                        {"colour pose", "extrinsics differ"},
                                                                        {"colour lens", "not aligned"},
                                                                        {"width", "differ in width"},
                                                                        {"transformation size", "its transformation is for"},
                                                                        {"voxel size", "ignoring voxel size"}}));
    const std::string cause = name;
    const bool stops = cause == "other device" || cause == "no reference", colored = GENERATE(false, true);
    if(colored ? cause == "transformation size" : cause.find("colour") == 0) return;
    const int broken = static_cast<int>((cause.size() + (colored ? 1 : 0)) % 2);
    CAPTURE(cause, colored, broken);
    Rand r(1);
    Host host;
    host.node->useCPUMT(2);
    const Logs logs;
    host.node->setLogLevel(dai::LogLevel::TRACE);
    auto& config = *host.node->initialConfig;
    config.setOrganized(true);
    const auto T = extrinsicsOf(pose(r, 100), Socket::CAM_A, "dev0");
    const std::vector<Input> good = {{"", Scene(r, 9, 7), T}, {"second", Scene(r, 9, 7), T}};
    int clouds = 0;
    for(const bool bad : {false, true, true, false, true, false}) {
        const auto is = [&, bad = bad](const char* c) { return bad && cause == c; };
        auto in = good;
        auto& b = in[broken];
        if(is("other device")) b.extrinsics.toDeviceId = "dev1";
        if(is("no reference")) b.extrinsics.toCameraSocket = Socket::AUTO;
        if(is("width")) b.scene = Scene(r, 5, 7);
        if(is("transformation size")) b.transformation = transformationOf(Scene(r, 19, 7), T);
        if(cause == "voxel size") host.node->inputConfig.send(std::make_shared<dai::PointCloudConfig>(dai::PointCloudConfig(config).setVoxelSize(bad ? 5 : 0)));
        for(auto& i : in) {
            if(!colored) break;
            const bool here = &i == &b;
            i.color = rawFrame(here && is("colour size") ? cv::Mat(i.scene.color.rowRange(0, 6)) : i.scene.color,
                               here && is("colour type") ? Type::BGR888i : Type::RGB888i);
            auto other = i;
            if(here && is("colour pose")) other.extrinsics.translation.x += 10;
            if(here && is("colour lens")) other.scene.lensMatrix(0, 0) *= 1.5;
            i.color->setTransformation(transformationOf(other.scene, other.extrinsics));
        }
        const int before = warningsIn(logs);
        if(bad && stops) {
            host.send(in);
            continue;
        }
        host.cloud(in);
        logs.wait("PointCloud took ", ++clouds);
        if(!bad && !stops) CHECK(warningsIn(logs) == before);
    }
    if(stops) CHECK((logs.count(text) == 2 && warningsIn(logs) == 2));
    if(!stops && cause != "nothing") CHECK(logs.count(text) > 0);
}
