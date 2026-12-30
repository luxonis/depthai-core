#include "rig.hpp"

TEST_CASE("DynamicCalibration answers each command of a random sequence as its state table says") {
    using Mode = Control::PerformanceMode;
    Rand r(922);
    const Rig rig(r);
    auto truth = rig.calibration(), wrong = knocked(r, rig);
    truth.setBoardInfo("truth", "");
    wrong.setBoardInfo("wrong", "");
    std::string installed = "wrong";
    Driver d(rig.images(), truth, wrong);
    int loaded = 0, solved = 0, refused = 0, stopped = 0;
    bool running = false, loads = false, skipChecks = false;  // loads: loadImagePeriod is 0, not infinite
    float perPair = 0;                                        // Percent of the data that a calibration with checks needs. Each pair of images is the same
    const auto both = d.images, half = std::make_shared<dai::MessageGroup>(*both);
    half->group.erase("right");
    struct Step {
        int command;
        bool flag, whole = true;  // Not whole: the right image is missing
    };
    std::vector<Step> sequence = {{0, false},
                                  {1, true},  // Two turns of a run, one of them without the right image
                                  {6, true, false},
                                  {2, false},
                                  {3, false},
                                  {3, false, false},
                                  {4, true},
                                  {5, true},
                                  {5, false},
                                  {7, false},
                                  {8, false},
                                  {9, false}};
    const std::array<int, 15> COMMANDS = {0, 1, 1, 2, 3, 3, 3, 3, 3, 4, 5, 6, 7, 8, 9};
    for(int i = 0; i < 8; ++i) sequence.push_back({COMMANDS[static_cast<size_t>(r.integer(0, 14))], r.integer(0, 1) != 0, r.integer(0, 5) != 0});
    for(const Step& last : {Step{2, false}, {3, false}, {0, true}, {7, true}, {1, true}})
        sequence.push_back(last);  // Two solutions: forced, and without checks
    for(size_t i = 0; i < sequence.size(); ++i) {
        const auto [any, flag, whole] = sequence[i];
        const int command = any == 3 && running && loads ? 2 : any;  // A load in a run waits for a second pair
        const int before = loaded;
        size_t coverages = 0, results = 0, metrics = 0, qualities = 0;
        d.images = whole ? both : half;
        stopped += running && loads && command == 2;
        std::shared_ptr<Control> c;
        switch(command) {
            case 0:
                c = Control::calibrate(flag), results = 1, running = false;
                break;
            case 1:
                c = Control::startCalibration(flag ? 0.f : 1e6f, 0), running = true, loads = flag;
                break;
            case 2:
                c = Control::stopCalibration(), running = false;
                break;
            case 3:
                c = Control::loadImage(), coverages = 1;
                break;
            case 4:
                c = Control::computeCalibrationMetrics(flag ? truth : wrong), metrics = 1;
                break;
            case 5:
                installed = installed == "wrong" ? "truth" : "wrong";
                c = Control::applyCalibration(installed == "truth" ? truth : wrong, flag);
                break;
            case 6:
                c = Control::calibrationQuality(flag), qualities = 1;
                break;
            case 7:
                c = Control::setPerformanceMode(flag ? Mode::SKIP_CHECKS : Mode::DEFAULT), skipChecks = flag;
                break;
            case 8:
                c = Control::resetData(), loaded = 0;
                break;
            case 9:
                c = std::make_shared<Control>();
                break;
        }
        CAPTURE(i, command, flag, running, loads, before, skipChecks, perPair);
        const auto applied = d.calls("setCalibration").size(), flashed = d.calls("storeToEeprom").size();
        const bool works = running && loads && command != 9;  // An empty command uses the turn
        if(whole) coverages += works, results += works, loaded += static_cast<int>(coverages);
        const auto t = d.step(c);
        REQUIRE((t.coverages.size() == coverages && t.results.size() == results && t.metrics.size() == metrics && t.qualities == qualities));
        for(const auto& x : t.coverages) {
            if(perPair == 0) perPair = x->dataAcquired;
            CHECK_THAT(x->dataAcquired,
                       WithinAbs(skipChecks ? 0 : std::min(100.f, float(loaded) * perPair), 0.01));  // Without checks the library does not count
            CHECK_FALSE(x->coveragePerCellA.empty());
            CHECK((x->coveragePerCellA == x->coveragePerCell.at(Socket::CAM_B) && x->coveragePerCellB == x->coveragePerCell.at(Socket::CAM_C)));
        }
        for(const auto& x : t.metrics) {
            for(const double confidence : {x->dataConfidence, x->calibrationConfidence}) CHECK(((confidence > 0) == (before > 0) && confidence <= 1));
        }
        for(const auto& x : t.results) {
            const bool forced = skipChecks || (command == 0 && flag), enough = loaded > 0 && (forced || static_cast<float>(loaded) * perPair >= 100);
            REQUIRE(x->calibrationData.has_value() == enough);
            ++(enough ? solved : refused);
            if(!enough) {
                CHECK_FALSE(x->info.empty());
                continue;
            }
            running = false;
            CHECK(x->calibrationData->currentCalibration.getEepromData().boardName == installed);
            checkTruePose(*x, truth);
        }
        const bool flash = command == 5 && flag;
        REQUIRE((d.calls("setCalibration").size() == applied + (command == 5) && d.calls("storeToEeprom").size() == flashed + flash));
        if(command == 5) CHECK(d.calls("setCalibration").back() == installed);
        if(flash) CHECK(d.calls("storeToEeprom").back() == installed);
    }
    CHECK((solved > 1 && refused > 1 && stopped > 0));

    d.images = both;
    d.step(Control::stopCalibration()), d.step(Control::setPerformanceMode(Mode::DEFAULT));
    const int enough = std::max(loaded + 1, static_cast<int>(std::ceil(100 / perPair)));  // A run goes on until the data is enough
    ++loaded;
    for(auto t = d.step(Control::startCalibration(0)); loaded < 20 && !t.results.at(0)->calibrationData; t = d.step()) ++loaded;
    CHECK(loaded == enough);
    CHECK(d.step().results.empty());
}

TEST_CASE("DynamicCalibration starts exactly when it has two images of cameras in one calibrated chain") {
    Rand r(17);
    const Rig rig(r);
    const auto both = rig.images();
    const auto start = [&](const std::function<void(dai::MessageGroup&, dai::EepromData&)>& change) {
        const auto images = std::make_shared<dai::MessageGroup>(*both);
        auto eeprom = rig.calibration().getEepromData();
        change(*images, eeprom);
        Driver d(images, std::nullopt, dai::CalibrationHandler(eeprom));
        d.node->syncInput.send(images);
        return static_cast<int>(((*d.node).*open(Initialize()))()) == 0;  // Else the node ends
    };
    const auto linked = [](dai::EepromData& e, Socket from, Socket to) { e.cameraData.at(from).extrinsics.toCameraSocket = to; };
    CHECK(start([](auto&, auto&) {}));
    CHECK(start([](auto&, auto& e) { e.housingExtrinsics.toCameraSocket = Socket::CAM_D; }));  // It is not necessary
    CHECK_FALSE(start([](auto& images, auto&) { images.group.erase("left"); }));
    CHECK_FALSE(start([](auto& images, auto&) { images.group["left"] = numbered(1); }));
    CHECK_FALSE(start([](auto& images, auto&) {
        const auto other = std::make_shared<dai::ImgFrame>(*std::static_pointer_cast<dai::ImgFrame>(images.group["left"]));
        other->setInstanceNum(unsigned(Socket::CAM_D));
        images.group["left"] = other;
    }));
    CHECK_FALSE(start([&](auto&, auto& e) { linked(e, Socket::CAM_A, Socket::AUTO); }));   // Two chains
    CHECK_FALSE(start([&](auto&, auto& e) { linked(e, Socket::CAM_C, Socket::CAM_A); }));  // A ring
    CHECK_FALSE(start([&](auto&, auto& e) { linked(e, Socket::CAM_C, Socket::CAM_B); }));  // A ring behind the first camera
    CHECK_FALSE(start([&](auto&, auto& e) { linked(e, Socket::CAM_C, Socket::CAM_D); }));  // A camera without data
}

TEST_CASE("RVC2 does not flash a calibration with a distortion refinement, but it uses it") {
    Rand r(19);
    const Rig rig(r);
    dai::DistortionRefinement refinement;
    refinement.nx = refinement.ny = 4, refinement.gridBounds = {-1, -1, 1, 1}, refinement.coefficients.assign(32, 0);
    const auto images = rig.images();
    for(const auto platform : {X_LINK_MYRIAD_X, X_LINK_RVC4}) {
        for(const bool refined : {false, true}) {
            Driver d(images, rig.calibration(), rig.calibration(), [](Driver&) {}, platform);
            auto c = rig.calibration();
            if(refined) c.setDistortionRefinement(Socket::CAM_B, refinement);
            d.step(Control::applyCalibration(c, true));
            const auto calls = d.camera.calls("setCalibration");
            REQUIRE(calls.size() == 1);
            CHECK(calls[0].args.at(0).at("distortionRefinements").empty() == !refined);
            CHECK(d.calls("storeToEeprom").size() == size_t(!refined || platform == X_LINK_RVC4));
        }
    }
}

TEST_CASE("the thread of a DynamicCalibration answers until the stop, and a built pipeline keeps its settings") {
    Rand r(20);
    const Rig rig(r);
    Driver d(rig.images(), std::nullopt, rig.calibration());
    dai::WorldConstraints c;
    CHECK_THROWS_AS(d.node->setWorldConstraints(c), std::invalid_argument);  // Empty
    c.markerDistances = {{1, 2, 0.5f}};
    c.markerDistances[0].distance = -1;
    CHECK_THROWS(d.node->setWorldConstraints(c));
    c.markerDistances[0].distance = 1;
    auto left = d.node->left.createInputQueue(), right = d.node->right.createInputQueue();
    d.pipeline->start();
    CHECK(d.node->inputs.size() == 2);  // Nothing waits for the third image
    CHECK_THROWS(d.node->setWorldConstraints(c));
    CHECK_THROWS(d.node->clearWorldConstraints());
    CHECK_THROWS(d.node->setThreadPolicy({}));
    d.node->inputControl.send(Control::loadImage());
    CHECK(soon([&] {
        left->send(d.images->group.at("left")), right->send(d.images->group.at("right"));
        return d.coverages->has();
    }));
    d.pipeline->stop();
    d.pipeline->wait();

    dai::Pipeline without(false);  // Without a camera the node ends at once
    const auto node = without.create<DynamicCalibration>();
    without.start();
    node->wait();
    std::make_shared<DynamicCalibration>().reset();  // Nobody built this one
}
