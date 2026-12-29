#include "../../../helpers/fake_helpers.hpp"
#include "depthai/device/EepromError.hpp"

static Json sorted(Json data) {  // The cameras are in an unordered map
    if(data.is_object()) std::sort(data["cameraData"].begin(), data["cameraData"].end());
    return data;
}

struct Eeprom {  // The memory chips of the camera: one on the main board (AUTO), one on each camera module
    struct Area {
        Json data;
        bool operator==(const Area& o) const {
            return data == o.data;
        }
    };
    std::map<Socket, Area> user, factory;
    std::vector<Json> permissions;  // {factory, protected} of each write

    void connect(FakeCamera& camera) {
        const auto good = Json::array({true, ""});
        const auto read = [](std::map<Socket, Area>& area) {
            return [&area](const Json& args) {
                const auto& data = area[args.at(0)].data;
                return Json::array({!data.is_null(), data.is_null() ? "empty" : "", data.is_null() ? Json(dai::EepromData{}) : data});
            };
        };
        const auto raw = [](std::map<Socket, Area>& area) {
            return [&area](const Json& args) {
                const auto& data = area[args.at(0)].data;
                return Json::array({!data.is_null(), data.is_null() ? "empty" : "", data.is_null() ? std::vector<uint8_t>{} : Json::to_msgpack(data)});
            };
        };
        const auto store = [=](std::map<Socket, Area>& area) {
            return [=, &area](const Json& args) {
                area[args.at(3)].data = args.at(0), permissions.push_back({args.at(1), args.at(2)});
                return good;
            };
        };
        const auto clear = [=](std::map<Socket, Area>& area) {
            return [=, &area](const Json& args) {
                area[args.at(2)].data = {}, permissions.push_back({args.at(1), args.at(0)});
                return good;
            };
        };
        camera.on("readFromEeprom", read(user)), camera.on("readFromEepromFactory", read(factory));
        camera.on("readFromEepromRaw", raw(user)), camera.on("readFromEepromFactoryRaw", raw(factory));
        camera.on("storeToEeprom", store(user)), camera.on("storeToEepromFactory", store(factory));
        camera.on("eepromClear", clear(user)), camera.on("eepromFactoryClear", clear(factory));
        camera.on("eepromFactoryReset", [=](const Json& args) {
            user[args.at(0)] = factory[args.at(0)];
            return good;
        });
    }
};

// DEPTHAI_ALLOW_FACTORY_FLASHING gives the permissions: 235539980 protected, 413424129 factory, 868632271 the two
TEST_CASE("one permission", "[.]") {
    const auto value = std::string(std::getenv("DEPTHAI_ALLOW_FACTORY_FLASHING"));
    const bool factory = value == "413424129" || value == "868632271", protect = value == "235539980" || value == "868632271";
    FakeCamera camera(GENERATE(X_LINK_RVC4, X_LINK_MYRIAD_X));
    dai::Device d(camera.info());
    Eeprom chip, model;
    chip.connect(camera);
    Rand r(3);
    int refused = 0;
    for(int step = 0; step < 20; ++step) {
        const auto module = Socket(r.integer(0, 2));
        const dai::CalibrationHandler board(eeprom(r, {Socket::CAM_A, Socket::CAM_B}));
        const dai::CBACalibrationHandler cba(eeprom(r, {Socket::CBA}));
        const int form = step < 10 ? step : r.integer(0, 9);
        CAPTURE(step, form, module);
        const auto change = [&](bool allowed, std::map<Socket, Eeprom::Area>& area, Socket socket, const Json& data, const std::function<void()>& call) {
            const auto writes = chip.permissions.size();
            if(!allowed) {
                CHECK_THROWS_AS(call(), std::runtime_error);
                CHECK(chip.permissions.size() == writes);
                ++refused;
                return;
            }
            call();
            area[socket].data = data;
            REQUIRE(chip.permissions.size() == writes + 1);
            CHECK(chip.permissions.back() == Json::array({factory, protect}));
        };
        if(form == 0) change(true, model.user, Socket::AUTO, board.getEepromData(), [&] { d.flashCalibration(board); });
        if(form == 1) change(true, model.user, module, cba.getEepromData(), [&] { d.flashCBACalibration(cba, module); });
        if(form == 2) change(factory, model.factory, Socket::AUTO, board.getEepromData(), [&] { d.flashFactoryCalibration(board); });
        if(form == 3) change(factory, model.factory, module, cba.getEepromData(), [&] { d.flashFactoryCBACalibration(cba, module); });
        if(form == 4) change(protect, model.user, Socket::AUTO, {}, [&] { d.flashEepromClear(); });
        if(form == 5) change(protect, model.user, module, {}, [&] { d.flashCBAEepromClear(module); });
        if(form == 6) change(protect && factory, model.factory, Socket::AUTO, {}, [&] { d.flashFactoryEepromClear(); });
        if(form == 7) change(protect && factory, model.factory, module, {}, [&] { d.flashFactoryCBAEepromClear(module); });
        if(form == 8) d.factoryResetCalibration(), model.user[Socket::AUTO] = model.factory[Socket::AUTO];
        if(form == 9) d.factoryResetCBACalibration(module), model.user[module] = model.factory[module];

        const auto same = [&](const Json& data, const auto& read, const auto& readOrDefault) {
            CHECK(sorted(readOrDefault().getEepromData()) == sorted(data.is_null() ? Json(dai::EepromData{}) : data));
            if(data.is_null()) CHECK_THROWS_AS(read(), dai::EepromError);
            if(!data.is_null()) CHECK(sorted(read().getEepromData()) == sorted(data));
        };
        same(model.user[Socket::AUTO].data, [&] { return d.readCalibration2(); }, [&] { return d.readCalibration(); });
        same(model.user[Socket::AUTO].data, [&] { return d.readCalibration2(); }, [&] { return d.readCalibrationOrDefault(); });
        same(model.factory[Socket::AUTO].data, [&] { return d.readFactoryCalibration(); }, [&] { return d.readFactoryCalibrationOrDefault(); });
        same(model.user[module].data, [&] { return d.readCBACalibration2(module); }, [&] { return d.readCBACalibration(module); });
        same(model.user[module].data, [&] { return d.readCBACalibration2(module); }, [&] { return d.readCBACalibrationOrDefault(module); });
        same(model.factory[module].data, [&] { return d.readFactoryCBACalibration(module); }, [&] { return d.readFactoryCBACalibrationOrDefault(module); });
        const auto sameRaw = [&](const Json& data,  // The caller compared the data of the chip with the model
                                 const std::function<std::vector<uint8_t>()>& read) {
            if(data.is_null()) CHECK_THROWS_AS(read(), dai::EepromError);
            if(!data.is_null()) CHECK((read() == Json::to_msgpack(data)));
        };
        sameRaw(chip.user[Socket::AUTO].data, [&] { return d.readCalibrationRaw(); });
        sameRaw(chip.factory[Socket::AUTO].data, [&] { return d.readFactoryCalibrationRaw(); });
    }
    CHECK((refused > 0) == !(factory && protect));

    std::vector<uint8_t> module(1000), data = bytes(r, 77);
    camera.on("writeCcmEepromRaw", [&](const Json& a) {
        const auto part = a.at(3).get<std::vector<uint8_t>>();
        std::copy(part.begin(), part.end(), module.begin() + a.at(4).get<int>());
        return Json::array({a.at(0) == true && a.at(1) == true && a.at(2) == Json(Socket::CAM_B), "bad arguments"});
    });
    camera.on("readCcmEepromRaw", [&](const Json& a) {
        const auto from = module.begin() + a.at(2).get<int>();
        return Json::array({a.at(0) == Json(Socket::CAM_B), "bad socket", std::vector<uint8_t>(from, from + a.at(1).get<int>())});
    });
    if(!(factory && protect)) {
        CHECK_THROWS_AS(d.writeCcmEepromRaw(Socket::CAM_B, data, 5), std::runtime_error);
        return;
    }
    d.writeCcmEepromRaw(Socket::CAM_B, data, 5);
    CHECK((d.readCcmEepromRaw(Socket::CAM_B, 77, 5) == data));
    CHECK_THROWS_AS(d.readCcmEepromRaw(Socket::CAM_C, 77, 5), dai::EepromError);
    CHECK_THROWS_AS(d.writeCcmEepromRaw(Socket::CAM_C, data, 5), dai::EepromError);
    CHECK_THROWS(d.readCcmEepromRaw(Socket::CAM_B, -1, 0));
    CHECK_THROWS(d.readCcmEepromRaw(Socket::CAM_B, 1, -1));
    CHECK_THROWS(d.writeCcmEepromRaw(Socket::CAM_B, data, -1));
}

TEST_CASE("the user area and the factory area of each chip hold what was written, and a protected write needs its permission") {
    const std::string name = "DEPTHAI_ALLOW_FACTORY_FLASHING=";
    inNewProcesses({{"one permission", {name, name + "1", name + "235539980", name + "413424129", name + "868632271"}}});
}

TEST_CASE("an error of the EEPROM and data that the camera cannot store come to the user, and the camera gets no bad data") {
    const auto platform = GENERATE(X_LINK_RVC4, X_LINK_MYRIAD_X);
    FakeCamera camera(platform);
    dai::Device d(camera.info());
    Rand r(5);
    const dai::CalibrationHandler board(eeprom(r, {Socket::CAM_A}));
    const dai::CBACalibrationHandler cba(eeprom(r, {Socket::CBA}));
    const auto bad = Json::array({false, "chip is broken", dai::EepromData{}});
    for(auto call : {"storeToEeprom", "eepromFactoryReset", "getCalibration", "setCalibration", "setMultiDeviceCalibration"}) camera.on(call, bad);
    const auto broken = [](const std::function<void()>& call) { CHECK_THROWS_WITH(call(), Catch::Matchers::ContainsSubstring("chip is broken")); };
    broken([&] { d.flashCalibration(board); });
    broken([&] { d.flashCBACalibration(cba, Socket::CAM_A); });
    broken([&] { d.factoryResetCalibration(); });
    broken([&] { d.factoryResetCBACalibration(Socket::CAM_A); });
    broken([&] { d.getCalibration(); });
    broken([&] { d.setCalibration(board); });
    broken([&] { d.setMultiDeviceCalibration(std::vector<dai::MultiDeviceExtrinsics>{}); });
    CHECK(d.tryGetCalibration() == nullptr);
    CHECK_FALSE(d.tryFlashCalibration(board));
    CHECK_FALSE(d.tryFlashCBACalibration(cba, Socket::CAM_A));
    camera.on("getCalibration", [](const Json&) -> Json { throw std::runtime_error("no"); });
    CHECK(d.tryGetCalibration() == nullptr);
    camera.setCalibration(board);
    CHECK(Json(d.tryGetCalibration()->getEepromData()) == Json(board.getEepromData()));
    CHECK(Json(d.getCalibration().getEepromData()) == Json(board.getEepromData()));

    camera.on("storeToEeprom", Json::array({true, ""}));
    CHECK(d.tryFlashCalibration(board));
    CHECK(d.tryFlashCBACalibration(cba, Socket::CAM_A));
    const auto writes = camera.calls("storeToEeprom").size();
    for(auto socket : {Socket::AUTO, Socket::CBA}) {
        CHECK_THROWS(d.flashCBACalibration(cba, socket));
        CHECK_THROWS(d.readCBACalibration(socket));
        CHECK_THROWS(d.isCBAEepromAvailable(socket));
    }
    auto refined = board.getEepromData();
    refined.distortionRefinements[Socket::CAM_A] = {};
    const dai::CalibrationHandler refinedBoard(refined);
    if(platform == X_LINK_MYRIAD_X) CHECK_THROWS_AS(d.flashCalibration(refinedBoard), dai::EepromError);
    CHECK(camera.calls("storeToEeprom").size() == writes);
    if(platform == X_LINK_RVC4) CHECK_NOTHROW(d.flashCalibration(refinedBoard));
}
