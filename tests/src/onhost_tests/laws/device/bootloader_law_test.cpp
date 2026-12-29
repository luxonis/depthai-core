#include "../../../helpers/fake_bootloader.hpp"
using Type = dai::bootloader::Type;
using Memory = dai::bootloader::Memory;
using Section = dai::bootloader::Section;
using dai::DeviceBootloader;
using Bytes = std::vector<uint8_t>;
using Result = std::tuple<bool, std::string>;
static const Result good = {true, ""};

struct TemporaryFile {
    std::filesystem::path path = std::filesystem::temp_directory_path() / ("bootloader_law_" + std::to_string(std::random_device{}()));
    explicit TemporaryFile(const Bytes& data) {
        std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    }
    ~TemporaryFile() {
        std::filesystem::remove(path);
    }
    Bytes read() const {
        std::ifstream f(path, std::ios::binary);
        return {std::istreambuf_iterator<char>(f), {}};
    }
};
struct Progress {
    std::vector<float> seen;
    std::function<void(float)> callback = [this](float p) { seen.push_back(p); };
    void check(size_t steps) {
        CHECK(seen.size() == steps);
        CHECK(std::is_sorted(seen.begin(), seen.end()));
        if(steps) CHECK_THAT(seen.back(), WithinAbs(1, 1e-6));  // Up to n rounding steps of float
        seen.clear();
    }
};

TEST_CASE("the flash memory holds what was written to it, for data, files, configurations and bootloaders", "[.]") {
    const auto type = mode() == "usb" ? Type::USB : Type::NETWORK;
    const auto structure = dai::bootloader::getStructure(type);
    FakeBootloader fake({0, 0, 28}, type);
    Bytes model = fake.flash;
    DeviceBootloader bl(fake.camera.info(), false);
    CHECK(bl.getType() == type);
    CHECK(bl.getVersion().toString() == "0.0.28+0123abcd");
    CHECK(bl.getFlashedVersion()->toString() == "0.0.28+0123abcd");
    CHECK_FALSE(bl.isEmbeddedVersion());
    CHECK_FALSE(bl.isAllowedFlashingBootloader());
    CHECK_FALSE(bl.isClosed());
    Rand r(1);
    Progress progress;
    const auto apply = [&](size_t offset, const Bytes& data) { std::copy(data.begin(), data.end(), model.begin() + offset); };
    for(int n = 0; n < 16; ++n) {
        const size_t size = n == 0   ? 1
                            : n == 1 ? (5 << 20) + 1
                            : n == 2 ? 5 << 20
                                     : static_cast<size_t>(r.integer(1, 300000)),
                     offset = static_cast<size_t>(r.integer(0, static_cast<int>(model.size() - size)));
        const auto data = bytes(r, size);
        CAPTURE(n, size, offset);
        const int form = n % 4;
        const TemporaryFile file(data);
        if(form == 0) CHECK(bl.flashCustom(Memory::FLASH, offset, data, progress.callback) == good);
        if(form == 1) CHECK(bl.flashCustom(Memory::FLASH, offset, data.data(), data.size(), progress.callback) == good);
        if(form == 2) CHECK(bl.flashCustom(Memory::FLASH, offset, file.path.string(), progress.callback) == good);
        if(form == 3) CHECK(bl.flashCustom(Memory::FLASH, offset, data) == good);
        progress.check(form == 3 ? 0 : 3);
        apply(offset, data);
        CHECK((fake.flash == model));

        const size_t count = static_cast<size_t>(r.integer(1, 250000)), from = static_cast<size_t>(r.integer(0, static_cast<int>(model.size() - count)));
        const Bytes wanted(model.begin() + from, model.begin() + from + count);
        Bytes got(form == 1 ? count : 0);
        if(form == 0) CHECK(bl.readCustom(Memory::FLASH, from, count, got, progress.callback) == good);
        if(form == 1) CHECK(bl.readCustom(Memory::FLASH, from, count, got.data(), progress.callback) == good);
        if(form == 2) {
            const TemporaryFile output({});
            CHECK(bl.readCustom(Memory::FLASH, from, count, output.path.string(), progress.callback) == good);
            got = output.read();
        }
        if(form == 3) got = std::get<2>(bl.readCustom(Memory::FLASH, from, count, progress.callback));
        progress.check((count + 99999) / 100000);
        CHECK((got == wanted));
    }
    CHECK(bl.readCustom(Memory::FLASH, model.size(), 1, [](float) {}) == std::tuple<bool, std::string, Bytes>(false, "past the end", Bytes(1)));
    CHECK_THROWS_AS(bl.flashCustom(Memory::FLASH, 0, Bytes{}), std::invalid_argument);
    CHECK_THROWS_AS(bl.flashCustom(Memory::FLASH, 0, nullptr, 5), std::invalid_argument);

    for(auto place : {Type::AUTO, Type::USB, Type::NETWORK}) {
        CAPTURE(int(place));
        const auto offset = static_cast<size_t>(dai::bootloader::getStructure(place == Type::AUTO ? type : place).offset.at(Section::BOOTLOADER_CONFIG));
        DeviceBootloader::Config config;
        config.setStaticIPv4("10.0.0." + std::to_string(r.integer(1, 254)), "255.0.0.0", "10.0.0.1");
        CHECK(bl.flashConfig(config, Memory::FLASH, place) == good);
        CHECK(bl.readConfig(Memory::FLASH, place).toJson() == config.toJson());
        const auto bson = Json::to_bson(config.toJson());
        apply(offset, bson);
        CHECK((fake.flash == model));
        const Json other = {{"a", r.integer(0, 99)}};
        const auto text = other.dump();
        CHECK(bl.flashConfigFile(TemporaryFile(Bytes(text.begin(), text.end())).path, Memory::FLASH, place) == good);
        CHECK(bl.readConfigData(Memory::FLASH, place) == other);
        CHECK(bl.flashConfigClear(Memory::FLASH, place) == good);
        apply(offset, Bytes(16 << 10, 0xFF));
        CHECK((fake.flash == model));
        CHECK_THROWS_WITH(bl.readConfig(Memory::FLASH, place), "no configuration");
    }
    CHECK_THROWS(bl.flashConfigFile("/no/such/file"));

    fake.flash = model = Bytes(model.size(), 7);
    CHECK(bl.flashClear() == good);
    const auto application = static_cast<size_t>(structure.offset.at(Section::APPLICATION));
    CHECK(fake.flash[application] == 0xFF);  // The first header of the application
    CHECK(size_t(std::count(fake.flash.begin(), fake.flash.end(), 0xFF)) == SBR_RAW_SIZE);
    CHECK(fake.flash[application + SBR_RAW_SIZE] == 7);

    CHECK_THROWS_AS(bl.flashBootloader(nullptr), std::invalid_argument);  // Not allowed in the constructor
    fake.error = "worn out";
    const Result bad = {false, "worn out"};
    CHECK(bl.flashCustom(Memory::FLASH, 0, Bytes{1}) == bad);
    CHECK(bl.flashConfigClear() == bad);
    CHECK(bl.flashConfig({}) == bad);
    CHECK(bl.flashGpioModeBootHeader(Memory::FLASH, 3) == bad);
    CHECK(bl.flashUsbRecoveryBootHeader(Memory::FLASH) == bad);
    CHECK(bl.flashBootHeader(Memory::FLASH) == bad);
    CHECK(bl.flashFastBootHeader(Memory::FLASH) == bad);
    bl.close();
    CHECK(bl.isClosed());
}

TEST_CASE("the requests to the bootloader carry their arguments, and the answers come back", "[.]") {
    FakeBootloader fake({0, 0, 28}, Type::NETWORK);
    DeviceBootloader bl(fake.camera.info());
    using Header = dai::bootloader::request::UpdateFlashBootHeader;
    CHECK(bl.flashGpioModeBootHeader(Memory::FLASH, 5) == good);
    CHECK(bl.flashUsbRecoveryBootHeader(Memory::FLASH) == good);
    CHECK(bl.flashBootHeader(Memory::FLASH, 11, 12, 13, 14) == good);
    CHECK(bl.flashFastBootHeader(Memory::FLASH, 21, 22, 23, 24) == good);
    REQUIRE(fake.headers.size() == 4);
    CHECK(fake.headers[0].type == Header::GPIO_MODE);
    CHECK(fake.headers[0].gpioMode == 5);
    CHECK(fake.headers[1].type == Header::USB_RECOVERY);
    for(int n : {2, 3}) {
        const auto& h = fake.headers[static_cast<size_t>(n)];
        CHECK(h.type == (n == 2 ? Header::NORMAL : Header::FAST));
        CHECK(std::array<int64_t, 5>{h.frequency, h.location, h.dummyCycles, h.offset, h.gpioMode}
              == std::array<int64_t, 5>{(n - 1) * 10 + 1, (n - 1) * 10 + 2, (n - 1) * 10 + 3, (n - 1) * 10 + 4, 7});
    }
    const auto application = bl.readApplicationInfo(Memory::FLASH);
    CHECK(application.memory == Memory::FLASH);
    CHECK(application.hasApplication);
    CHECK(application.firmwareVersion == "1.2.3");
    CHECK(application.applicationName == "law");
    CHECK_THROWS_WITH(bl.readApplicationInfo(Memory::EMMC), "no such memory");
    const auto memory = bl.getMemoryInfo(Memory::EMMC);
    CHECK(memory.available);
    CHECK(memory.size == int64_t(fake.flash.size()) << 20);
    CHECK(memory.info == "a flash");
    CHECK(bl.isUserBootloaderSupported());
    CHECK(bl.isUserBootloader());
}

TEST_CASE("a bootloader refuses each request that is newer than its version, and the camera does not get it", "[.]") {
    const auto patch = static_cast<uint32_t>(std::stoi(mode()));
    FakeBootloader fake({0, 0, patch}, Type::USB);
    DeviceBootloader bl(fake.camera.info());
    CHECK(bl.getVersion() == DeviceBootloader::Version(0, 0, int(patch)));
    const std::vector<std::pair<uint32_t, std::function<void()>>> calls = {{14, [&] { bl.flashConfig({}); }},
                                                                           {14, [&] { bl.readConfig(); }},
                                                                           {14, [&] { bl.flashConfigClear(); }},
                                                                           {19, [&] { bl.flashBootHeader(Memory::FLASH); }},
                                                                           {19, [&] { bl.readCustom(Memory::FLASH, 0, 1, [](float) {}); }},
                                                                           {19, [&] { bl.readApplicationInfo(Memory::FLASH); }},
                                                                           {19, [&] { bl.getMemoryInfo(Memory::FLASH); }},
                                                                           {12, [&] { bl.flashCustom(Memory::FLASH, 0, Bytes{1}); }}};
    for(const auto& [needs, call] : calls) {
        CAPTURE(patch, needs);
        const auto before = fake.commands.size();
        if(needs <= patch) CHECK_NOTHROW(call());
        if(needs > patch) CHECK_THROWS_WITH(call(), Catch::Matchers::ContainsSubstring("0.0." + std::to_string(needs) + " required"));
        CHECK((fake.commands.size() > before) == (needs <= patch));
    }
    CHECK_FALSE(bl.isUserBootloaderSupported());
    CHECK_FALSE(bl.isUserBootloader());
    CHECK_THROWS(bl.flashUserBootloader(nullptr));
}

TEST_CASE("a flashed bootloader is at its place in the flash, and a user bootloader has its size and checksum in the configuration", "[.]") {
    FakeBootloader fake({0, 0, 28}, Type::NETWORK);
    fake.afterBoot = X_LINK_BOOTLOADER;
    Bytes model = fake.flash;
    Rand r(3);
    const auto apply = [&](size_t offset, const Bytes& data) { std::copy(data.begin(), data.end(), model.begin() + offset); };
    DeviceBootloader bl(fake.camera.info(), true);  // It starts its own bootloader in the memory of the camera
    CHECK(bl.isEmbeddedVersion());
    CHECK(bl.isAllowedFlashingBootloader());
    CHECK((fake.booted == DeviceBootloader::getEmbeddedBootloaderBinary(Type::NETWORK)));
    Progress progress;
    const auto network = bytes(r, 70000), usb = bytes(r, 50000), user = bytes(r, 90000);
    const auto place = [](Type type, Section section) { return static_cast<size_t>(dai::bootloader::getStructure(type).offset.at(section)); };
    CHECK(bl.flashBootloader(progress.callback, TemporaryFile(network).path) == good);
    progress.check(3);
    apply(place(Type::NETWORK, Section::BOOTLOADER), network);
    CHECK((fake.flash == model));
    CHECK(fake.commands.back() == dai::bootloader::request::UPDATE_FLASH);  // Also an old bootloader knows it
    CHECK_FALSE(bl.getFlashedVersion());                                    // Nobody knows the version of a file
    CHECK_THROWS(bl.flashUserBootloader(progress.callback, TemporaryFile(user).path));
    CHECK(bl.flashBootloader(Memory::FLASH, Type::USB, progress.callback, TemporaryFile(usb).path) == good);
    progress.check(3);
    apply(place(Type::USB, Section::BOOTLOADER), usb);
    CHECK((fake.flash == model));
    CHECK_THROWS(bl.flashBootloader(Memory::EMMC, Type::USB, nullptr));
    CHECK_THROWS(bl.flashBootloader(progress.callback, "/no/such/file"));

    const auto embedded = DeviceBootloader::getEmbeddedBootloaderBinary(Type::NETWORK);
    CHECK(bl.flashBootloader(nullptr) == good);
    apply(place(Type::NETWORK, Section::BOOTLOADER), embedded);
    CHECK((fake.flash == model));
    CHECK(bl.getFlashedVersion() == DeviceBootloader::getEmbeddedBootloaderVersion());
    const Json config = {{"kept", 5}};
    CHECK(bl.flashConfigData(config) == good);
    CHECK(bl.flashUserBootloader(progress.callback, TemporaryFile(user).path) == good);
    progress.check(3);
    apply(place(Type::NETWORK, Section::USER_BOOTLOADER), user);
    uint32_t checksum = 5381;  // djb2: hash * 33 + byte
    for(auto b : user) checksum = checksum * 33 + b;
    const Json wanted = {{"kept", 5}, {"userBlSize", user.size()}, {"userBlChecksum", checksum}};
    CHECK(bl.readConfigData() == wanted);
    const auto configPlace = place(Type::NETWORK, Section::BOOTLOADER_CONFIG);
    CHECK(std::equal(fake.flash.begin(), fake.flash.begin() + configPlace, model.begin()));
    CHECK_THROWS(bl.flashUserBootloader(progress.callback, TemporaryFile(Bytes((4 << 20) - (16 << 10) + 1)).path));  // More than its section
    fake.error = "worn out";
    CHECK(bl.flashBootloader(nullptr) == Result(false, "worn out"));
    CHECK(bl.flashUserBootloader(nullptr) == Result(false, "worn out"));
}

TEST_CASE("a bootloader object pings the camera, and the loss of the link closes it", "[.]") {
    FakeBootloader fake({0, 0, 28}, Type::USB);
    DeviceBootloader bl(fake.camera.ip);
    CHECK(bl.getFlashedVersion()->toString() == "0.0.28+0123abcd");
    CHECK(soon([&] { return fake.camera.pings >= 2; }));  // Each 750 ms
    CHECK_FALSE(bl.isClosed());
    fake.camera.drop();
    CHECK(soon([&] { return bl.isClosed(); }));  // Less than the 6 s of the monitor thread
    CHECK_THROWS(bl.getMemoryInfo(Memory::FLASH));
    CHECK_THROWS(DeviceBootloader(dai::DeviceInfo(fake.camera.id)));  // It is away
}

TEST_CASE("a camera with a bootloader starts the firmware of the host and is then a usual device", "[.]") {
    FakeBootloader fake({0, 0, 28}, Type::NETWORK);
    Rand r(4);
    const auto firmware = bytes(r, 6 << 20);  // Two packets
    dai::DeviceBase::Config config;
    config.board.logPath = "a_law";
    dai::Device device(config, fake.camera.info(), TemporaryFile(firmware).path);
    CHECK(device.getDeviceId() == fake.camera.id);
    CHECK(device.getBootloaderVersion()->toString() == "0.0.28+0123abcd");
    REQUIRE(fake.booted.size() > firmware.size());  // The configuration comes with the firmware
    const auto size = std::search(fake.booted.begin(), fake.booted.end(), firmware.begin(), firmware.begin() + 1000);
    CHECK(size != fake.booted.end());
    const std::string path = "a_law";
    CHECK(std::search(fake.booted.begin(), fake.booted.end(), path.begin(), path.end()) != fake.booted.end());
    device.close();
}

TEST_CASE("the bootloader of a camera") {  // The close of a bootloader object has pauses of 1.25 s
    const std::string quick = "DEPTHAI_WATCHDOG=0 LAW_MODE=";
    inNewProcesses(
        {{"the flash memory holds what was written to it, for data, files, configurations and bootloaders", {quick + "usb", quick + "network"}},
         {"a bootloader refuses each request that is newer than its version, and the camera does not get it", {quick + "12", quick + "14", quick + "18"}},
         {"the requests to the bootloader carry their arguments, and the answers come back", {quick}},
         {"a flashed bootloader is at its place in the flash, and a user bootloader has its size and checksum in the configuration", {quick}},
         {"a bootloader object pings the camera, and the loss of the link closes it", {quick}},
         {"a camera with a bootloader starts the firmware of the host and is then a usual device", {""}}});
}
