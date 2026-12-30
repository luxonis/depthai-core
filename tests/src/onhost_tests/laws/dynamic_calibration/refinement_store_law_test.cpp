#include <filesystem>
#include <fstream>

#include "DistortionRefinementStore.hpp"
#include "refinement.hpp"
using Bytes = std::vector<uint8_t>;
namespace fs = std::filesystem;

// Private code of the RVC4 firmware, where Device::flashCalibration() keeps the refinements. No other way goes there without a camera
TEST_CASE("a refinement file gives back its refinements bit for bit, and only when it is whole, unchanged, and of this EEPROM and device") {
    Rand r(1);
    const fs::path memory = "/dev/shm";  // The store syncs each file, which can take seconds on a busy disk
    const auto root = (fs::exists(memory) ? memory : fs::temp_directory_path()) / ("refinement_store_law_" + std::to_string(std::random_device{}()));
    const auto file = root / "calibration" / "user.cbor";
    const auto read = [&] {
        std::ifstream s(file, std::ios::binary);
        return Bytes{std::istreambuf_iterator<char>(s), {}};
    };
    const auto write = [&](const Bytes& b) {
        std::ofstream(file, std::ios::binary).write(reinterpret_cast<const char*>(b.data()), static_cast<long>(b.size()));
    };
    const auto files = [&] { return std::distance(fs::directory_iterator(file.parent_path()), {}); };
    Bytes eeprom(512);
    for(auto& b : eeprom) b = static_cast<uint8_t>(r.integer(0, 255));
    const auto load = [&](const Bytes& e, const std::string& device = "device") { return dai::loadDistortionRefinements(file, e, device); };
    const auto store = [&](const dai::DistortionRefinements& all) { dai::storeDistortionRefinements(file, eeprom, all, "device"); };
    CHECK(load(eeprom).empty());
    for(int trial = 0; trial < 5; ++trial) {
        CAPTURE(trial);
        const bool largest = trial == 4;  // 10 cameras with the largest grid
        dai::DistortionRefinements all;
        for(int s = largest ? 9 : r.integer(0, 9); s >= 0; --s) {
            auto& c = all[dai::CameraBoardSocket(s)] = randomRefinement(r, 20);
            if(largest) c.nx = c.ny = 128, c.coefficients.resize(2 * 128 * 128, r.real(-1, 1));
            c.coefficients[0] = std::ldexp(r.real(-1, 1), -60);
        }
        store(all);
        const auto loaded = load(eeprom);
        REQUIRE(loaded.size() == all.size());
        for(const auto& [s, c] : all) {
            const auto& x = loaded.at(s);
            CHECK((x.nx == c.nx && x.ny == c.ny && x.gridBounds == c.gridBounds && x.coefficients == c.coefficients));
        }
        CHECK(files() == 1);  // No temporary file stays
    }

    dai::DistortionRefinements stored;
    stored[dai::CameraBoardSocket::CAM_B] = randomRefinement(r, 5);
    store(stored);
    const auto good = read();
    for(size_t n = 0; n < good.size(); ++n) {  // A cut file
        CAPTURE(n);
        write({good.begin(), good.begin() + static_cast<long>(n)});
        CHECK_THROWS_AS(load(eeprom), std::exception);
    }
    const auto flipped = [&](Bytes b, size_t at) {
        b[at] ^= static_cast<uint8_t>(1 << r.integer(0, 7));
        return b;
    };
    for(size_t at = 0; at < good.size(); ++at) {  // One wrong bit. The checksum h = 33 h + byte sees each change of one byte, because 33 is odd
        CAPTURE(at);
        write(flipped(good, at));
        CHECK_THROWS_AS(load(eeprom), std::exception);
    }
    write(good);
    CHECK(load(eeprom).size() == 1);
    for(size_t at = 0; at < eeprom.size(); ++at) CHECK_THROWS_AS(load(flipped(eeprom, at)), std::exception);
    CHECK_THROWS_AS(load(eeprom, "other"), std::exception);

    auto invalid = stored;
    invalid.begin()->second.coefficients.pop_back();
    CHECK_THROWS_AS(store(invalid), std::exception);
    CHECK(read() == good);  // A refused store keeps the old file
    for(int i = 0; i < 2; ++i) {
        store({});
        CHECK_FALSE(fs::exists(file));
        CHECK(load(eeprom).empty());
    }
    fs::create_directories(file / "folder");  // The new file cannot take this place
    CHECK_THROWS_AS(store(stored), std::runtime_error);
    CHECK(files() == 1);
    fs::remove_all(root);
}
