#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <vector>

#include "depthai/depthai.hpp"

TEST_CASE("NOR flash write keeps the bytes around it", "[Device][flash]") {
    dai::Device device;
    const auto size = static_cast<uint32_t>(device.getFlashMemorySize());
    if(size == 0) SKIP("The device has no NOR flash");

    // Last two 64 KiB sectors, away from the bootloader
    constexpr uint32_t SECTOR_SIZE = 64 * 1024;
    const uint32_t start = size - 2 * SECTOR_SIZE;
    const auto original = device.flashRead(2 * SECTOR_SIZE, start);
    REQUIRE(original.size() == 2 * SECTOR_SIZE);

    // 13 bytes across the sector boundary, all different from the current content
    constexpr uint32_t OFFSET = SECTOR_SIZE - 6;
    std::vector<uint8_t> data(original.begin() + OFFSET, original.begin() + OFFSET + 13);
    for(auto& byte : data) byte ^= 0xFF;
    auto expected = original;
    std::copy(data.begin(), data.end(), expected.begin() + OFFSET);

    device.flashWrite(data, start + OFFSET);
    const auto written = device.flashRead(2 * SECTOR_SIZE, start);
    device.flashWrite(original, start);

    // Not REQUIRE(a == b), which prints both 128 KiB buffers on failure
    const bool writtenOk = written == expected;
    const bool restoredOk = device.flashRead(2 * SECTOR_SIZE, start) == original;
    REQUIRE(writtenOk);
    REQUIRE(restoredOk);
    REQUIRE_THROWS(device.flashRead(16, size - 8));
    REQUIRE_THROWS(device.flashWrite(data, size - 8));
    const bool unchangedOk = device.flashRead(2 * SECTOR_SIZE, start) == original;
    REQUIRE(unchangedOk);
}
