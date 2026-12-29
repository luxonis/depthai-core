#include <algorithm>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <depthai/openvino/OpenVINO.hpp>
#include <fstream>
#include <stdexcept>

TEST_CASE("Superblob can generate blobs with different number of shaves") {
    dai::OpenVINO::SuperBlob superblob(SUPERBLOB_PATH);

    // Generate blobs for all possible number of shaves
    for(size_t numShaves = 1; numShaves <= dai::OpenVINO::SuperBlob::NUMBER_OF_PATCHES; ++numShaves) {
        dai::OpenVINO::Blob blob = superblob.getBlobWithNumShaves(static_cast<int>(numShaves));
        REQUIRE(blob.numShaves == numShaves);
    }
}

TEST_CASE("Blob throws if half of the file is missing") {
    auto data = dai::OpenVINO::SuperBlob(SUPERBLOB_PATH).getBlobWithNumShaves(1).data;
    REQUIRE_NOTHROW(dai::OpenVINO::Blob(data));
    data.resize(data.size() / 2);
    REQUIRE_THROWS_AS(dai::OpenVINO::Blob(data), std::length_error);
}

TEST_CASE("Superblob throws when invalid number of shaves are requested") {
    dai::OpenVINO::SuperBlob superblob(SUPERBLOB_PATH);
    REQUIRE_THROWS(superblob.getBlobWithNumShaves(-1));
    REQUIRE_THROWS(superblob.getBlobWithNumShaves(dai::OpenVINO::SuperBlob::NUMBER_OF_PATCHES + 1));
}

TEST_CASE("Superblob throws when file does not exist") {
    REQUIRE_THROWS(dai::OpenVINO::SuperBlob("totallyRandomSuperblobName.superblob"));
}

TEST_CASE("Superblob throws if invalid data is passed in") {
    // Constructor does not throw if valid data is passed in
    std::ifstream file(SUPERBLOB_PATH, std::ios::binary);
    std::vector<uint8_t> myRandomData = std::vector<uint8_t>(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    REQUIRE_NOTHROW(dai::OpenVINO::SuperBlob(myRandomData));

    // Constructor throws if header it too small
    std::vector<uint8_t> myRandomData2 = {0, 1, 2, 3, 4, 5, 6, 7};
    REQUIRE_THROWS_AS(dai::OpenVINO::SuperBlob(myRandomData2), std::invalid_argument);

    // Constructor throws if header is of correct size, but the header data is invalid
    std::vector<uint8_t> myRandomData3 = myRandomData;
    myRandomData3[0] = 1;
    REQUIRE_THROWS_AS(dai::OpenVINO::SuperBlob(myRandomData3), std::invalid_argument);
}

constexpr size_t superblobHeaderSize = (1 + dai::OpenVINO::SuperBlob::NUMBER_OF_PATCHES) * sizeof(uint64_t);

// Header field 0 is the main blob size, field n the size of patch n; big-endian
static void setHeaderField(std::vector<uint8_t>& data, size_t field, int64_t value) {
    for(size_t i = 0; i < sizeof(uint64_t); ++i) data[field * 8 + i] = static_cast<uint8_t>(static_cast<uint64_t>(value) >> (56 - 8 * i));
}

TEST_CASE("Superblob rejects sizes that cancel out in the size check") {
    std::vector<uint8_t> negative(superblobHeaderSize + 64, 0);
    setHeaderField(negative, 0, int64_t{1} << 52);
    setHeaderField(negative, 1, -(int64_t{1} << 52));
    setHeaderField(negative, 2, 64);
    REQUIRE_THROWS_AS(dai::OpenVINO::SuperBlob(negative), std::invalid_argument);

    std::vector<uint8_t> wrapping(superblobHeaderSize + 64, 0);  // 4 * 2^62 wraps to 0 in the sum
    for(size_t field = 0; field < 4; ++field) setHeaderField(wrapping, field, int64_t{1} << 62);
    setHeaderField(wrapping, 4, 64);
    REQUIRE_THROWS_AS(dai::OpenVINO::SuperBlob(wrapping), std::invalid_argument);
}

// Superblob with an empty main blob and `patch` as patch 1
static dai::OpenVINO::SuperBlob superblobWithPatch(const std::vector<uint8_t>& patch) {
    std::vector<uint8_t> data(superblobHeaderSize, 0);
    setHeaderField(data, 1, static_cast<int64_t>(patch.size()));
    data.insert(data.end(), patch.begin(), patch.end());
    return dai::OpenVINO::SuperBlob(data);
}

TEST_CASE("Superblob throws if a patch cannot be applied") {
    // A bsdiff header that promises 16 output bytes but has no compressed blocks
    std::vector<uint8_t> patch(32, 0);
    std::copy_n("BSDIFF40", 8, patch.begin());
    patch[24] = 16;
    REQUIRE_THROWS_WITH(superblobWithPatch(patch).getBlobWithNumShaves(1), Catch::Matchers::ContainsSubstring("failed to apply patch 1"));
}

TEST_CASE("Superblob rejects a patch shorter than the bsdiff header") {
    REQUIRE_THROWS_AS(superblobWithPatch({'B', 'S', 'D', 'I', 'F', 'F', '4', '0'}), std::invalid_argument);
}

TEST_CASE("Superblob throws on patches with out-of-range copy lengths") {
    // bsdiff patch for 16 output bytes whose bzip2 control block is (-1, 0, 0)
    const std::vector<uint8_t> negative = {
        0x42, 0x53, 0x44, 0x49, 0x46, 0x46, 0x34, 0x30, 0x2b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x42, 0x5a, 0x68, 0x39, 0x31, 0x41, 0x59, 0x26, 0x53, 0x59, 0x90, 0x2f, 0x7b, 0x96, 0x00, 0x00, 0x04, 0x40,
        0x40, 0x70, 0x04, 0x40, 0x00, 0x20, 0x00, 0x21, 0x83, 0x41, 0x9a, 0x08, 0x54, 0xc8, 0x8e, 0x2e, 0xe4, 0x8a, 0x70, 0xa1, 0x21, 0x20, 0x5e, 0xf7, 0x2c,
        0x42, 0x5a, 0x68, 0x39, 0x31, 0x41, 0x59, 0x26, 0x53, 0x59, 0xaa, 0xd2, 0xdd, 0x37, 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x04, 0x20, 0x00, 0x21, 0x00,
        0x82, 0x83, 0x17, 0x72, 0x45, 0x38, 0x50, 0x90, 0xaa, 0xd2, 0xdd, 0x37, 0x42, 0x5a, 0x68, 0x39, 0x31, 0x41, 0x59, 0x26, 0x53, 0x59, 0xaa, 0xd2, 0xdd,
        0x37, 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x04, 0x20, 0x00, 0x21, 0x00, 0x82, 0x83, 0x17, 0x72, 0x45, 0x38, 0x50, 0x90, 0xaa, 0xd2, 0xdd, 0x37,
    };
    // Control block (8, INT64_MAX, 0): newpos + ctrl[1] overflows the bounds check
    const std::vector<uint8_t> overflowing = {
        0x42, 0x53, 0x44, 0x49, 0x46, 0x46, 0x34, 0x30, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x42, 0x5a, 0x68, 0x39, 0x31, 0x41, 0x59, 0x26, 0x53, 0x59, 0x26, 0x34,
        0xfd, 0x3a, 0x00, 0x00, 0x05, 0xc0, 0x80, 0xcc, 0x40, 0x00, 0x00, 0x80, 0x00, 0xa0, 0x00, 0x21, 0x89, 0x9a, 0x83, 0x00, 0xbb, 0x93,
        0x22, 0x0a, 0xe7, 0x8b, 0xb9, 0x22, 0x9c, 0x28, 0x48, 0x13, 0x1a, 0x7e, 0x9d, 0x00, 0x42, 0x5a, 0x68, 0x39, 0x31, 0x41, 0x59, 0x26,
        0x53, 0x59, 0xaa, 0xd2, 0xdd, 0x37, 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x04, 0x20, 0x00, 0x21, 0x00, 0x82, 0x83, 0x17, 0x72, 0x45,
        0x38, 0x50, 0x90, 0xaa, 0xd2, 0xdd, 0x37, 0x42, 0x5a, 0x68, 0x39, 0x31, 0x41, 0x59, 0x26, 0x53, 0x59, 0xaa, 0xd2, 0xdd, 0x37, 0x00,
        0x00, 0x00, 0x40, 0x00, 0x40, 0x04, 0x20, 0x00, 0x21, 0x00, 0x82, 0x83, 0x17, 0x72, 0x45, 0x38, 0x50, 0x90, 0xaa, 0xd2, 0xdd, 0x37,
    };
    // Control block length far past the end of the patch: bzip2 read out of bounds (found by fuzzing)
    auto pastEnd = negative;
    pastEnd[11] = 0x04;
    for(const auto& patch : {negative, overflowing, pastEnd}) {
        REQUIRE_THROWS_WITH(superblobWithPatch(patch).getBlobWithNumShaves(1), Catch::Matchers::ContainsSubstring("failed to apply patch 1"));
    }
}
