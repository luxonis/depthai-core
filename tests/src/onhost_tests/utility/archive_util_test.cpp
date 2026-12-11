#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "archive.h"
#include "archive_entry.h"
#include "depthai/nn_archive/NNArchiveEntry.hpp"
#include "utility/ArchiveUtil.hpp"

namespace {

std::vector<uint8_t> makePayload(size_t size) {
    std::vector<uint8_t> payload(size);
    for(size_t i = 0; i < size; ++i) {
        payload[i] = static_cast<uint8_t>((i * 31 + 7) % 251);
    }
    return payload;
}

struct TarFile {
    std::string name;
    std::vector<uint8_t> data;
};

std::vector<uint8_t> makeTar(const std::vector<TarFile>& files) {
    size_t capacity = 64 * 1024;
    for(const auto& file : files) {
        capacity += file.data.size() + 4096;
    }
    std::vector<uint8_t> tar(capacity);
    size_t used = 0;

    struct archive* writer = archive_write_new();
    REQUIRE(writer != nullptr);
    REQUIRE(archive_write_set_format_pax_restricted(writer) == ARCHIVE_OK);
    REQUIRE(archive_write_open_memory(writer, tar.data(), tar.size(), &used) == ARCHIVE_OK);
    for(const auto& file : files) {
        struct archive_entry* entry = archive_entry_new();
        REQUIRE(entry != nullptr);
        archive_entry_set_pathname(entry, file.name.c_str());
        archive_entry_set_size(entry, static_cast<la_int64_t>(file.data.size()));
        archive_entry_set_filetype(entry, AE_IFREG);
        archive_entry_set_perm(entry, 0644);
        REQUIRE(archive_write_header(writer, entry) == ARCHIVE_OK);
        if(!file.data.empty()) {
            REQUIRE(archive_write_data(writer, file.data.data(), file.data.size()) == static_cast<la_ssize_t>(file.data.size()));
        }
        archive_entry_free(entry);
    }
    REQUIRE(archive_write_close(writer) == ARCHIVE_OK);
    REQUIRE(archive_write_free(writer) == ARCHIVE_OK);

    tar.resize(used);
    return tar;
}

void setFirstEntrySize(std::vector<uint8_t>& tar, uint64_t size) {
    constexpr size_t HEADER_SIZE = 512;
    constexpr size_t SIZE_OFFSET = 124;
    constexpr size_t SIZE_LENGTH = 12;
    constexpr size_t CHECKSUM_OFFSET = 148;
    constexpr size_t CHECKSUM_LENGTH = 8;
    REQUIRE(tar.size() >= HEADER_SIZE);

    char sizeField[SIZE_LENGTH + 1] = {};
    std::snprintf(sizeField, sizeof(sizeField), "%011llo", static_cast<unsigned long long>(size));
    std::copy(sizeField, sizeField + SIZE_LENGTH, tar.begin() + SIZE_OFFSET);

    std::fill(tar.begin() + CHECKSUM_OFFSET, tar.begin() + CHECKSUM_OFFSET + CHECKSUM_LENGTH, static_cast<uint8_t>(' '));
    unsigned int checksum = 0;
    for(size_t i = 0; i < HEADER_SIZE; ++i) {
        checksum += tar[i];
    }
    char checksumField[CHECKSUM_LENGTH] = {};
    std::snprintf(checksumField, sizeof(checksumField), "%06o", checksum);
    checksumField[CHECKSUM_LENGTH - 1] = ' ';
    std::copy(checksumField, checksumField + CHECKSUM_LENGTH, tar.begin() + CHECKSUM_OFFSET);
}

}  // namespace

TEST_CASE("readEntry returns the data of each tar entry") {
    const auto small = makePayload(100);
    const auto large = makePayload(3 * 1024 * 1024 + 123);
    const auto tar = makeTar({{"small.bin", small}, {"empty.bin", {}}, {"large.bin", large}});

    std::vector<uint8_t> out = {1, 2, 3};
    {
        dai::utility::ArchiveUtil archive(tar, dai::NNArchiveEntry::Compression::TAR);
        REQUIRE(archive.readEntry("small.bin", out));
        REQUIRE(out == small);
    }
    {
        dai::utility::ArchiveUtil archive(tar, dai::NNArchiveEntry::Compression::TAR);
        REQUIRE(archive.readEntry("empty.bin", out));
        REQUIRE(out.empty());
    }
    {
        dai::utility::ArchiveUtil archive(tar, dai::NNArchiveEntry::Compression::TAR);
        REQUIRE(archive.readEntry("large.bin", out));
        REQUIRE(out == large);
    }
    {
        dai::utility::ArchiveUtil archive(tar, dai::NNArchiveEntry::Compression::TAR);
        REQUIRE_FALSE(archive.readEntry("missing.bin", out));
    }
}

TEST_CASE("readEntry reads an entry of known size into one allocation") {
    const auto large = makePayload(3 * 1024 * 1024 + 123);
    const auto tar = makeTar({{"large.bin", large}});

    dai::utility::ArchiveUtil archive(tar, dai::NNArchiveEntry::Compression::TAR);
    std::vector<uint8_t> out;
    REQUIRE(archive.readEntry("large.bin", out));
    REQUIRE(out == large);
    REQUIRE(out.capacity() == large.size());
}

TEST_CASE("readEntry reads an entry of unknown size") {
    const auto payload = makePayload(100 * 1024 + 17);

    struct archive* reader = archive_read_new();
    REQUIRE(reader != nullptr);
    dai::utility::ArchiveUtil archive(reader);
    REQUIRE(archive_read_support_format_raw(reader) == ARCHIVE_OK);
    REQUIRE(archive_read_open_memory(reader, payload.data(), payload.size()) == ARCHIVE_OK);

    struct archive_entry* entry = nullptr;
    REQUIRE(archive_read_next_header(reader, &entry) == ARCHIVE_OK);
    REQUIRE(archive_entry_size_is_set(entry) == 0);

    std::vector<uint8_t> out;
    archive.readEntry(entry, out);
    REQUIRE(out == payload);
}

TEST_CASE("readEntry does not allocate an entry size that the archive does not hold") {
    constexpr uint64_t SIZE_IN_HEADER = 1024ULL * 1024 * 1024;
    auto tar = makeTar({{"file.bin", makePayload(1000)}});
    setFirstEntrySize(tar, SIZE_IN_HEADER);

    dai::utility::ArchiveUtil archive(tar, dai::NNArchiveEntry::Compression::TAR);
    std::vector<uint8_t> out;
    REQUIRE_THROWS_WITH(archive.readEntry("file.bin", out), Catch::Matchers::ContainsSubstring("Errors occurred when reading from archive"));
    REQUIRE(out.capacity() < SIZE_IN_HEADER);
}
