#include <catch2/catch_all.hpp>
#include <filesystem>
#include <fstream>

#include "../ReplayArchiveFixture.hpp"
#include "depthai/utility/Compression.hpp"
#include "utility/ReplayArchive.hpp"

TEST_CASE("Replay archive extraction handles directory entries and compression", "[archive]") {
    const auto extension = GENERATE(".tar", ".tar.gz", ".tgz", ".tar.xz");
    replaytest::Directory temporary;
    const auto archive = temporary.path / (std::string("frames") + extension);
    const auto destination = temporary.path / "extracted";
    replaytest::writeArchive(archive, {{"./", {}, true}, {"./frames/", {}, true}, {"./frames/cam_2.jpg", {1, 2, 3, 4}}});
    const auto listing = dai::replay::extractReplayArchive(archive, destination);
    REQUIRE(listing.entryBytes == 4);
    REQUIRE(dai::replay::archivePayloadBytes(archive) == 4);
    REQUIRE(listing.extractedRoot == destination);
    REQUIRE(dai::replay::selectReplayArchiveSource(destination) == destination / "frames");
    std::ifstream input(destination / "frames" / "cam_2.jpg", std::ios::binary);
    const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    REQUIRE(bytes == std::vector<std::uint8_t>{1, 2, 3, 4});
}

TEST_CASE("Replay archive source selection distinguishes frame directories and videos", "[archive]") {
    replaytest::Directory temporary;
    const auto directory = temporary.path / "frames";
    std::filesystem::create_directories(directory);
    std::ofstream(directory / "clip.mp4") << "video";
    std::ofstream(directory / "clip.mcap") << "metadata";
    REQUIRE(dai::replay::selectReplayArchiveSource(temporary.path) == directory / "clip.mp4");
    std::filesystem::remove(directory / "clip.mp4");
    std::filesystem::remove(directory / "clip.mcap");
    std::ofstream(directory / "cam_0.png") << "image";
    REQUIRE(dai::replay::selectReplayArchiveSource(temporary.path) == directory);
    std::ofstream(directory / "other.mp4") << "video";
    REQUIRE_THROWS(dai::replay::selectReplayArchiveSource(temporary.path));
}

TEST_CASE("Replay archive extraction rejects escaping paths and links", "[archive]") {
    using Catch::Matchers::ContainsSubstring;
#ifdef _WIN32
    const auto name = GENERATE("../escape.jpg", "/absolute.jpg", "frames/../../escape.jpg", "./Z:escape.jpg");
#else
    const auto name = GENERATE("../escape.jpg", "/absolute.jpg", "frames/../../escape.jpg");
#endif
    replaytest::Directory temporary;
    const auto archive = temporary.path / "unsafe.tar";
    replaytest::writeArchive(archive, {{name, {1}}});
    REQUIRE_THROWS_WITH(dai::replay::extractReplayArchive(archive, temporary.path / "out"), ContainsSubstring("escapes"));
    replaytest::writeArchive(archive, {{"frames/link", {}, false, "../../escape"}});
    REQUIRE_THROWS_WITH(dai::replay::extractReplayArchive(archive, temporary.path / "out"), ContainsSubstring("escapes"));
}

TEST_CASE("Archive readers list, read, and extract through one session", "[archive]") {
    using Catch::Matchers::ContainsSubstring;
    replaytest::Directory temporary;
    const auto archive = temporary.path / "clip.tar";
    std::vector<std::uint8_t> payload(9000, 7);
    payload[8192] = 9;
    replaytest::writeArchive(archive, {{"frames/", {}, true}, {"frames/cam_0.jpg", payload}});

    REQUIRE(dai::utility::filenamesInArchive(archive) == std::vector<std::string>{"frames/", "frames/cam_0.jpg"});
    REQUIRE(dai::utility::readFileInArchive(archive, "frames/cam_0.jpg") == payload);
    REQUIRE_THROWS_WITH(dai::utility::readFileInArchive(archive, "missing.jpg"), ContainsSubstring("not found"));

    const auto absent = temporary.path / "absent.jpg";
    dai::utility::extractFiles(archive, {"missing.jpg"}, {absent});
    REQUIRE_FALSE(std::filesystem::exists(absent));
    const auto output = temporary.path / "cam_0.jpg";
    dai::utility::extractFiles(archive, {"frames/cam_0.jpg"}, {output});
    std::ifstream input(output, std::ios::binary);
    const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    REQUIRE(bytes == payload);
    REQUIRE(dai::replay::extractReplayArchive(archive, temporary.path / "all").entryBytes == payload.size());
    REQUIRE(dai::replay::archivePayloadBytes(archive) == payload.size());

    std::filesystem::resize_file(archive, 4000);
    REQUIRE_THROWS_WITH(dai::utility::filenamesInArchive(archive), ContainsSubstring("cannot be read") || ContainsSubstring("cannot be opened"));
    REQUIRE_THROWS_WITH(dai::utility::readFileInArchive(archive, "frames/cam_0.jpg"),
                        ContainsSubstring("cannot be read") || ContainsSubstring("cannot be opened"));
    REQUIRE_THROWS_WITH(dai::utility::extractFiles(archive, {"frames/cam_0.jpg"}, {temporary.path / "partial.jpg"}),
                        ContainsSubstring("cannot be read") || ContainsSubstring("cannot be opened"));
    REQUIRE_THROWS_WITH(dai::replay::extractReplayArchive(archive, temporary.path / "broken"),
                        ContainsSubstring("cannot be read") || ContainsSubstring("cannot be opened"));
}
