#include <filesystem>
#include <fstream>

#include "../../../helpers/law_test.hpp"
namespace fs = std::filesystem;
using Bytes = std::vector<uint8_t>;
using Catch::Matchers::ContainsSubstring;

namespace {
std::string utf8(const fs::path& path) {
    const auto s = path.u8string();
    return std::string(s.begin(), s.end());
}
template <typename CharT>
std::string utf8Literal(const CharT* text) {
    std::string out;
    for(const auto* p = text; *p != 0; ++p) out.push_back(static_cast<char>(*p));
    return out;
}
struct Folder {
    const fs::path path = fs::temp_directory_path() / fs::u8path(utf8Literal(u8"dai \u00e4\u00df \u0394 ") + std::to_string(std::random_device{}()));
    Folder() {
        fs::create_directory(path);
    }
    ~Folder() {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
};
fs::path nameOf(unsigned seed) {
    const std::array<std::string, 4> names = {
        "plain.bin", "a space.bin", utf8Literal(u8"\u00e4\u00eb\u00fc\u00df\u010c\u0141.bin"), utf8Literal(u8"\u0394\U0001F600.bin")};
    return fs::u8path(names[seed % names.size()]);
}
fs::path write(const fs::path& path, const Bytes& bytes) {
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    return path;
}
template <typename Owner>
Bytes assetOf(Owner& owner, const std::string& key) {
    return owner.getAssetManager().get(key)->getData();
}
}  // namespace

TEST_CASE("each function reads the bytes of the file with the UTF-8 name, and names a file that does not exist") {
    const auto seed = seeds(8);
    Rand r(seed);
    Folder folder;
    const auto name = nameOf(seed);
    Bytes one{0x1A, '\r', '\n', 0};
    for(int i = r.integer(0, 5000); i > 0; --i) one.push_back(static_cast<uint8_t>(r.integer(0, 255)));
    const Bytes two(one.rbegin(), one.rend());
    const auto file = write(folder.path / name, one), other = write(folder.path / "other", two), missing = folder.path / fs::u8path("no " + utf8(name));

    dai::AssetManager assets;
    CHECK(assets.set("file", file)->getData() == one);
    CHECK(assets.setLazy("lazy", file)->getData() == one);

    const auto script = dai::node::Script::create();
    CHECK_THROWS_AS(script->buildStage1(), std::runtime_error);
    script->setScriptPath(file);
    CHECK_NOTHROW(script->buildStage1());
    CHECK(assetOf(*script, "__script") == one);
    CHECK(script->getScriptPath() == file);
    CHECK(script->getScriptName() == utf8(file));
    script->setScriptPath(other, "name");
    CHECK(assetOf(*script, "__script") == two);
    CHECK(script->getScriptName() == "name");
    script->setScript("print(1)");
    CHECK(assetOf(*script, "__script") == Bytes{'p', 'r', 'i', 'n', 't', '(', '1', ')'});
    CHECK(script->getScriptPath().empty());
    CHECK(script->getScriptName() == "<script>");
    script->setScriptPath(file);
    script->setScript(two, "text");
    CHECK(assetOf(*script, "__script") == two);
    CHECK(script->getScriptPath().empty());
    CHECK(script->getScriptName() == "text");

    const auto stereo = dai::node::StereoDepth::create();
    stereo->loadMeshFiles(file, other);
    CHECK(assetOf(*stereo, "meshLeft") == one);
    CHECK(assetOf(*stereo, "meshRight") == two);

    dai::Pipeline p(false);
    p.setCameraTuningBlobPath(file);
    p.setCameraTuningBlobPath(dai::CameraBoardSocket::CAM_A, other);
    p.setCameraTuningBlobPath(dai::CameraBoardSocket::CAM_C, write(folder.path / "empty", {}));
    CHECK(assetOf(p, "camTuning") == one);
    CHECK(assetOf(p, "camTuning_0") == two);
    CHECK(assetOf(p, "camTuning_2").empty());

    const auto text = ContainsSubstring(utf8(missing));
    CHECK_THROWS_WITH(assets.set("missing", missing), text);
    CHECK_THROWS_WITH(script->setScriptPath(missing), text);
    CHECK_THROWS_WITH(stereo->loadMeshFiles(file, missing), text);
    CHECK_THROWS_WITH(p.setCameraTuningBlobPath(missing), text);
}

TEST_CASE("a blob and a calibration file have the same content under a UTF-8 name") {
    Folder folder;
    std::ifstream source(BLOB_PATH, std::ios::binary);
    const Bytes blob(std::istreambuf_iterator<char>(source), {});
    REQUIRE(blob.size() > 1000);
    const auto name = nameOf(GENERATE(2u, 3u));
    const auto file = folder.path / name, missing = folder.path / fs::u8path("no " + utf8(name));
    CAPTURE(utf8(name));
    const dai::OpenVINO::Blob loaded(write(file, blob));
    CHECK(loaded.data == blob);
    CHECK(loaded.device == dai::OpenVINO::Device::VPU);
    const auto network = dai::node::NeuralNetwork::create();
    network->setBlobPath(file);
    CHECK(assetOf(*network, "__blob") == blob);
    CHECK_THROWS_WITH(dai::OpenVINO::Blob(missing), ContainsSubstring(utf8(missing)));
    CHECK_THROWS_WITH(network->setBlobPath(missing), ContainsSubstring(utf8(missing)));

    dai::CalibrationHandler calibration;
    calibration.setProductName("p");
    calibration.setCameraIntrinsics(dai::CameraBoardSocket::CAM_A, {{800, 0, 640}, {0, 810, 400}, {0, 0, 1}}, 1280, 800);
    REQUIRE(calibration.eepromToJsonFile(file));
    CHECK(dai::CalibrationHandler(file).eepromToJson() == calibration.eepromToJson());
    CHECK_THROWS_AS(dai::CalibrationHandler(missing), std::runtime_error);
}

TEST_CASE("DeviceBootloader refuses a firmware file that does not exist before it opens the device") {
    dai::DeviceInfo info;
    info.state = X_LINK_UNBOOTED;
    info.protocol = GENERATE(X_LINK_USB_VSC, X_LINK_ANY_PROTOCOL);
    if(info.protocol == X_LINK_USB_VSC && GENERATE(true, false)) info.name = info.deviceId = "1.2";
    const auto name = nameOf(GENERATE(0u, 1u, 2u, 3u));
    CHECK_THROWS_WITH(dai::DeviceBootloader(info, name), ContainsSubstring("doesn't exist"));
    CHECK_THROWS_WITH(dai::DeviceBootloader(info, utf8(name).c_str()), ContainsSubstring("doesn't exist"));
}
