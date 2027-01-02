#include <clocale>
#include <depthai/nn_archive/v1/DataType.hpp>
#include <depthai/nn_archive/v1/InputType.hpp>
#include <regex>
#include <set>

#include "nn_archive_fixture.hpp"
namespace v1 = dai::nn_archive::v1;
using Pointer = json::json_pointer;
using Catch::Matchers::ContainsSubstring;
using Format = dai::NNArchiveEntry::Compression;
using Seek = dai::NNArchiveEntry::Seek;
using Config = dai::NNArchiveVersionedConfig;
using v1::DataType;

namespace {
const json FULL = json::parse(R"({
    "config_version": "1.1",
    "model": {
        "metadata": {"name": "net", "path": "net.dlc", "precision": "int4"},
        "inputs": [
            {"name": "image", "dtype": "uint8", "input_type": "image", "layout": "NHWC", "shape": [1, 288, 512, 3],
             "preprocessing": {"mean": [1.5, 2.5, 3.5], "scale": [4.5, 5.5, 6.5], "reverse_channels": true, "interleaved_to_planar": false,
                               "dai_type": "BGR888p", "resize_mode": "LETTERBOX"}},
            {"name": "state", "dtype": "float16", "input_type": "raw", "layout": "NC", "shape": [2, 77],
             "preprocessing": {"mean": [7.5], "scale": [8.5], "reverse_channels": false, "interleaved_to_planar": true,
                               "dai_type": "RAW8", "resize_mode": "STRETCH"}}],
        "outputs": [{"name": "boxes", "dtype": "float32", "layout": "NCD", "shape": [1, 100, 4]},
                    {"name": "scores", "dtype": "int64", "layout": "NC", "shape": [1, 101]}],
        "heads": [{"name": "head", "parser": "YOLO", "outputs": ["boxes", "scores"], "metadata": {
            "anchors": [[[10.5, 13.5], [16.5, 30.5]]], "classes": ["first", "second"], "conf_threshold": 0.25, "iou_threshold": 0.5,
            "max_det": 100, "n_classes": 2, "postprocessor_path": "post.py", "is_softmax": false, "background_class": true,
            "boxes_outputs": "b", "scores_outputs": "s", "angles_outputs": ["a"], "keypoints_outputs": ["k"], "mask_outputs": ["m"],
            "n_keypoints": 17, "n_prototypes": 32, "protos_outputs": "p", "subtype": "yolov8", "yolo_outputs": ["y"], "strides": [8, 16, 32],
            "custom_options": {"labels": [1, 3]}}}],
        "runtime_dependencies": {"snpe_udo": [
            {"registration": "a/libReg.so", "implementations": [{"runtime": "dsp", "path": "a/libDsp.so"}, {"runtime": "cpu", "path": "a/libCpu.so"}]},
            {"registration": "b/libReg2.so", "implementations": [{"runtime": "gpu", "path": "b/libGpu.so"}]}]}
    }})");

const std::map<std::string, DataType> DATA_TYPES = {{"boolean", DataType::BOOLEAN},
                                                    {"float16", DataType::FLOAT16},
                                                    {"float32", DataType::FLOAT32},
                                                    {"float64", DataType::FLOAT64},
                                                    {"int4", DataType::INT4},
                                                    {"int8", DataType::INT8},
                                                    {"int16", DataType::INT16},
                                                    {"int32", DataType::INT32},
                                                    {"int64", DataType::INT64},
                                                    {"string", DataType::STRING},
                                                    {"uint4", DataType::UINT4},
                                                    {"uint8", DataType::UINT8},
                                                    {"uint16", DataType::UINT16},
                                                    {"uint32", DataType::UINT32},
                                                    {"uint64", DataType::UINT64}};
std::string textOf(DataType type) {
    for(const auto& [text, value] : DATA_TYPES)
        if(value == type) return text;
    return "unknown";
}

Config read(const json& config) {
    return Config(bytesOf(config.dump()), Format::RAW_FS);
}
json fieldsOf(const v1::Head& head) {
    const auto& m = head.metadata;
    return {{"name", head.name},
            {"parser", head.parser},
            {"outputs", head.outputs},
            {"metadata",
             {{"anchors", m.anchors},
              {"classes", m.classes},
              {"conf_threshold", m.confThreshold},
              {"iou_threshold", m.iouThreshold},
              {"max_det", m.maxDet},
              {"n_classes", m.nClasses},
              {"postprocessor_path", m.postprocessorPath},
              {"is_softmax", m.isSoftmax},
              {"background_class", m.backgroundClass},
              {"boxes_outputs", m.boxesOutputs},
              {"scores_outputs", m.scoresOutputs},
              {"angles_outputs", m.anglesOutputs},
              {"keypoints_outputs", m.keypointsOutputs},
              {"mask_outputs", m.maskOutputs},
              {"n_keypoints", m.nKeypoints},
              {"n_prototypes", m.nPrototypes},
              {"protos_outputs", m.protosOutputs},
              {"subtype", m.subtype},
              {"yolo_outputs", m.yoloOutputs},
              {"strides", m.strides},
              {"custom_options", m.extraParams.at("custom_options")}}}};
}
json fieldsOf(const Config& config) {
    const auto& c = config.getConfig<v1::Config>();
    const auto& m = c.model;
    json inputs = json::array(), outputs = json::array(), heads, dependencies;
    for(const auto& i : m.inputs) {
        const auto& p = i.preprocessing;
        inputs.push_back({{"name", i.name},
                          {"dtype", textOf(i.dtype)},
                          {"input_type", i.inputType == v1::InputType::IMAGE ? "image" : "raw"},
                          {"layout", i.layout},
                          {"shape", i.shape},
                          {"preprocessing",
                           {{"mean", p.mean},
                            {"scale", p.scale},
                            {"reverse_channels", p.reverseChannels},
                            {"interleaved_to_planar", p.interleavedToPlanar},
                            {"dai_type", p.daiType},
                            {"resize_mode", p.resizeMode}}}});
    }
    for(const auto& o : m.outputs) outputs.push_back({{"name", o.name}, {"dtype", textOf(o.dtype)}, {"layout", o.layout}, {"shape", o.shape}});
    if(m.heads)
        for(const auto& head : *m.heads) heads.push_back(fieldsOf(head));
    if(m.runtimeDependencies) {
        for(const auto& package : m.runtimeDependencies->snpeUdo) {
            json implementations;
            for(const auto& i : package.implementations) implementations.push_back({{"runtime", i.runtime}, {"path", i.path}});
            dependencies["snpe_udo"].push_back({{"registration", package.registration}, {"implementations", implementations}});
        }
    }
    const json precision = m.metadata.precision ? json(textOf(*m.metadata.precision)) : json();
    return {{"config_version", c.configVersion},
            {"model",
             {{"metadata", {{"name", m.metadata.name}, {"path", m.metadata.path}, {"precision", precision}}},
              {"inputs", inputs},
              {"outputs", outputs},
              {"heads", heads},
              {"runtime_dependencies", dependencies}}}};
}

std::vector<Pointer> allKeys(const json& j, const Pointer& at = Pointer()) {
    std::vector<Pointer> keys;
    if(!j.is_structured()) return keys;
    for(const auto& [key, value] : j.items()) {
        const auto path = j.is_array() ? at / static_cast<size_t>(std::stoul(key)) : at / key;
        if(j.is_object()) keys.push_back(path);
        const auto inner = allKeys(value, path);
        keys.insert(keys.end(), inner.begin(), inner.end());
    }
    return keys;
}
}  // namespace

TEST_CASE("the config of an NNArchive keeps each field, a missing optional key is the same as null, and a missing required key is an error") {
    CHECK(fieldsOf(read(FULL)) == FULL);
    const std::set<std::string> required = {"/model",
                                            "/model/metadata",
                                            "/model/metadata/name",
                                            "/model/metadata/path",
                                            "/model/inputs",
                                            "/model/inputs/#/name",
                                            "/model/inputs/#/dtype",
                                            "/model/inputs/#/input_type",
                                            "/model/inputs/#/shape",
                                            "/model/inputs/#/preprocessing",
                                            "/model/outputs",
                                            "/model/outputs/#/name",
                                            "/model/outputs/#/dtype",
                                            "/model/heads/#/parser",
                                            "/model/heads/#/metadata",
                                            "/model/runtime_dependencies/snpe_udo",
                                            "/model/runtime_dependencies/snpe_udo/#/registration",
                                            "/model/runtime_dependencies/snpe_udo/#/implementations",
                                            "/model/runtime_dependencies/snpe_udo/#/implementations/#/runtime",
                                            "/model/runtime_dependencies/snpe_udo/#/implementations/#/path"};
    for(const auto& key : allKeys(FULL)) {
        const auto text = key.to_string();
        if(text.find("custom_options") != std::string::npos) continue;
        CAPTURE(text);
        auto missing = FULL, null = FULL;
        missing.at(key.parent_pointer()).erase(key.back());
        null[key] = nullptr;
        if(required.count(std::regex_replace(text, std::regex("/[0-9]+"), "/#")) != 0) {
            CHECK_THROWS(read(missing));
        } else {
            CHECK(fieldsOf(read(missing)) == null);
            CHECK(fieldsOf(read(null)) == null);
        }
    }
}

TEST_CASE("each data type, input type and resize mode of the config has its own value, and an unknown text is an error") {
    const Pointer input("/model/inputs/0"), dtype = input / "dtype", inputType = input / "input_type", resizeMode = input / "preprocessing" / "resize_mode";
    const auto with = [](const Pointer& key, const json& value) {
        auto j = FULL;
        j[key] = value;
        return j;
    };
    for(const auto& [text, type] : DATA_TYPES) CHECK(read(with(dtype, text)).getConfig<v1::Config>().model.inputs[0].dtype == type);
    for(const auto* text : {"CROP", "STRETCH", "LETTERBOX"}) CHECK(fieldsOf(read(with(resizeMode, text))) == with(resizeMode, text));
    for(const auto& key : {dtype, inputType, resizeMode})
        for(const json& wrong : {json("FOO"), json(""), json("Float16"), json(1)}) CHECK_THROWS(read(with(key, wrong)));
    CHECK_THROWS_WITH(read(with(resizeMode, "FOO")), ContainsSubstring("Invalid preprocessing resize_mode: FOO"));
}

TEST_CASE("the input size of an NNArchive is the width and the height that the layout names") {
    Rand r(seeds(20));
    const std::pair<json, bool> layouts[] = {{"NHWC", true}, {"NCHW", true}, {nullptr, false}, {"NCWH", false}, {"CHW", false}, {"NCDHW", false}};
    std::map<char, int64_t> length = {{'N', 1}, {'D', 9}};
    std::set<int64_t> sizes;
    while(sizes.size() < 3) sizes.insert(r.integer(1, 5000));
    std::string axes = "CHW";
    std::rotate(axes.begin(), axes.begin() + r.integer(0, 2), axes.end());
    for(const auto size : sizes) length[axes[0]] = size, axes.erase(0, 1);
    json inputs = json::array();
    for(const auto& [layout, known] : layouts) {
        std::vector<int64_t> shape;
        for(const char axis : layout.is_null() ? std::string("NCHW") : layout.get<std::string>()) shape.push_back(length[axis]);
        inputs.push_back(input("i" + std::to_string(inputs.size()), layout, shape));
    }
    inputs.push_back(input("rank 3", "NCHW", {1, 2, 3}));
    inputs.push_back(input("negative", "NHWC", {-1, 4, 5, 3}));
    const auto archive = loaded(pack(filesOf(configOf("m.onnx", inputs))));
    const auto w = static_cast<uint32_t>(length['W']), h = static_cast<uint32_t>(length['H']);
    for(uint32_t i = 0; i < 7; ++i) {
        CAPTURE(inputs[i].dump());
        const bool known = i < std::size(layouts) && layouts[i].second;
        CHECK(archive.getInputSize(i) == (known ? std::optional(std::pair(w, h)) : std::nullopt));
        CHECK(archive.getInputWidth(i) == (known ? std::optional(w) : std::nullopt));
        CHECK(archive.getInputHeight(i) == (known ? std::optional(h) : std::nullopt));
    }
    CHECK(archive.getInputSize() == std::pair(w, h));
    CHECK_THROWS_WITH(archive.getInputSize(7), ContainsSubstring("must be positive"));
    CHECK_THROWS_WITH(archive.getInputSize(8), ContainsSubstring("out of bounds"));
    CHECK_THROWS_WITH(archive.getInputWidth(8), ContainsSubstring("out of bounds"));
    CHECK_THROWS_WITH(archive.getInputHeight(8), ContainsSubstring("out of bounds"));
    CHECK_THROWS_WITH(archive.getInputResizeMode(8), ContainsSubstring("out of bounds"));
}

TEST_CASE("the resize mode and the head of an NNArchive are the ones with the index of the call") {
    using Mode = dai::ImgResizeMode;
    const std::pair<json, std::optional<Mode>> modes[] = {
        {"CROP", Mode::CROP}, {"STRETCH", Mode::STRETCH}, {nullptr, std::nullopt}, {"LETTERBOX", Mode::LETTERBOX}};
    json inputs = json::array();
    for(const auto& [text, mode] : modes) {
        inputs.push_back(input("i", "NCHW", {1, 3, 4, 5}));
        inputs.back()["preprocessing"]["resize_mode"] = text;
    }
    auto config = configOf("m.onnx", inputs);
    CHECK_THROWS_WITH(loaded(pack(filesOf(config))).getHeadConfig(), ContainsSubstring("No heads defined"));
    auto& heads = config["model"]["heads"] = {FULL["model"]["heads"][0], FULL["model"]["heads"][0]};
    heads[1]["name"] = "second";
    const auto archive = loaded(pack(filesOf(config)));
    for(uint32_t i = 0; i < 4; ++i) CHECK(archive.getInputResizeMode(i) == modes[i].second);
    for(uint32_t i = 0; i < 2; ++i) CHECK(fieldsOf(archive.getHeadConfig(i)) == heads[i]);
    CHECK_THROWS_WITH(archive.getHeadConfig(2), ContainsSubstring("Head index out of bounds"));
}

TEST_CASE("the extension of the model file decides the kind of an NNArchive, its only model and its platform") {
    using dai::model::ModelType;
    const Bytes blob = rvc2Blob(), other = {1, 0, 2};
    Bytes superblob(8 * 17);
    superblob[7] = static_cast<uint8_t>(blob.size());
    superblob.insert(superblob.end(), blob.begin(), blob.end());
    struct Row {
        std::string path;
        Bytes bytes;
        ModelType type;
        std::vector<dai::Platform> platforms;
    };
    const Row rows[] = {{"m.blob", blob, ModelType::BLOB, {dai::Platform::RVC2}},
                        {"m.blob", rvc3Blob(), ModelType::BLOB, {dai::Platform::RVC3}},
                        {"m.superblob", superblob, ModelType::SUPERBLOB, {dai::Platform::RVC2}},
                        {"a/m.dlc", other, ModelType::DLC, {dai::Platform::RVC4}},
                        {"m.onnx", other, ModelType::OTHER, {}},
                        {"blob", other, ModelType::OTHER, {}}};
    for(const auto& row : rows) {
        CAPTURE(row.path);
        const auto archive = loaded(pack(filesOf(configOf(row.path), row.bytes)));
        CHECK(archive.getModelType() == row.type);
        CHECK(archive.getSupportedPlatforms() == row.platforms);
        REQUIRE(archive.getSuperBlob().has_value() == (row.type == ModelType::SUPERBLOB));
        REQUIRE(archive.getBlob().has_value() == (row.type == ModelType::BLOB));
        REQUIRE(archive.getOtherModelFormat().has_value() == (row.type == ModelType::DLC || row.type == ModelType::OTHER));
        if(auto model = archive.getSuperBlob()) CHECK(model->getBlobWithNumShaves(8).data == blob);
        if(const auto model = archive.getBlob()) CHECK(model->data == row.bytes);
        if(const auto model = archive.getOtherModelFormat()) CHECK(*model == row.bytes);
    }
    for(const std::string nested : {"m.tar", "m.tar.gz", "m.tar.xz"})
        CHECK_THROWS_WITH(loaded(pack(filesOf(configOf(nested)))), ContainsSubstring("inside NNArchive"));
    CHECK_THROWS_WITH(dai::NNArchive("no-such.tar"), ContainsSubstring("does not exist: ") && ContainsSubstring("no-such.tar"));
    CHECK_THROWS_WITH(loaded(pack({filesOf(configOf("m.onnx"))[0]})), ContainsSubstring("No model m.onnx found"));
}

namespace {
struct Source {
    Bytes data;
    Rand r{1};
    size_t at = 0;
    int opened = 0, closed = 0, skips = 0, seeks = 0, openResult = 0;
    Config read(Format format) {
        return {[this] { return ++opened, openResult; },
                [this] {
                    const size_t start = at;
                    at += std::min(data.size() - at, static_cast<size_t>(r.integer(1, 3000)));
                    return std::make_shared<Bytes>(data.begin() + static_cast<std::ptrdiff_t>(start), data.begin() + static_cast<std::ptrdiff_t>(at));
                },
                [this](int64_t offset, Seek whence) {
                    CHECK((whence == Seek::SET || whence == Seek::END));
                    ++seeks;
                    at = static_cast<size_t>(offset) + (whence == Seek::END ? data.size() : 0);
                    return static_cast<int64_t>(at);
                },
                [this](int64_t request) {
                    const auto n = std::min<int64_t>(request / 2, static_cast<int64_t>(data.size() - at));
                    ++skips, at += static_cast<size_t>(n);
                    return n;
                },
                [this] { return ++closed, 0; },
                format};
    }
};
}  // namespace

TEST_CASE("the config of an archive is the same from a file, from memory and from callbacks, for each format") {
    Rand r(1);
    Bytes model(300000);
    for(auto& b : model) b = static_cast<uint8_t>(r.g());
    const auto files = filesOf(FULL, model);
    const auto zip = [](struct archive* a) { archive_write_set_format_zip(a), archive_write_zip_set_compression_store(a); };
    const Setup tar = archive_write_set_format_ustar;
    const std::tuple<Format, Setup, Setup> rows[] = {{Format::TAR, tar, {}},
                                                     {Format::TAR_GZ, tar, archive_write_add_filter_gzip},
                                                     {Format::TAR_XZ, tar, archive_write_add_filter_xz},
                                                     {Format::AUTO, tar, archive_write_add_filter_xz},
                                                     {Format::AUTO, zip, {}}};
    const TempFolder folder;
    const auto same = [](const Config& c) { return c.getVersion() == dai::NNArchiveConfigVersion::V1 && fieldsOf(c) == FULL; };
    for(const auto& [format, container, filter] : rows) {
        CAPTURE(int(format));
        const auto packed = pack({files[1], files[0]}, container, filter), without = pack({files[1]}, container, filter);
        const auto file = folder.path / (format == Format::AUTO ? "archive" : "archive.json");
        write(file, packed);
        CHECK(same(Config(file, format)));
        CHECK(same(Config(packed, format)));
        Source source{packed}, bad{without}, closed{packed};
        CHECK(same(source.read(format)));
        CHECK((source.opened == 1 && source.closed == 1));
        if(format == Format::TAR) CHECK(source.skips > 0);
        CHECK((source.seeks > 0) == (format == Format::AUTO && !filter));
        write(file, without);
        CHECK_THROWS_WITH(Config(file, format), ContainsSubstring("find the config.json"));
        CHECK_THROWS_WITH(Config(without, format), ContainsSubstring("find the config.json"));
        CHECK_THROWS_WITH(bad.read(format), ContainsSubstring("find the config.json"));
        closed.openResult = 1;
        CHECK_THROWS_WITH(closed.read(format), ContainsSubstring("Couldn't open the archive"));
        CHECK((closed.opened == 1 && closed.closed == 1));
    }
    for(const auto& [name, format] : {std::pair("c.json", Format::AUTO), {"c.json", Format::RAW_FS}, {"c", Format::RAW_FS}}) {
        write(folder.path / name, files[0].second);
        CHECK(same(Config(folder.path / name, format)));
    }
    CHECK_THROWS_WITH(Source{files[0].second}.read(Format::RAW_FS), ContainsSubstring("NOT IMPLEMENTED"));
    const auto none = [] { return std::shared_ptr<Bytes>(); };
    const auto zero = [] { return 0; };
    CHECK_THROWS_WITH(Config(zero, none, [](int64_t, Seek) { return 0; }, [](int64_t) { return 0; }, zero), ContainsSubstring("nullptr"));
}

TEST_CASE("an archive that is cut gives its complete model or an error") {
    const auto files = filesOf(configOf("m.onnx"), Bytes(3000, 'x'));
    const auto packed = pack(files);
    const auto padded = [](size_t n) { return (n + 511) / 512 * 512; };
    const size_t end = 512 + padded(files[0].second.size()) + 512 + padded(files[1].second.size());
    for(size_t n = 1; n < packed.size(); n += n < end ? 97 : 1021) {
        CAPTURE(n, end);
        std::optional<Bytes> model;
        try {
            model = loaded(Bytes(packed.begin(), packed.begin() + static_cast<std::ptrdiff_t>(n))).getOtherModelFormat();
        } catch(const std::runtime_error&) {
            CHECK(n < end);
        }
        CHECK((!model || model == files[1].second));
    }
}

#ifdef __linux__
TEST_CASE("a name that is not ASCII is found in an archive with each format and each locale, and it does not stop the search") {
    const auto* const readerLocale = GENERATE("C", "C.UTF-8");
    const std::string name = "\u00e9/lib.so";
    const auto read = [&](const Files& files, const Setup& format) {
        REQUIRE(std::setlocale(LC_CTYPE, "C.UTF-8") != nullptr);
        const auto packed = pack(files, format);
        std::setlocale(LC_CTYPE, readerLocale);
        const auto libraries = loaded(packed).getRuntimeLibraries();
        std::setlocale(LC_CTYPE, "C");
        return libraries;
    };
    auto config = configOf("m.dlc");
    config["model"]["runtime_dependencies"] = runtimeDependencies(name);
    auto files = filesOf(config);
    files.emplace_back("dsp.so", Bytes{7}), files.emplace_back(name, Bytes{8, 9});
    for(const Setup& format : {Setup(archive_write_set_format_ustar), Setup(archive_write_set_format_pax_restricted)})
        CHECK(read(files, format) == std::map<std::string, Bytes>{{"dsp.so", {7}}, {name, {8, 9}}});
    config["model"]["runtime_dependencies"] = runtimeDependencies("lib.so");
    files = filesOf(config);
    files.emplace_back("\u00e9.txt", Bytes{1}), files.emplace_back("dsp.so", Bytes{7}), files.emplace_back("lib.so", Bytes{8});
    CHECK(read(files, archive_write_set_format_zip) == std::map<std::string, Bytes>{{"dsp.so", {7}}, {"lib.so", {8}}});
}
#endif
