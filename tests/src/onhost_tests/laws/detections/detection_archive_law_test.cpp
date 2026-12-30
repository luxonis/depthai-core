#include <spdlog/fmt/fmt.h>

#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <numeric>

#include "../../../helpers/law_test.hpp"
using dai::NNArchive;
using dai::node::DetectionNetwork;
using dai::node::DetectionParser;
using dai::node::SegmentationParser;
using dai::node::SpatialDetectionNetwork;
using nlohmann::json;
using ModelType = dai::model::ModelType;

struct TemporaryArchive {  // An archive with a DLC model and these heads: a tar file with two members
    std::filesystem::path path = std::filesystem::temp_directory_path() / ("law-" + std::to_string(std::random_device{}()) + ".tar");
    explicit TemporaryArchive(const json& heads) {
        const json input = {
            {"name", "in"}, {"dtype", "uint8"}, {"input_type", "image"}, {"layout", "NCHW"}, {"shape", {1, 3, 48, 64}}, {"preprocessing", json::object()}};
        const json config = {
            {"config_version", "1.0"},
            {"model", {{"metadata", {{"name", "law"}, {"path", "m.dlc"}}}, {"inputs", json::array({input})}, {"outputs", json::array()}, {"heads", heads}}}};
        std::ofstream file(path, std::ios::binary);
        for(const auto& [name, data] : std::map<std::string, std::string>{{"config.json", config.dump()}, {"m.dlc", "model"}}) {
            std::string header(512, '\0');  // POSIX ustar: name, mode, size and checksum at 0, 100, 124 and 148, numbers in octal
            header.replace(0, name.size(), name).replace(100, 7, "0000644").replace(124, 11, fmt::format("{:011o}", data.size()));
            header.replace(257, 5, "ustar").replace(263, 2, "00");
            header[156] = '0';
            header.replace(148, 8, 8, ' ');
            header.replace(148, 7, fmt::format("{:06o}", std::accumulate(header.begin(), header.end(), 0)) + '\0');
            file << header << data << std::string((512 - data.size() % 512) % 512, '\0');
        }
        file << std::string(1024, '\0');
    }
    ~TemporaryArchive() {
        std::filesystem::remove(path);
    }
};
static json headOf(const std::string& parser, const std::vector<std::string>& classes) {
    json head = {
        {"parser", parser}, {"outputs", {"output1_yolo"}}, {"metadata", {{"classes", classes}, {"n_classes", classes.size()}, {"conf_threshold", 0.25}}}};
    if(parser[0] == 'Y')
        head["metadata"].update(
            {{"subtype", "yolov5"}, {"strides", {8}}, {"anchors", {{{10, 20}}}}, {"yolo_outputs", {"output1_yolo"}}, {"iou_threshold", 0.5}});
    return head;
}

// The documented choice, see DetectionParser.hpp: one kind of detection head, and the last one of it. Exactly one segmentation head
TEST_CASE("an archive gives a parser its head, or it is refused and changes nothing") {
    Rand r(seeds(40));
    std::vector<json> heads;
    std::map<std::string, std::vector<std::string>> last;
    std::map<std::string, int> count;
    for(int n = r.integer(0, 4); n > 0; --n) {
        const std::string parser = std::array{"YOLO", "YOLOExtendedParser", "SSD", "MOBILENET", "SegmentationParser", "Other"}[r.integer(0, 5)];
        const std::string kind = parser[0] == 'Y' ? "yolo" : parser == "SSD" || parser == "MOBILENET" ? "ssd" : parser;
        const std::vector<std::string> classes{"head " + std::to_string(n), "other"};
        heads.push_back(headOf(parser, classes));
        last[kind] = classes, ++count[kind];
    }
    const TemporaryArchive file{json(heads)};
    const NNArchive archive(file.path);
    CAPTURE(json(heads).dump());
    const std::vector<std::string> before{"before"};
    const auto check = [&](bool accepted, const std::vector<std::string>& expected, const std::function<void()>& use, const auto& classes) {
        if(accepted)
            CHECK_NOTHROW(use());
        else
            CHECK_THROWS_AS(use(), std::runtime_error);
        CHECK(classes() == (accepted ? expected : before));
    };
    const bool detection = (count["yolo"] > 0) != (count["ssd"] > 0);
    for(const bool byPath : {false, true}) {
        DetectionParser parser;
        parser.setClasses(before);
        check(
            detection,
            last[count["yolo"] ? "yolo" : "ssd"],
            [&] { byPath ? parser.setModelPath(file.path) : parser.setNNArchive(archive); },
            [&] { return *parser.getClasses(); });
    }
    SegmentationParser parser;
    parser.setLabels(before);
    check(count["SegmentationParser"] == 1, last["SegmentationParser"], [&] { parser.setNNArchive(archive); }, [&] { return parser.getLabels(); });
}

TEST_CASE("an archive with one wrong field in its head is refused with a reason, and changes nothing") {
    const std::vector<std::tuple<std::string, std::string, json>> defects{{"", "/metadata/conf_threshold", 0.5},  // Correct
                                                                          {"must not be empty", "/metadata/strides", json::array()},
                                                                          {"must match number of YOLO outputs", "/metadata/strides", {8, 16}},
                                                                          {"must be positive", "/metadata/strides", {0}},
                                                                          {"must be defined", "/metadata/yolo_outputs", nullptr},
                                                                          {"size of class names", "/metadata/n_classes", 3},
                                                                          {"exactly 2 dimensions", "/metadata/anchors", {{{10, 20, 30}}}}};
    for(const auto& [reason, field, value] : defects) {
        json head = headOf("YOLO", {"zero", "one"});
        head["outputs"] = {"boxes"};
        head[json::json_pointer(field)] = value;
        const TemporaryArchive file{json::array({head})};
        const NNArchive archive(file.path);
        DetectionParser parser;
        parser.setConfidenceThreshold(0.75f), parser.setStrides({4});
        CAPTURE(field, value.dump());
        if(reason.empty()) {
            CHECK_NOTHROW(parser.setNNArchive(archive));
            CHECK((parser.getConfidenceThreshold() == 0.5f && parser.getStrides() == std::vector<int>{8} && parser.getNumClasses() == 2));
        } else {
            CHECK_THROWS_WITH(parser.setNNArchive(archive), Catch::Matchers::ContainsSubstring(reason));
            CHECK((parser.getConfidenceThreshold() == 0.75f && parser.getStrides() == std::vector<int>{4} && !parser.getClasses()));
        }
    }
    json segmentation = headOf("SegmentationParser", {"zero"});
    segmentation["outputs"] = {"one", "two"};
    const TemporaryArchive file{json::array({segmentation})};
    CHECK_THROWS_WITH(SegmentationParser().setNNArchive(NNArchive(file.path)), Catch::Matchers::ContainsSubstring("single output"));
}

TEST_CASE("build() links the network to a parser and takes the head, and each parser refuses the head of the other one") {
    dai::nn_archive::v1::Head detection, segmentation;
    detection.parser = "MOBILENET", segmentation.parser = "SegmentationParser";
    detection.metadata.classes = segmentation.metadata.classes = std::vector<std::string>{"zero", "one"};
    const auto network = dai::node::NeuralNetwork::create(std::shared_ptr<dai::Device>());
    const auto detections = DetectionParser::create()->build(network->out, detection);
    const auto mask = SegmentationParser::create()->build(network->out, segmentation);
    CHECK((detections->getClasses() == detection.metadata.classes && mask->getLabels() == segmentation.metadata.classes));
    const auto links = network->out.getConnections();
    const auto linked = [&](const dai::Node::Input& in) { return std::any_of(links.begin(), links.end(), [&](const auto& link) { return link.in == &in; }); };
    CHECK((links.size() == 2 && linked(detections->input) && linked(mask->input)));
    CHECK_THROWS_WITH(detections->setNNArchiveHead(segmentation), Catch::Matchers::ContainsSubstring("Unsupported parser"));
    CHECK_THROWS_WITH(mask->setNNArchiveHead(detection), Catch::Matchers::ContainsSubstring("not a SegmentationParser head"));
}

#ifdef BLOB_ARCHIVE_PATH
TEMPLATE_TEST_CASE("a detection network takes the head and the model of each type of archive, or stays as it was",
                   "",
                   DetectionNetwork,
                   SpatialDetectionNetwork) {
    const TemporaryArchive dlc(json::array({headOf("SSD", {"zero", "one"})}));
    const std::string name = GENERATE(BLOB_ARCHIVE_PATH, SUPERBLOB_ARCHIVE_PATH, ONNX_ARCHIVE_PATH, "");
    const std::filesystem::path path = name.empty() ? dlc.path : std::filesystem::path(name);
    const NNArchive archive(path);
    const auto head = archive.getConfig<dai::nn_archive::v1::Config>().model.heads->at(0);
    CAPTURE(path);
    const auto check = [&](const std::function<void(TestType&)>& set, bool accepted) {
        const auto network = TestType::create(nullptr);
        network->setConfidenceThreshold(0.75f);
        CHECK_FALSE(network->getClasses());
        if(accepted) {
            set(*network);
            CHECK(network->getClasses() == head.metadata.classes);
            CHECK(network->getConfidenceThreshold() == float(head.metadata.confThreshold.value_or(0)));
            REQUIRE(network->neuralNetwork->getNNArchive());
            CHECK(network->neuralNetwork->getNNArchive()->get().getModelType() == archive.getModelType());
        } else {
            CHECK_THROWS(set(*network));
            CHECK((!network->getClasses() && !network->neuralNetwork->getNNArchive() && network->getConfidenceThreshold() == 0.75f));
        }
    };
    check([&](auto& n) { n.setNNArchive(archive); }, true);
    check([&](auto& n) { n.setModelPath(path); }, true);
    check([&](auto& n) { n.setNNArchive(archive, 6); }, archive.getModelType() == ModelType::SUPERBLOB);
    check([&](auto& n) { n.setNNArchive(archive, 99); }, false);
}
#endif
