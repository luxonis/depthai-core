#include <httplib.h>

#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <depthai/modelzoo/Zoo.hpp>
#include <filesystem>
#include <fstream>
#include <future>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <system_error>

#include "utility/Platform.hpp"

using Catch::Matchers::ContainsSubstring;

namespace {

struct ModelServer {
    const std::string model = std::string(1024 * 1024, 'm');
    const std::filesystem::path cache = dai::platform::getTempPath();
    std::atomic<int> modelRequests{0};
    std::string baseUrl;
    httplib::Server server;
    std::future<bool> listener;

    ModelServer(const std::string& modelRoute, bool interruptFirstDownload, const httplib::Params& expectedParams = {}) {
        server.Get("/health", [](const httplib::Request&, httplib::Response& response) { response.set_content("ok", "text/plain"); });
        server.Get("/download", [this, modelRoute, expectedParams](const httplib::Request& request, httplib::Response& response) {
            using OrderedParams = std::multimap<std::string, std::string>;
            if(!expectedParams.empty()
               && OrderedParams(request.params.begin(), request.params.end()) != OrderedParams(expectedParams.begin(), expectedParams.end())) {
                response.status = 400;
                response.set_content("Unexpected query parameters in " + request.target, "text/plain");
                return;
            }
            response.set_content(nlohmann::json{{"hash", "hash"}, {"download_links", {baseUrl + modelRoute}}}.dump(), "application/json");
        });
        server.Get(modelRoute, [this, interruptFirstDownload](const httplib::Request&, httplib::Response& response) {
            const bool interrupted = modelRequests++ == 0 && interruptFirstDownload;
            response.set_content_provider(model.size(), "application/octet-stream", [this, interrupted](size_t offset, size_t length, httplib::DataSink& sink) {
                if(interrupted && offset > 0) return false;
                return sink.write(model.data() + offset, interrupted ? length / 2 : length);
            });
        });
        baseUrl = "http://127.0.0.1:" + std::to_string(server.bind_to_any_port("127.0.0.1"));
        listener = std::async(std::launch::async, [this]() { return server.listen_after_bind(); });
        server.wait_until_ready();
        dai::modelzoo::setHealthEndpoint(baseUrl + "/health");
        dai::modelzoo::setDownloadEndpoint(baseUrl + "/download");
    }

    ~ModelServer() {
        server.stop();
        std::error_code ignored;
        std::filesystem::remove_all(cache, ignored);
    }

    std::filesystem::path getModel() const {
        dai::NNModelDescription description;
        description.model = "luxonis/test-model:variant";
        description.platform = "RVC4";
        return dai::getModelFromZoo(description, true, cache);
    }
};

}  // namespace

TEST_CASE("Model zoo does not cache an interrupted model download", "[modelzoo]") {
    ModelServer server("/model.rvc4.tar.xz", true);

    REQUIRE_THROWS_WITH(server.getModel(),
                        ContainsSubstring("There was an error while downloading the model") && !ContainsSubstring(server.model.substr(0, 16)));
    REQUIRE(std::filesystem::file_size(server.getModel()) == server.model.size());
    REQUIRE(server.modelRequests == 2);
}

TEST_CASE("Model zoo updates a cached model when the Hub has a new version", "[modelzoo]") {
    ModelServer server("/model.rvc4.tar.xz", false);

    const auto modelPath = server.getModel();
    server.getModel();
    REQUIRE(server.modelRequests == 1);

    std::ofstream(modelPath.parent_path() / "metadata.yaml") << "hash: old";
    server.getModel();
    server.getModel();
    REQUIRE(server.modelRequests == 2);
}

TEST_CASE("Model zoo does not cache a model that it cannot write", "[modelzoo]") {
    ModelServer server("/", false);

    REQUIRE_THROWS_WITH(server.getModel(), ContainsSubstring("Failed to write the downloaded model"));
    REQUIRE_THROWS_WITH(server.getModel(), ContainsSubstring("Failed to write the downloaded model"));
    REQUIRE(server.modelRequests == 2);
}

TEST_CASE("Model zoo downloads the models of a folder in name order", "[modelzoo]") {
    ModelServer server("/model.rvc4.tar.xz", false);
    const auto models = server.cache / "yamls";
    std::filesystem::create_directories(models);
    for(const char name : std::string("hcafdbge")) {
        dai::NNModelDescription description;
        description.model = std::string("luxonis/test-model:") + name;
        description.platform = "RVC4";
        description.saveToYamlFile(models / (std::string(1, name) + ".yaml"));
    }

    REQUIRE(dai::downloadModelsFromZoo(models, server.cache));

    std::ifstream metadata(server.cache / "metadata.yaml");
    std::string order;
    for(std::string line; std::getline(metadata, line);) {
        if(line.find(".yaml:") == 1) order += line[0];
    }
    REQUIRE(order == "abcdefgh");
}

TEST_CASE("Model zoo sends only the requested HubAI download filters", "[modelzoo]") {
    dai::NNModelDescription description;
    description.model = "luxonis/test-model:variant:1.0.0";
    httplib::Params expected{{"slug", description.model}};

    SECTION("RVC4 precision and SNPE version") {
        description.platform = "RVC4";
        description.modelPrecisionType = "FP16";
        description.snpeVersion = "2.41.0";
        expected.emplace("model_precision_type", "FP16");
        expected.emplace("snpe_version", "2.41.0");
    }
    SECTION("Hailo optimization and compression levels") {
        description.platform = "HAILO";
        description.optimizationLevel = "2";
        description.compressionLevel = "1";
        expected.emplace("optimization_level", "2");
        expected.emplace("compression_level", "1");
    }
    SECTION("No optional filters") {
        description.platform = "RVC4";
    }

    expected.emplace("platform", description.platform);
    ModelServer server("/model.tar.xz", false, expected);
    REQUIRE(std::filesystem::file_size(dai::getModelFromZoo(description, false, server.cache)) == server.model.size());
}
