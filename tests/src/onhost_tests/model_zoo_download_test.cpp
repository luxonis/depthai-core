#include <httplib.h>

#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <depthai/modelzoo/Zoo.hpp>
#include <filesystem>
#include <future>
#include <nlohmann/json.hpp>
#include <string>

#include "utility/Platform.hpp"

using Catch::Matchers::ContainsSubstring;

TEST_CASE("Model zoo does not cache an interrupted model download", "[modelzoo]") {
    const std::string model(1024 * 1024, 'm');
    std::string baseUrl;
    std::atomic<int> modelRequests{0};

    httplib::Server server;
    server.Get("/health", [](const httplib::Request&, httplib::Response& response) { response.set_content("ok", "text/plain"); });
    server.Get("/download", [&](const httplib::Request&, httplib::Response& response) {
        response.set_content(nlohmann::json{{"hash", "hash"}, {"download_links", {baseUrl + "/model.rvc4.tar.xz"}}}.dump(), "application/json");
    });
    server.Get("/model.rvc4.tar.xz", [&](const httplib::Request&, httplib::Response& response) {
        const bool interrupted = modelRequests++ == 0;
        response.set_content_provider(model.size(), "application/octet-stream", [&, interrupted](size_t offset, size_t length, httplib::DataSink& sink) {
            if(interrupted && offset > 0) return false;
            return sink.write(model.data() + offset, interrupted ? length / 2 : length);
        });
    });
    const auto port = server.bind_to_any_port("127.0.0.1");
    REQUIRE(port > 0);
    baseUrl = "http://127.0.0.1:" + std::to_string(port);
    auto listener = std::async(std::launch::async, [&]() { return server.listen_after_bind(); });
    server.wait_until_ready();
    struct StopServer {
        httplib::Server& server;
        ~StopServer() {
            server.stop();
        }
    } stopServer{server};

    dai::modelzoo::setHealthEndpoint(baseUrl + "/health");
    dai::modelzoo::setDownloadEndpoint(baseUrl + "/download");
    const auto cache = dai::platform::getTempPath();
    dai::NNModelDescription description;
    description.model = "luxonis/test-model:variant";
    description.platform = "RVC4";

    REQUIRE_THROWS_WITH(dai::getModelFromZoo(description, true, cache),
                        ContainsSubstring("There was an error while downloading the model") && !ContainsSubstring(model.substr(0, 16)));
    const auto modelPath = dai::getModelFromZoo(description, true, cache);
    REQUIRE(std::filesystem::file_size(modelPath) == model.size());
    REQUIRE(modelRequests == 2);
    std::filesystem::remove_all(cache);
}
