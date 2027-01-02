#pragma once
#include <httplib.h>

#include <depthai/modelzoo/Zoo.hpp>
#include <filesystem>
#include <fstream>
#include <future>
#include <map>
#include <nlohmann/json.hpp>

#include "../../../helpers/law_test.hpp"
namespace fs = std::filesystem;

struct ModelServer {
    std::map<std::string, std::pair<int, std::string>> versionAndContent;
    std::map<std::string, std::pair<int, std::string>> statusAndDetails;
    std::optional<std::pair<int, std::string>> failure;
    std::string modelId, suffix = ".tar.xz?key=1", authorization, platform, url;
    std::atomic<int> requests{0}, detailRequests{0}, downloads{0};
    std::atomic<bool> online{true}, noFiles{false};
    httplib::Server server;
    std::future<bool> listener;
    const fs::path folder = fs::temp_directory_path() / ("dai-law-zoo-" + std::to_string(std::random_device{}()));

    ModelServer() {
        for(const auto* name : {"DEPTHAI_ZOO_CACHE_PATH", "DEPTHAI_ZOO_INTERNET_CHECK", "DEPTHAI_ZOO_MODELS_PATH", "DEPTHAI_HUB_API_KEY"}) unsetenv(name);
        setenv("DEPTHAI_ZOO_INTERNET_CHECK_TIMEOUT", "20000", 1);
        setenv("DEPTHAI_TELEMETRY", "0", 0);
        const auto answer = [](httplib::Response& r, int status, const std::string& text) {
            r.status = status;
            r.set_content(text, "text/plain");
        };
        server.Get("/health", [this](const httplib::Request&, httplib::Response& r) { r.status = online ? 200 : 503; });
        server.Get("/hub(/download/*)?", [this, answer](const httplib::Request& q, httplib::Response& r) {
            ++requests;
            authorization = q.get_header_value("Authorization"), platform = q.get_param_value("platform");
            if(failure) return answer(r, failure->first, failure->second);
            const auto slug = q.get_param_value("slug");
            answer(r,
                   200,
                   nlohmann::json{{"hash", "h" + std::to_string(versionAndContent.at(slug).first)},
                                  {"model_id", modelId},
                                  {"download_links", {url + "/files/" + slug + suffix}}}
                       .dump());
        });
        server.Get("/hub/(.*)", [this, answer](const httplib::Request& q, httplib::Response& r) {
            ++detailRequests;
            const auto found = statusAndDetails.find(q.matches[1]);
            if(found == statusAndDetails.end()) return answer(r, 404, "no such model");
            answer(r, found->second.first, found->second.second);
        });
        server.Get("/files/([^/.]*).*", [this, answer](const httplib::Request& q, httplib::Response& r) {
            ++downloads;
            if(noFiles) return answer(r, 404, "the file is gone");
            answer(r, 200, versionAndContent.at(q.matches[1]).second);
        });
        url = "http://127.0.0.1:" + std::to_string(server.bind_to_any_port("127.0.0.1"));
        listener = std::async(std::launch::async, [this] { return server.listen_after_bind(); });
        server.wait_until_ready();
        dai::modelzoo::setHealthEndpoint(url + "/health");
        dai::modelzoo::setDownloadEndpoint(url + "/hub/download");
        fs::create_directories(folder);
    }
    ~ModelServer() {
        server.stop();
        std::error_code ignored;
        fs::remove_all(folder, ignored);
    }
};
