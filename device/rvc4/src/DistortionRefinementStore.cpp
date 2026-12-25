#include "DistortionRefinementStore.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include "depthai/utility/Checksum.hpp"
#include "nlohmann/json.hpp"
#include "utility/DistortionRefinementUtils.hpp"

namespace dai {
namespace {

constexpr int FORMAT_VERSION = 1;
constexpr size_t MAX_FILE_SIZE = 4 * 1024 * 1024;  // Fits the largest valid refinement (128 x 128) of every socket

void syncDirectory(const std::filesystem::path& directory) {
    const int fd = ::open(directory.c_str(), O_RDONLY | O_DIRECTORY);
    if(fd < 0) throw std::runtime_error("Cannot open calibration directory");
    const int result = ::fsync(fd);
    ::close(fd);
    if(result != 0) throw std::runtime_error("Cannot sync calibration directory");
}

}  // namespace

DistortionRefinements loadDistortionRefinements(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const std::string& deviceId) {
    if(!std::filesystem::exists(file)) return {};
    if(std::filesystem::file_size(file) > MAX_FILE_SIZE) throw std::runtime_error("Distortion refinement file is too large");
    std::ifstream input(file, std::ios::binary);
    if(!input) throw std::runtime_error("Cannot read distortion refinement file");
    const std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    const auto envelope = nlohmann::json::from_cbor(bytes);
    if(envelope.at("version") != FORMAT_VERSION) throw std::runtime_error("Unsupported distortion refinement file version");
    if(envelope.at("eepromChecksum").get<uint32_t>() != utility::checksum(eeprom.data(), eeprom.size()))
        throw std::runtime_error("Distortion refinements do not match the EEPROM calibration");
    if(envelope.at("deviceId").get<std::string>() != deviceId) throw std::runtime_error("Distortion refinements belong to another device");
    const auto& payload = envelope.at("payload").get_binary();
    if(envelope.at("checksum").get<uint32_t>() != utility::checksum(payload.data(), payload.size())) {
        throw std::runtime_error("Distortion refinements checksum mismatch");
    }
    auto refinements = nlohmann::json::from_cbor(payload).get<DistortionRefinements>();
    for(const auto& [socket, refinement] : refinements) utility::validateDistortionRefinement(refinement);
    return refinements;
}

void storeDistortionRefinements(const std::filesystem::path& file,
                                const std::vector<uint8_t>& eeprom,
                                const DistortionRefinements& refinements,
                                const std::string& deviceId) {
    const auto directory = file.parent_path();
    if(refinements.empty()) {
        if(::unlink(file.c_str()) != 0 && errno != ENOENT) throw std::runtime_error("Cannot remove distortion refinement file");
        if(std::filesystem::exists(directory)) syncDirectory(directory);
        return;
    }
    for(const auto& [socket, refinement] : refinements) utility::validateDistortionRefinement(refinement);
    const auto payload = nlohmann::json::to_cbor(nlohmann::json(refinements));
    const auto bytes = nlohmann::json::to_cbor(nlohmann::json{{"version", FORMAT_VERSION},
                                                              {"eepromChecksum", utility::checksum(eeprom.data(), eeprom.size())},
                                                              {"deviceId", deviceId},
                                                              {"payload", nlohmann::json::binary(payload)},
                                                              {"checksum", utility::checksum(payload.data(), payload.size())}});
    if(bytes.size() > MAX_FILE_SIZE) throw std::runtime_error("Distortion refinement file is too large");
    if(std::filesystem::create_directories(directory)) syncDirectory(directory.parent_path());
    std::string temporary = file.string() + ".XXXXXX";  // Renamed over file, so a power loss keeps the old or the new file
    const int fd = ::mkstemp(temporary.data());
    if(fd < 0) throw std::runtime_error("Cannot create distortion refinement file");
    bool closed = false;
    try {
        size_t offset = 0;
        while(offset < bytes.size()) {
            const auto written = ::write(fd, bytes.data() + offset, bytes.size() - offset);
            if(written < 0 && errno == EINTR) continue;
            if(written <= 0) throw std::runtime_error("Cannot write distortion refinement file");
            offset += written;
        }
        if(::fsync(fd) != 0) throw std::runtime_error("Cannot sync distortion refinement file");
        closed = true;
        if(::close(fd) != 0) throw std::runtime_error("Cannot close distortion refinement file");
        if(::rename(temporary.c_str(), file.c_str()) != 0) throw std::runtime_error("Cannot replace distortion refinement file");
        syncDirectory(directory);
    } catch(...) {
        if(!closed) ::close(fd);
        ::unlink(temporary.c_str());
        throw;
    }
}

}  // namespace dai
