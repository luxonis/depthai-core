#include "BsplineCalibrationStore.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include "depthai/utility/Checksum.hpp"
#include "nlohmann/json.hpp"
#include "utility/BsplineUtils.hpp"

namespace dai {
namespace {

constexpr int FORMAT_VERSION = 3;
constexpr size_t MAX_FILE_SIZE = 1024 * 1024;

void syncDirectory(const std::filesystem::path& directory) {
    const int fd = ::open(directory.c_str(), O_RDONLY | O_DIRECTORY);
    if(fd < 0) throw std::runtime_error("Cannot open calibration directory");
    const int result = ::fsync(fd);
    ::close(fd);
    if(result != 0) throw std::runtime_error("Cannot sync calibration directory");
}

}  // namespace

BsplineLenses loadBsplineCalibration(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const std::string& deviceId) {
    if(!std::filesystem::exists(file)) return {};
    if(std::filesystem::file_size(file) > MAX_FILE_SIZE) throw std::runtime_error("B-spline calibration file is too large");
    std::ifstream input(file, std::ios::binary);
    if(!input) throw std::runtime_error("Cannot read B-spline calibration file");
    const std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    const auto envelope = nlohmann::json::from_cbor(bytes);
    if(envelope.at("version") != FORMAT_VERSION) throw std::runtime_error("Unsupported B-spline calibration file version");
    if(envelope.at("eeprom").get<std::vector<uint8_t>>() != eeprom) throw std::runtime_error("B-spline calibration does not match the EEPROM calibration");
    if(envelope.at("deviceId").get<std::string>() != deviceId) throw std::runtime_error("B-spline calibration belongs to another device");
    const auto payload = envelope.at("payload").get<std::vector<uint8_t>>();
    if(envelope.at("checksum").get<uint32_t>() != utility::checksum(payload.data(), payload.size())) {
        throw std::runtime_error("B-spline calibration checksum mismatch");
    }
    auto lenses = nlohmann::json::from_cbor(payload).get<BsplineLenses>();
    for(const auto& [socket, lens] : lenses) utility::validateBspline(lens);
    return lenses;
}

void storeBsplineCalibration(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const BsplineLenses& lenses, const std::string& deviceId) {
    const auto directory = file.parent_path();
    if(lenses.empty()) {
        if(::unlink(file.c_str()) != 0 && errno != ENOENT) throw std::runtime_error("Cannot remove B-spline calibration file");
        if(std::filesystem::exists(directory)) syncDirectory(directory);
        return;
    }
    const auto payload = nlohmann::json::to_cbor(nlohmann::json(lenses));
    const auto bytes = nlohmann::json::to_cbor(nlohmann::json{{"version", FORMAT_VERSION},
                                                              {"eeprom", eeprom},
                                                              {"deviceId", deviceId},
                                                              {"payload", payload},
                                                              {"checksum", utility::checksum(payload.data(), payload.size())}});
    if(bytes.size() > MAX_FILE_SIZE) throw std::runtime_error("B-spline calibration file is too large");
    std::filesystem::create_directories(directory);
    // Write a temporary file and rename it over the old one, so a power loss leaves either the old or the new file
    std::string temporary = file.string() + ".XXXXXX";
    const int fd = ::mkstemp(temporary.data());
    if(fd < 0) throw std::runtime_error("Cannot create B-spline calibration file");
    bool closed = false;
    try {
        size_t offset = 0;
        while(offset < bytes.size()) {
            const auto written = ::write(fd, bytes.data() + offset, bytes.size() - offset);
            if(written < 0 && errno == EINTR) continue;
            if(written <= 0) throw std::runtime_error("Cannot write B-spline calibration file");
            offset += written;
        }
        if(::fsync(fd) != 0) throw std::runtime_error("Cannot sync B-spline calibration file");
        closed = true;
        if(::close(fd) != 0) throw std::runtime_error("Cannot close B-spline calibration file");
        if(::rename(temporary.c_str(), file.c_str()) != 0) throw std::runtime_error("Cannot replace B-spline calibration file");
        syncDirectory(directory);
    } catch(...) {
        if(!closed) ::close(fd);
        ::unlink(temporary.c_str());
        throw;
    }
}

}  // namespace dai
