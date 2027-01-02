#include <charconv>
#include <cstdint>
#include <depthai/device/Version.hpp>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <tuple>

namespace dai {

namespace {

std::optional<uint16_t> parseUint16(std::string_view token) {
    if(token.empty() || (token.size() > 1 && token[0] == '0')) {
        return std::nullopt;
    }
    uint16_t value = 0;
    const auto [ptr, ec] = std::from_chars(token.data(), token.data() + token.size(), value);
    if(ec != std::errc{} || ptr != token.data() + token.size()) {
        return std::nullopt;
    }
    return value;
}

struct ParsedPreRelease {
    Version::PreReleaseType type;
    std::optional<uint16_t> number;
};

std::optional<ParsedPreRelease> parsePreRelease(std::string_view tag) {
    const auto dot = tag.find('.');
    const auto kind = tag.substr(0, dot);
    Version::PreReleaseType type = Version::PreReleaseType::NONE;
    if(kind == "alpha") {
        type = Version::PreReleaseType::ALPHA;
    } else if(kind == "beta") {
        type = Version::PreReleaseType::BETA;
    } else if(kind == "rc") {
        type = Version::PreReleaseType::RC;
    } else {
        return std::nullopt;
    }
    if(dot == std::string_view::npos) {
        return ParsedPreRelease{type, std::nullopt};
    }
    const auto number = parseUint16(tag.substr(dot + 1));
    if(!number.has_value()) {
        return std::nullopt;
    }
    return ParsedPreRelease{type, number};
}

Version::PreReleaseType checkedPreReleaseType(Version::PreReleaseType type) {
    switch(type) {
        case Version::PreReleaseType::ALPHA:
        case Version::PreReleaseType::BETA:
        case Version::PreReleaseType::RC:
        case Version::PreReleaseType::NONE:
            return type;
    }
    throw std::invalid_argument("Invalid pre-release type");
}

std::string_view preReleaseName(Version::PreReleaseType type) {
    switch(type) {
        case Version::PreReleaseType::ALPHA:
            return "-alpha";
        case Version::PreReleaseType::BETA:
            return "-beta";
        case Version::PreReleaseType::RC:
            return "-rc";
        case Version::PreReleaseType::NONE:
            return "";
    }
    throw std::invalid_argument("Invalid pre-release type");
}

uint16_t checkedVersionPart(unsigned value) {
    if(value > std::numeric_limits<uint16_t>::max()) {
        throw std::invalid_argument("Version component out of range");
    }
    return static_cast<uint16_t>(value);
}

}  // namespace

Version::Version(const std::string& v) {
    const std::string_view input(v);
    const auto posBuild = input.find('+');
    if(posBuild != std::string_view::npos) {
        buildInfo = v.substr(posBuild + 1);
    }

    const auto semverPart = input.substr(0, posBuild);
    const auto posDash = semverPart.find('-');
    const auto core = semverPart.substr(0, posDash);

    const auto dot1 = core.find('.');
    if(dot1 == std::string_view::npos) {
        throw std::invalid_argument("Invalid version string");
    }
    const auto dot2 = core.find('.', dot1 + 1);
    if(dot2 == std::string_view::npos) {
        throw std::invalid_argument("Invalid version string");
    }

    const auto major = parseUint16(core.substr(0, dot1));
    const auto minor = parseUint16(core.substr(dot1 + 1, dot2 - dot1 - 1));
    const auto patch = parseUint16(core.substr(dot2 + 1));
    if(!major.has_value() || !minor.has_value() || !patch.has_value()) {
        throw std::invalid_argument("Invalid version string");
    }
    versionMajor = *major;
    versionMinor = *minor;
    versionPatch = *patch;

    if(posDash != std::string_view::npos) {
        const auto parsedPreRelease = parsePreRelease(semverPart.substr(posDash + 1));
        if(!parsedPreRelease.has_value()) {
            throw std::invalid_argument("Invalid version string");
        }
        preReleaseType = parsedPreRelease->type;
        preReleaseVersion = parsedPreRelease->number;
    }
}

Version::Version(unsigned major,
                 unsigned minor,
                 unsigned patch,
                 const PreReleaseType& type,
                 const std::optional<uint16_t>& preReleaseVersion,
                 const std::string& buildInfo)  // NOLINT(modernize-pass-by-value)
    : versionMajor(checkedVersionPart(major)),
      versionMinor(checkedVersionPart(minor)),
      versionPatch(checkedVersionPart(patch)),
      preReleaseType(checkedPreReleaseType(type)),
      preReleaseVersion(type == PreReleaseType::NONE ? std::nullopt : preReleaseVersion),
      buildInfo(buildInfo) {}

bool Version::operator==(const Version& other) const {
    return std::tie(versionMajor, versionMinor, versionPatch, preReleaseType, preReleaseVersion)
           == std::tie(other.versionMajor, other.versionMinor, other.versionPatch, other.preReleaseType, other.preReleaseVersion);
}

bool Version::operator<(const Version& other) const {
    return std::tie(versionMajor, versionMinor, versionPatch, preReleaseType, preReleaseVersion)
           < std::tie(other.versionMajor, other.versionMinor, other.versionPatch, other.preReleaseType, other.preReleaseVersion);
}

std::string Version::toString() const {
    std::string result = toStringSemver();
    if(!buildInfo.empty()) {
        result += '+';
        result += buildInfo;
    }
    return result;
}

std::string Version::toStringSemver() const {
    std::string result = std::to_string(versionMajor) + "." + std::to_string(versionMinor) + "." + std::to_string(versionPatch);
    if(preReleaseType != PreReleaseType::NONE) {
        result += preReleaseName(preReleaseType);
        if(preReleaseVersion.has_value()) {
            result += '.';
            result += std::to_string(*preReleaseVersion);
        }
    }
    return result;
}

std::string Version::getBuildInfo() const {
    return buildInfo;
}

}  // namespace dai
