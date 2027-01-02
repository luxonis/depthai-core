#include <charconv>
#include <cstdint>
#include <depthai/device/Version.hpp>
#include <semver.hpp>
#include <string_view>

namespace dai {

namespace {

#if defined(SEMVER_VERSION_MAJOR) && SEMVER_VERSION_MAJOR >= 1
using SemverVersion = semver::version<uint16_t, uint16_t, uint16_t>;

std::string formatPreReleaseTag(Version::PreReleaseType type, const std::optional<uint16_t>& preReleaseVersion) {
    std::string tag;
    switch(type) {
        case Version::PreReleaseType::ALPHA:
            tag = "alpha";
            break;
        case Version::PreReleaseType::BETA:
            tag = "beta";
            break;
        case Version::PreReleaseType::RC:
            tag = "rc";
            break;
        case Version::PreReleaseType::NONE:
            return tag;
        default:
            throw std::invalid_argument("Invalid pre-release type");
    }
    if(preReleaseVersion.has_value()) {
        tag += "." + std::to_string(*preReleaseVersion);
    }
    return tag;
}

bool isSupportedPreReleaseTag(std::string_view tag) {
    if(tag.empty()) return true;
    const auto dot = tag.find('.');
    const auto kind = tag.substr(0, dot);
    if(kind != "alpha" && kind != "beta" && kind != "rc") return false;
    if(dot == std::string_view::npos) return true;
    const auto num = tag.substr(dot + 1);
    if(num.empty()) return false;
    uint16_t value = 0;
    const auto [ptr, ec] = std::from_chars(num.data(), num.data() + num.size(), value);
    return ec == std::errc{} && ptr == num.data() + num.size();
}
#else
using SemverVersion = semver::version;

semver::prerelease convertPreReleaseToSemver(Version::PreReleaseType type) {
    switch(type) {
        case Version::PreReleaseType::ALPHA:
            return semver::prerelease::alpha;
        case Version::PreReleaseType::BETA:
            return semver::prerelease::beta;
        case Version::PreReleaseType::RC:
            return semver::prerelease::rc;
        case Version::PreReleaseType::NONE:
            return semver::prerelease::none;
        default:
            throw std::invalid_argument("Invalid pre-release type");
    }
}
#endif

}  // namespace

class Version::Impl {
   public:
    explicit Impl(const std::string& v) {
        auto posBuild = v.find('+');

        if(posBuild != std::string::npos) {
            buildInfo = v.substr(posBuild + 1);
        }

        auto semverStr = v.substr(0, posBuild);

#if defined(SEMVER_VERSION_MAJOR) && SEMVER_VERSION_MAJOR >= 1
        SemverVersion parsed;
        if(semverStr.empty() || !semver::parse(semverStr, parsed) || !isSupportedPreReleaseTag(parsed.prerelease_tag())) {
            throw std::invalid_argument("Invalid version string");
        }
        version = std::move(parsed);
#else
        if(semverStr.empty() || !semver::valid(semverStr)) {
            throw std::invalid_argument("Invalid version string");
        }

        version = semver::version(semverStr);
#endif
    }

    Impl(unsigned major,
         unsigned minor,
         unsigned patch,
         const PreReleaseType& type,
         const std::optional<uint16_t>& preReleaseVersion,
         const std::string& buildInfo)
#if defined(SEMVER_VERSION_MAJOR) && SEMVER_VERSION_MAJOR >= 1
        : version(static_cast<uint16_t>(major),
                  static_cast<uint16_t>(minor),
                  static_cast<uint16_t>(patch),
                  formatPreReleaseTag(type, preReleaseVersion)),
          buildInfo(buildInfo) {
    }
#else
        : version(major, minor, patch, convertPreReleaseToSemver(type), preReleaseVersion), buildInfo(buildInfo) {
    }
#endif

    bool operator==(const Impl& other) const {
        return version == other.version;
    }

    bool operator<(const Impl& other) const {
        return version < other.version;
    }

    std::string toString() const {
        std::string result = version.to_string();
        if(!buildInfo.empty()) {
            result += "+" + buildInfo;
        }
        return result;
    }

    std::string toStringSemver() const {
        return version.to_string();
    }

    std::string getBuildInfo() const {
        return buildInfo;
    }

   private:
    SemverVersion version;
    std::string buildInfo;
};

Version::Version(const std::string& v) : pimpl(spimpl::make_impl<Impl>(v)) {}

Version::Version(
    unsigned major, unsigned minor, unsigned patch, const PreReleaseType& type, const std::optional<uint16_t>& preReleaseVersion, const std::string& buildInfo)
    : pimpl(spimpl::make_impl<Impl>(major, minor, patch, type, preReleaseVersion, buildInfo)) {}

bool Version::operator==(const Version& other) const {
    return *pimpl == *other.pimpl;
}

bool Version::operator<(const Version& other) const {
    return *pimpl < *other.pimpl;
}

std::string Version::toString() const {
    return pimpl->toString();
}

std::string Version::toStringSemver() const {
    return pimpl->toStringSemver();
}

std::string Version::getBuildInfo() const {
    return pimpl->getBuildInfo();
}

}  // namespace dai
