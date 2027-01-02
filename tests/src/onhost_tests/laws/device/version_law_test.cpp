#include "../../../helpers/law_test.hpp"
#include "depthai/device/Version.hpp"

namespace {

using dai::Version;
using Type = Version::PreReleaseType;

struct Parts {
    std::array<unsigned, 3> number{};
    Type type = Type::NONE;
    std::optional<uint16_t> preRelease;
    std::string build;

    std::string semver() const {
        const std::map<Type, std::string> names = {{Type::ALPHA, "-alpha"}, {Type::BETA, "-beta"}, {Type::RC, "-rc"}, {Type::NONE, ""}};
        return std::to_string(number[0]) + "." + std::to_string(number[1]) + "." + std::to_string(number[2]) + names.at(type)
               + (preRelease ? "." + std::to_string(*preRelease) : "");
    }
    std::string text() const {
        return semver() + (build.empty() ? "" : "+" + build);
    }
    Version version() const {
        return {number[0], number[1], number[2], type, preRelease, build};
    }
    auto semverOrder() const {
        return std::tie(number, type, preRelease);
    }
};

Parts randomParts(Rand& r) {
    const auto randomNumber = [&] {
        const int any = r.integer(0, 65535);
        return std::array<int, 6>{0, 1, 9, 10, 65535, any}[static_cast<size_t>(r.integer(0, 5))];
    };
    Parts parts;
    for(auto& x : parts.number) x = static_cast<unsigned>(randomNumber());
    parts.type = std::array<Type, 4>{Type::ALPHA, Type::BETA, Type::RC, Type::NONE}[static_cast<size_t>(r.integer(0, 3))];
    if(parts.type != Type::NONE && r.integer(0, 2) != 0) parts.preRelease = static_cast<uint16_t>(randomNumber());
    for(int i = r.integer(-20, 40); i > 0; --i) parts.build += "0123abcf.-+"[r.integer(0, 10)];
    return parts;
}

}  // namespace

TEST_CASE("the text of a version gives the same version") {
    Rand r(seeds(100));
    const auto parts = randomParts(r);
    const Version original = parts.version();
    Version copy = original, secondCopy = original, assigned("1.2.3-rc.4+old"), movedInto = assigned;
    assigned = original;
    movedInto = std::move(secondCopy);
    const Version moved = std::move(copy);
    for(const auto& v : {original, Version(parts.text()), assigned, moved, movedInto}) {
        CHECK(v.toString() == parts.text());
        CHECK(v.toStringSemver() == parts.semver());
        CHECK(v.getBuildInfo() == parts.build);
        CHECK(v == original);
    }
    if(parts.type == Type::NONE) CHECK(Version(parts.number[0], parts.number[1], parts.number[2], parts.build).toString() == parts.text());
}

TEST_CASE("versions have the order of semver, and the build text has no effect") {
    Rand r(seeds(100));
    const auto a = randomParts(r), other = randomParts(r);
    auto b = a;
    const auto equalNumbers = static_cast<size_t>(r.integer(0, 4));
    for(size_t i = equalNumbers; i < 3; ++i) b.number[i] = other.number[i];
    if(equalNumbers < 4) {
        b.type = other.type;
        b.preRelease = other.preRelease;
    }
    b.build = other.build;
    const Version x = a.version(), y = b.version();
    CAPTURE(a.text(), b.text());
    CHECK((x < y) == (a.semverOrder() < b.semverOrder()));
    CHECK((x > y) == (a.semverOrder() > b.semverOrder()));
    CHECK((x == y) == (a.semverOrder() == b.semverOrder()));
    CHECK((x != y) == (a.semverOrder() != b.semverOrder()));
    CHECK((x <= y) == (a.semverOrder() <= b.semverOrder()));
    CHECK((x >= y) == (a.semverOrder() >= b.semverOrder()));
}

TEST_CASE("a text that is no version throws") {
    const std::string bad =
        GENERATE("", "1.7", "1..7", "1..7abcd", "1.7+abcdef", "1..7+abcdef", "1.2.3-x", "1.2.3-rc.", "1.2.3-rc.x", "65536.0.0", "1.2.3.4", "1.2.3 ", "+1.2.3");
    CAPTURE(bad);
    CHECK_THROWS_WITH(Version(bad), "Invalid version string");
}
