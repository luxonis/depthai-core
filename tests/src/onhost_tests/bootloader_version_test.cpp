#include <catch2/catch_all.hpp>
#include <depthai/device/Version.hpp>

using Version = dai::Version;

TEST_CASE("Version parsing") {
    {
        std::string str = "1.2.3";
        Version v("0.0.0");
        REQUIRE_NOTHROW(v = Version{str});
        REQUIRE(v.toString() == str);
    }
    {
        std::string str = "4.2.0+c137116638a96d2145ff091235de854890ed56ae";
        Version v("0.0.0");
        REQUIRE_NOTHROW(v = Version{str});
        REQUIRE(v.toString() == str);
    }

    REQUIRE_THROWS(Version("1.7+abcdef"));
    REQUIRE_THROWS(Version("1..7+abcdef"));
    REQUIRE_THROWS(Version("1..7"));
    REQUIRE_THROWS(Version("1..7abcd"));
    REQUIRE_THROWS(Version(""));
}

TEST_CASE("Version comparisons") {
    REQUIRE(Version("0.0.15+abcdef") < Version("0.0.16"));
    REQUIRE(Version("0.0.14") < Version("0.0.15"));
    REQUIRE(Version("0.0.14") < Version("0.0.15+abcdef"));
    REQUIRE(Version("0.0.7") < Version("0.0.15+abcdef"));
    REQUIRE(Version("0.0.15+abcdef") < Version("0.1.0"));

    REQUIRE(Version("0.0.16") > Version("0.0.15+abcdef"));
    REQUIRE(Version("0.0.15") > Version("0.0.14"));
    REQUIRE(Version("0.0.15+abcdef") > Version("0.0.14"));
    REQUIRE(Version("0.0.15+abcdef") > Version("0.0.7"));
    REQUIRE(Version("0.1.0") > Version("0.0.15+abcdef"));

    REQUIRE(Version("0.0.15") == Version("0.0.15"));
    REQUIRE(Version("22.7.15") == Version(22, 7, 15));
    REQUIRE(Version("0.7.15") == Version(0, 7, 15));
    REQUIRE(Version("0.7.15+abc123") == Version(0, 7, 15, "abc123"));
    REQUIRE(Version("0.7.15+abc123") == Version("0.7.15+somethingElse"));  // To comply with semver, build info is ignored in equality

    REQUIRE_FALSE(Version("0.0.15") == Version("0.0.14"));
    REQUIRE_FALSE(Version("1.0.15") == Version("0.1.15"));
    REQUIRE_FALSE(Version("1.0.15") == Version("1.0.14"));
    REQUIRE_FALSE(Version("1.0.15") == Version("1.0.14+abc123"));
    REQUIRE_FALSE(Version("1.0.15") == Version("0.0.15+abc123"));
}

TEST_CASE("Version construction and string conversion") {
    Version v1(1, 2, 3, "build123");
    REQUIRE(v1.toString() == "1.2.3+build123");

    Version v2(1, 2, 3, Version::PreReleaseType::BETA, 2, "build123");
    REQUIRE(v2.toString() == "1.2.3-beta.2+build123");

    Version v3(1, 2, 3);
    REQUIRE(v3.toString() == "1.2.3");
    REQUIRE(v3.toStringSemver() == "1.2.3");

    Version v4("1.2.3-alpha.1+build123");
    REQUIRE(v4.toString() == "1.2.3-alpha.1+build123");
    REQUIRE(v4.toStringSemver() == "1.2.3-alpha.1");
}

TEST_CASE("Version copy and move semantics") {
    Version v1("1.2.3");
    Version v2 = v1;
    REQUIRE(v2.toString() == "1.2.3");
    REQUIRE(v1 == v2);

    Version v3("4.5.6");
    v3 = v1;
    REQUIRE(v3.toString() == "1.2.3");
    REQUIRE(v1 == v3);

    Version v4 = std::move(v1);
    REQUIRE(v4.toString() == "1.2.3");

    Version v5("7.8.9");
    v5 = std::move(v2);
    REQUIRE(v5.toString() == "1.2.3");
}
