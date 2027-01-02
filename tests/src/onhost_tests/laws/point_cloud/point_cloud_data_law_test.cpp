#include <cstring>

#include "../../../helpers/law_test.hpp"

namespace {
template <typename P>
bool sameBytes(const std::vector<P>& a, const std::vector<P>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(P)) == 0);
}
template <typename P>
std::vector<P> randomCloud(Rand& r, int n, double size) {
    std::vector<P> points(static_cast<size_t>(n));
    for(auto& p : points) {
        p.x = static_cast<float>(r.real(-size, size)), p.y = static_cast<float>(r.real(-size, size)), p.z = static_cast<float>(r.real(-size, size));
        if constexpr(std::is_same_v<P, dai::Point3fRGBA>)
            p.r = static_cast<uint8_t>(r.g()), p.g = static_cast<uint8_t>(r.g()), p.b = static_cast<uint8_t>(r.g()), p.a = static_cast<uint8_t>(r.g());
    }
    return points;
}
}  // namespace

TEMPLATE_TEST_CASE("a cloud message keeps its points, and its box is the smallest and the largest value of each axis", "", dai::Point3f, dai::Point3fRGBA) {
    Rand r(seeds(20));
    constexpr bool colored = std::is_same_v<TestType, dai::Point3fRGBA>;
    dai::PointCloudData cloud;
    cloud.updateBoundingBox();
    CHECK(std::array{cloud.getMinX(), cloud.getMinY(), cloud.getMinZ(), cloud.getMaxX(), cloud.getMaxY(), cloud.getMaxZ()} == std::array<float, 6>{});
    for(const int n : {r.integer(3, 1000), 0, 1, 2}) {
        const auto points = randomCloud<TestType>(r, n, 1e4);
        const auto size = static_cast<unsigned>(n);
        CHECK(cloud.setSize(size, 2).isOrganized());
        CHECK_FALSE(cloud.setSize(size, 1).isOrganized());
        if constexpr(colored) {
            cloud.setPointsRGB(points);
            CHECK(sameBytes(cloud.getPointsRGB(), points));
        } else {
            cloud.setPoints(points);
            CHECK_THROWS_AS(cloud.getPointsRGB(), std::runtime_error);
        }
        CHECK(cloud.isColor() == colored);
        std::vector<dai::Point3f> xyz;
        std::array<std::multiset<float>, 3> axis;
        for(const auto& p : points) xyz.emplace_back(p.x, p.y, p.z), axis[0].insert(p.x), axis[1].insert(p.y), axis[2].insert(p.z);
        CHECK(sameBytes(cloud.getPoints(), xyz));
        cloud.updateBoundingBox();
        const auto low = [&](int a) { return n ? *axis[a].begin() : 0; };
        const auto high = [&](int a) { return n ? *axis[a].rbegin() : 0; };
        CHECK(std::array{cloud.getMinX(), cloud.getMinY(), cloud.getMinZ()} == std::array{low(0), low(1), low(2)});
        CHECK(std::array{cloud.getMaxX(), cloud.getMaxY(), cloud.getMaxZ()} == std::array{high(0), high(1), high(2)});
    }
}

TEST_CASE(
    "a distance or a voxel size is a finite number that is not negative, a refused value changes nothing, and a cloud without a transformation refuses to give "
    "one") {
    dai::PointCloudConfig config;
    config.setMinDistance(1).setMaxDistance(2).setVoxelSize(3);
    const nlohmann::json before = config;
    for(const float bad : {-1.f, -1e-30f, NAN, INFINITY, -INFINITY}) {
        CHECK_THROWS_AS(config.setMinDistance(bad), std::invalid_argument);
        CHECK_THROWS_AS(config.setMaxDistance(bad), std::invalid_argument);
        CHECK_THROWS_AS(config.setVoxelSize(bad), std::invalid_argument);
    }
    CHECK(nlohmann::json(config) == before);
    config.setMinDistance(0).setMaxDistance(0).setVoxelSize(0);
    CHECK(nlohmann::json(config) == nlohmann::json(dai::PointCloudConfig()));
    dai::PointCloudData cloud;
    cloud.transformation.reset();
    CHECK_THROWS_AS(cloud.getTransformation(), std::runtime_error);
}

TEST_CASE("the stored form of the properties, which an older camera or file has, does not change") {
    const auto stored = nlohmann::json::parse(R"({"computeMethod":0,"gpuDevice":0,"numFramesPool":4,"numThreads":2,"initialConfig":{
        "Buffer::sequenceNum":0,"Buffer::ts":{"nsec":0,"sec":0},"Buffer::tsDevice":{"nsec":0,"sec":0},"Buffer::tsSystem":null,"coordSystemType":0,"lengthUnit":2,
        "maxDistance":0.0,"minDistance":0.0,"organized":false,"targetCameraSocket":-1,"targetDeviceId":"","targetHousingCS":-1,
        "transformationMatrix":[[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0],[0.0,0.0,0.0,1.0]],"useSpecTranslation":false,"voxelSize":0.0}})");
    CHECK(nlohmann::json(dai::PointCloudProperties()) == stored);
    using B = dai::Backend;
    using M = dai::PointCloudProperties::ComputeMethod;
    const auto number = [](auto value) { return static_cast<int>(value); };
    CHECK(std::array{number(B::CPU), number(B::HW), number(B::GPU), number(B::AUTO)} == std::array{0, 1, 2, 3});
    CHECK(std::array{number(M::CPU), number(M::CPU_MT), number(M::GPU)} == std::array{0, 1, 2});

    dai::PointCloudProperties p;
    p.numFramesPool = 3, p.computeMethod = M::GPU, p.numThreads = 5, p.gpuDevice = 6;
    auto& c = p.initialConfig;
    c.setSequenceNum(7);
    c.setTimestamp(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(8000000009)));
    c.setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(10000000011)));
    c.setTargetCoordinateSystem(dai::CameraBoardSocket::CAM_D, true).setTargetCoordinateSystem("dev", dai::HousingCoordinateSystem::CAM_E);
    c.setOrganized(true).setLengthUnit(dai::LengthUnit::INCH).setMinDistance(1).setMaxDistance(2).setVoxelSize(3);
    c.setTransformationMatrix(Mat4{{{0, -1, 0, 4}, {1, 0, 0, 5}, {0, 0, 1, 6}, {0, 0, 0, 1}}});
    using Type = dai::SerializationType;
    const nlohmann::json filled = p;
    for(const auto type : {Type::LIBNOP, Type::JSON, Type::JSON_MSGPACK}) {
        CAPTURE(static_cast<int>(type));
        const auto data = dai::utility::serialize(p, type);
        REQUIRE_FALSE(data.empty());
        if(type == Type::LIBNOP) {
            std::string hex;
            for(const auto b : data) hex += "0123456789abcdef"[b >> 4], hex += "0123456789abcdef"[b & 15];
            CHECK(hex
                  == "b905b90f07b9020809b9020a0bbe01"
                     "ba04ba04880000000088000080bf88000000008800008040ba04880000803f88000000008800000000880000a040"
                     "ba0488000000008800000000880000803f880000c040ba04880000000088000000008800000000880000803f"
                     "0302030401bd03646576880000803f8800000040880000404003020506");
        } else {
            CHECK((type == Type::JSON ? nlohmann::json::parse(data.begin(), data.end()) : nlohmann::json::from_msgpack(data)) == filled);
        }
        dai::PointCloudProperties back;
        REQUIRE(dai::utility::deserialize(data, back, type));
        CHECK(nlohmann::json(back) == filled);
        CHECK(dai::utility::serialize(back, type) == data);
    }
}
