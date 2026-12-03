#include <catch2/catch_all.hpp>
#include <depthai/pipeline/Pipeline.hpp>
#include <depthai/pipeline/datatype/MessageGroup.hpp>
#include <depthai/pipeline/node/GPUStereo.hpp>
#include <depthai/pipeline/node/Rectification.hpp>
#include <depthai/properties/GPUStereoProperties.hpp>
#include <depthai/properties/RectificationProperties.hpp>
#include <depthai/utility/RectificationAlpha.hpp>
#include <limits>

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
    #include <opencv2/calib3d.hpp>
    #include <opencv2/imgproc.hpp>
#endif

TEST_CASE("Rectification alpha scaling is optional, validated and serialized", "[Rectification]") {
    auto node = dai::node::Rectification::create();
    REQUIRE_FALSE(node->properties.alphaScaling);
    const auto alpha = GENERATE(std::optional<float>{}, std::optional<float>{-0.5f}, std::optional<float>{0.f}, std::optional<float>{1.f});
    if(alpha) REQUIRE(&node->setAlphaScaling(*alpha) == node.get());
    for(auto format : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK}) {
        std::vector<uint8_t> data;
        node->getProperties().serialize(data, format);
        dai::RectificationProperties decoded;
        REQUIRE(dai::utility::deserialize(data, decoded, format));
        REQUIRE(decoded.alphaScaling == alpha);
    }
    REQUIRE_THROWS_AS(node->setAlphaScaling(std::numeric_limits<float>::quiet_NaN()), std::invalid_argument);
    REQUIRE_THROWS_AS(node->setAlphaScaling(std::numeric_limits<float>::infinity()), std::invalid_argument);
    REQUIRE(node->properties.alphaScaling == alpha);
}

TEST_CASE("GPUStereo rectification toggle updates Rectification subnode properties", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();

    node->setRectification(false);
    {
        auto& rectProps = (*node->rectification)->properties;
        REQUIRE(rectProps.enableRectification == false);
    }

    node->setRectification(true);
    {
        auto& rectProps = (*node->rectification)->properties;
        REQUIRE(rectProps.enableRectification == true);
    }
}

TEST_CASE("GPUStereo confidence threshold is clamped to [0, 255]", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();

    node->initialConfig->setConfidenceThreshold(-1);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(0));

    node->initialConfig->setConfidenceThreshold(0);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(0));

    node->initialConfig->setConfidenceThreshold(255);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(255));

    node->initialConfig->setConfidenceThreshold(256);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(255));
}

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
TEST_CASE("Rectification alpha fits both rotated wide camera views", "[Rectification]") {
    const std::array<std::array<float, 3>, 3> left = {{{280, 0, 322}, {0, 278, 205}, {0, 0, 1}}};
    const std::array<std::array<float, 3>, 3> right = {{{290, 0, 315}, {0, 285, 198}, {0, 0, 1}}};
    const std::vector<float> distortion = {-0.12f, 0.02f, 0.001f, -0.002f, 0, 0.01f, 0, 0, 0, 0, 0, 0, 0.002f, -0.003f};
    const double angle = GENERATE(-8., 0., 8.) * std::acos(-1.) / 180;
    const std::array<std::array<float, 3>, 3> rotation = {
        {{float(std::cos(angle)), 0, float(std::sin(angle))}, {0, 1, 0}, {float(-std::sin(angle)), 0, float(std::cos(angle))}}};
    const std::array<std::array<float, 3>, 3> identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const float alpha = GENERATE(0.f, 1.f);
    const auto matrix = dai::impl::rectificationAlphaCameraMatrix(left, distortion, rotation, 640, 400, right, distortion, identity, 640, 400, alpha);
    cv::Mat target(3, 3, CV_32F, const_cast<float*>(matrix[0].data()));
    cv::Rect fullBounds;
    for(int side = 0; side < 2; ++side) {
        const auto& camera = side ? right : left;
        const auto& r = side ? identity : rotation;
        cv::Mat intrinsic(3, 3, CV_32F, const_cast<float*>(camera[0].data()));
        cv::Mat rectification(3, 3, CV_32F, const_cast<float*>(r[0].data()));
        if(alpha == 0) {
            cv::Mat mx, my;
            cv::initUndistortRectifyMap(intrinsic, distortion, rectification, target, cv::Size(640, 400), CV_32FC1, mx, my);
            double minX, maxX, minY, maxY;
            cv::minMaxLoc(mx, &minX, &maxX);
            cv::minMaxLoc(my, &minY, &maxY);
            REQUIRE(minX >= -0.1);
            REQUIRE(minY >= -0.1);
            REQUIRE(maxX <= 639.1);
            REQUIRE(maxY <= 399.1);
        } else {
            std::vector<cv::Point2f> boundary, projected;
            for(int x = 0; x < 640; ++x) {
                boundary.emplace_back(x, 0);
                boundary.emplace_back(x, 399);
            }
            for(int y = 0; y < 400; ++y) {
                boundary.emplace_back(0, y);
                boundary.emplace_back(639, y);
            }
            cv::undistortPoints(boundary,
                                projected,
                                intrinsic,
                                distortion,
                                rectification,
                                target,
                                cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 200, 1e-10));
            const auto bounds = cv::boundingRect(projected);
            fullBounds |= bounds;
            REQUIRE(bounds.x >= -1);
            REQUIRE(bounds.y >= -1);
            REQUIRE(bounds.x + bounds.width <= 641);
            REQUIRE(bounds.y + bounds.height <= 401);
        }
    }
    if(alpha == 1) {
        // Camera's alpha convention fits both dimensions, including their independent focal scaling.
        REQUIRE(std::abs(fullBounds.x) <= 1);
        REQUIRE(std::abs(fullBounds.y) <= 1);
        REQUIRE(std::abs(fullBounds.x + fullBounds.width - 640) <= 1);
        REQUIRE(std::abs(fullBounds.y + fullBounds.height - 400) <= 1);
    }
}

TEST_CASE("Rectification alpha one retains wide-lens corners after inverse distortion converges", "[Rectification]") {
    const std::array<std::array<float, 3>, 3> camera = {{{284.59622f, 0, 308.96701f}, {0, 284.39584f, 206.89560f}, {0, 0, 1}}};
    const std::array<std::array<float, 3>, 3> identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const std::vector<float> distortion = {0.30800655f,
                                           -0.052538f,
                                           -0.000050726f,
                                           -0.0000043993f,
                                           -0.0018999423f,
                                           0.63874394f,
                                           -0.03249978f,
                                           -0.011749925f,
                                           0,
                                           0,
                                           0,
                                           0,
                                           -0.001968f,
                                           -0.0002345088f};
    const auto matrix = dai::impl::undistortionAlphaCameraMatrix(camera, distortion, 640, 400, 1);
    const auto stereo = dai::impl::rectificationAlphaCameraMatrix(camera, distortion, identity, 640, 400, camera, distortion, identity, 640, 400, 1);
    REQUIRE(matrix == stereo);
    cv::Mat intrinsic(3, 3, CV_32F, const_cast<float*>(camera[0].data()));
    cv::Mat target(3, 3, CV_32F, const_cast<float*>(matrix[0].data()));
    std::vector<cv::Point2d> corners = {{0, 0}, {639, 0}, {639, 399}, {0, 399}}, projected;
    cv::undistortPoints(
        corners, projected, intrinsic, distortion, cv::noArray(), target, cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 200, 1e-10));
    for(const auto& corner : projected) {
        REQUIRE(corner.x >= -0.05);
        REQUIRE(corner.y >= -0.05);
        REQUIRE(corner.x <= 639.05);
        REQUIRE(corner.y <= 399.05);
    }
}

TEST_CASE("Undistortion alpha bounds retain finite rays when inverse distortion diverges", "[Rectification]") {
    const std::array<std::array<float, 3>, 3> camera = {{{282.95117f, 0, 320.87778f}, {0, 282.93619f, 207.48785f}, {0, 0, 1}}};
    const std::vector<float> distortion = {
        3.735673f, 0.8699237f, -0.00016751155f, -0.00013669895f, 0.00042511197f, 4.0971594f, 1.9734901f, 0.07592426f, 0, 0, 0, 0, 0.007924243f, -0.0017036654f};
    const double angle = 8 * std::acos(-1.) / 180;
    const std::array<std::array<float, 3>, 3> rotation = {
        {{float(std::cos(angle)), 0, float(std::sin(angle))}, {0, 1, 0}, {float(-std::sin(angle)), 0, float(std::cos(angle))}}};
    const auto bounds = dai::impl::rectificationImageBounds(camera, distortion, rotation, 640, 400);
    for(const auto coordinate : bounds.outer) {
        REQUIRE(std::isfinite(coordinate));
        REQUIRE(std::abs(coordinate) < 20);
    }
    const auto matrix = dai::impl::rectificationAlphaProjection(bounds, 640, 400, 1);
    REQUIRE(matrix[0][0] > 1);
    REQUIRE(matrix[1][1] > 1);
}
#endif
