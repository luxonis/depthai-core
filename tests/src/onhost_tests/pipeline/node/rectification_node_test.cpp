#include <catch2/catch_all.hpp>
#include <depthai/pipeline/Pipeline.hpp>
#include <depthai/pipeline/datatype/MessageGroup.hpp>
#include <depthai/pipeline/node/GPUStereo.hpp>
#include <depthai/pipeline/node/NeuralDepth.hpp>
#include <depthai/pipeline/node/Rectification.hpp>
#include <depthai/properties/RectificationProperties.hpp>
#include <depthai/utility/RectificationAlpha.hpp>
#include <limits>

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
    #include <opencv2/calib3d.hpp>
    #include <opencv2/imgproc.hpp>
#endif

TEST_CASE("Rectification backend selection survives host-device serialization", "[Rectification]") {
    auto node = dai::node::Rectification::create();
    REQUIRE(node->getBackend() == dai::Backend::AUTO);
    for(auto backend : {dai::Backend::CPU, dai::Backend::HW, dai::Backend::GPU, dai::Backend::AUTO}) {
        REQUIRE(&node->setBackend(backend) == node.get());
        REQUIRE(node->getBackend() == backend);
        for(auto format : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK}) {
            std::vector<uint8_t> data;
            node->getProperties().serialize(data, format);
            dai::RectificationProperties decoded;
            REQUIRE(dai::utility::deserialize(data, decoded, format));
            REQUIRE(decoded.backend == backend);
        }
    }
}

TEST_CASE("Rectification Sync subnode runs where the node runs and holds back one pair at most", "[Rectification]") {
    auto rectification = dai::node::Rectification::create();
    REQUIRE(rectification->inputSync.getBlocking());
    REQUIRE(rectification->inputSync.getMaxSize() == 1);
    REQUIRE_FALSE(rectification->sync->runOnHost());
    rectification->setRunOnHost(true);
    REQUIRE(rectification->sync->runOnHost());
}

TEST_CASE("Stereo nodes pair in Rectification with the rules of their own Sync", "[Rectification]") {
    const auto check = [](dai::Node& node, dai::node::Sync& outer, dai::node::Sync& inner) {
        outer.setSyncThreshold(std::chrono::milliseconds(20));
        outer.setSyncAttempts(3);
        outer.setTimestampSource(dai::node::Sync::TimestampSource::HOST);
        node.buildStage1();
        REQUIRE(inner.getSyncThreshold() == std::chrono::milliseconds(20));
        REQUIRE(inner.getSyncAttempts() == 3);
        REQUIRE(inner.getTimestampSource() == dai::node::Sync::TimestampSource::HOST);
    };
    SECTION("GPUStereo") {
        auto node = dai::node::GPUStereo::create();
        check(*node, *node->sync, *(*node->rectification)->sync);
    }
    SECTION("NeuralDepth") {
        auto node = dai::node::NeuralDepth::create();
        check(*node, *node->sync, *node->rectification->sync);
    }
}

TEST_CASE("Rectification needs both input1 and input2 linked", "[Rectification]") {
    dai::Pipeline pipeline(false);
    auto source = pipeline.create<dai::node::Rectification>();  // Its outputs stand for any ImgFrame outputs
    source->setRunOnHost(true);
    auto rectification = pipeline.create<dai::node::Rectification>();
    rectification->setRunOnHost(true);

    SECTION("one input only is an error that names the other input") {
        const auto linkFirst = GENERATE(true, false);
        source->output1.link(linkFirst ? rectification->input1 : rectification->input2);
        REQUIRE_THROWS_WITH(pipeline.build(), Catch::Matchers::ContainsSubstring(linkFirst ? "'input2' is not" : "'input1' is not"));
    }

    SECTION("both inputs go through the Sync subnode") {
        source->output1.link(rectification->input1);
        source->output2.link(rectification->input2);
        REQUIRE_NOTHROW(pipeline.build());
        REQUIRE(rectification->sync->out.getConnections().size() == 1);
    }

    SECTION("a synced pair on inputSync bypasses the Sync subnode") {
        source->syncedOutput.link(rectification->inputSync);
        REQUIRE_NOTHROW(pipeline.build());
        REQUIRE(rectification->sync->out.getConnections().empty());
    }

    SECTION("input1 and input2 cannot be linked together with inputSync") {
        source->syncedOutput.link(rectification->inputSync);
        source->output1.link(rectification->input1);
        source->output2.link(rectification->input2);
        REQUIRE_THROWS_WITH(pipeline.build(), Catch::Matchers::ContainsSubstring("not both"));
    }

    SECTION("only ImgFrame outputs can be linked") {
        // syncedOutput sends a MessageGroup, which the Sync subnode's inputs would take
        REQUIRE_THROWS(source->syncedOutput.link(rectification->input1));
        REQUIRE_THROWS(source->syncedOutput.link(rectification->input2));
    }
}

TEST_CASE("Rectification alpha scaling is optional, validated and serialized", "[Rectification]") {
    auto node = dai::node::Rectification::create();
    REQUIRE_FALSE(node->getAlphaScaling());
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
    REQUIRE(node->getAlphaScaling() == alpha);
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

TEST_CASE("Rectification alpha of a flipped image is the flipped projection of the upright one", "[Rectification]") {
    using Matrix = std::array<std::array<float, 3>, 3>;
    const Matrix left = {{{280, 0, 322}, {0, 278, 205}, {0, 0, 1}}};
    const Matrix right = {{{290, 0, 315}, {0, 285, 198}, {0, 0, 1}}};
    const std::vector<float> distortion = {-0.12f, 0.02f, 0.001f, -0.002f, 0, 0.01f, 0, 0, 0, 0, 0, 0, 0.002f, -0.003f};
    const double angle = 8 * std::acos(-1.) / 180;
    const Matrix rotation = {{{float(std::cos(angle)), 0, float(std::sin(angle))}, {0, 1, 0}, {float(-std::sin(angle)), 0, float(std::cos(angle))}}};
    const Matrix identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const bool mirror = GENERATE(false, true), flip = GENERATE(false, true);
    const float alpha = GENERATE(0.f, 0.5f, 1.f);
    CAPTURE(mirror, flip, alpha);
    const auto flipped = [&](Matrix k) {  // A reversed sensor readout moves pixel x to 639 - x and pixel y to 399 - y
        if(mirror) k[0] = {-k[0][0], 0, 639 - k[0][2]};
        if(flip) k[1] = {0, -k[1][1], 399 - k[1][2]};
        return k;
    };
    const auto checkEqual = [](const Matrix& actual, const Matrix& expected) {
        for(int row = 0; row < 3; ++row)
            for(int col = 0; col < 3; ++col) REQUIRE_THAT(actual[row][col], Catch::Matchers::WithinAbs(expected[row][col], 1e-2));
    };
    checkEqual(dai::impl::undistortionAlphaCameraMatrix(flipped(left), distortion, 640, 400, alpha),
               flipped(dai::impl::undistortionAlphaCameraMatrix(left, distortion, 640, 400, alpha)));
    const auto upright = dai::impl::rectificationAlphaCameraMatrix(left, distortion, rotation, 640, 400, right, distortion, identity, 640, 400, alpha);
    // Both outputs use the left projection, so they follow the left flips whatever the right image has.
    for(const auto& rightCamera : {right, flipped(right)}) {
        checkEqual(dai::impl::rectificationAlphaCameraMatrix(flipped(left), distortion, rotation, 640, 400, rightCamera, distortion, identity, 640, 400, alpha),
                   flipped(upright));
    }
}

TEST_CASE("Rectification alpha gives a usable camera matrix when inverse distortion diverges", "[Rectification]") {
    const std::array<std::array<float, 3>, 3> camera = {{{282.95117f, 0, 320.87778f}, {0, 282.93619f, 207.48785f}, {0, 0, 1}}};
    const std::vector<float> distortion = {
        3.735673f, 0.8699237f, -0.00016751155f, -0.00013669895f, 0.00042511197f, 4.0971594f, 1.9734901f, 0.07592426f, 0, 0, 0, 0, 0.007924243f, -0.0017036654f};
    const double angle = 8 * std::acos(-1.) / 180;
    const std::array<std::array<float, 3>, 3> rotation = {
        {{float(std::cos(angle)), 0, float(std::sin(angle))}, {0, 1, 0}, {float(-std::sin(angle)), 0, float(std::cos(angle))}}};
    const std::array<std::array<float, 3>, 3> identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const float alpha = GENERATE(0.f, 0.5f, 1.f);
    CAPTURE(alpha);
    const auto matrix = dai::impl::rectificationAlphaCameraMatrix(camera, distortion, rotation, 640, 400, camera, distortion, identity, 640, 400, alpha);
    for(const auto& row : matrix)
        for(const auto value : row) REQUIRE(std::isfinite(value));
    CAPTURE(matrix[0][0], matrix[1][1], matrix[0][2], matrix[1][2]);
    REQUIRE(matrix[0][0] > 0);
    REQUIRE(matrix[1][1] > 0);
    REQUIRE(matrix[0][2] >= 0);
    REQUIRE(matrix[0][2] <= 639);
    REQUIRE(matrix[1][2] >= 0);
    REQUIRE(matrix[1][2] <= 399);
    REQUIRE(matrix[2] == std::array<float, 3>{0, 0, 1});
}

TEST_CASE("Rectification alpha rejects extrapolation beyond the float range", "[Rectification]") {
    const std::array<std::array<float, 3>, 3> left = {{{64, 0, 32}, {0, 64, 32}, {0, 0, 1}}};
    const std::array<std::array<float, 3>, 3> right = {{{64, 0, 16}, {0, 64, 16}, {0, 0, 1}}};
    const std::array<std::array<float, 3>, 3> identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const std::vector<float> distortion;
    const auto project = [&](float alpha) {
        return dai::impl::rectificationAlphaCameraMatrix(left, distortion, identity, 65, 65, right, distortion, identity, 65, 65, alpha);
    };

    // Finite in double (about 3.4e39) but above the largest float.
    REQUIRE_THROWS_AS(project(-1e38F), std::invalid_argument);
    REQUIRE_THROWS_AS(project(-std::numeric_limits<float>::max()), std::invalid_argument);
    // Positive extrapolation of the same pair turns the focal length negative.
    REQUIRE_THROWS_AS(project(1e38F), std::invalid_argument);

    const auto matrix = project(-1);
    for(const auto& row : matrix) {
        for(const auto value : row) REQUIRE(std::isfinite(value));
    }
    REQUIRE(matrix[0][0] > 0);
    REQUIRE(matrix[1][1] > 0);
}

TEST_CASE("Rectification alpha rejects non-finite intrinsics and distortion", "[Rectification]") {
    const std::array<std::array<float, 3>, 3> camera = {{{500, 0, 320}, {0, 500, 200}, {0, 0, 1}}};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    REQUIRE_NOTHROW(dai::impl::undistortionAlphaCameraMatrix(camera, {-0.1F, 0.01F}, 640, 400, 0));
    for(const float bad : {nan, inf}) {
        REQUIRE_THROWS_AS(dai::impl::undistortionAlphaCameraMatrix(camera, {bad, 0.01F}, 640, 400, 0), std::invalid_argument);
        REQUIRE_THROWS_AS(dai::impl::undistortionAlphaCameraMatrix(camera, {-0.1F, 0, 0, 0, bad}, 640, 400, 0), std::invalid_argument);
        for(const auto& [row, col] : {std::pair<int, int>{0, 0}, {1, 1}, {0, 2}, {1, 2}}) {
            auto badCamera = camera;
            badCamera[row][col] = bad;
            REQUIRE_THROWS_AS(dai::impl::undistortionAlphaCameraMatrix(badCamera, {}, 640, 400, 0), std::invalid_argument);
            REQUIRE_THROWS_AS(dai::impl::requireFiniteCalibration(badCamera, {}), std::invalid_argument);
        }
        REQUIRE_THROWS_AS(dai::impl::requireFiniteCalibration(camera, {-0.1F, 0, 0, 0, bad}), std::invalid_argument);
    }
    REQUIRE_NOTHROW(dai::impl::requireFiniteCalibration(camera, {-0.1F, 0.01F}));
}

TEST_CASE("Rectification without alpha stops on a non-finite distortion coefficient instead of publishing a black frame", "[Rectification]") {
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    pipeline.start();
    for(int side = 0; side < 2; ++side) {
        const std::array<std::array<float, 3>, 3> intrinsic = {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}};
        dai::ImgTransformation transformation(64, 48, intrinsic);
        transformation.setDistortionCoefficients({std::numeric_limits<float>::quiet_NaN(), 0, 0, 0, 0});
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(cv::Mat(48, 64, CV_8UC1, cv::Scalar(200)), dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        (side == 0 ? left : right)->send(frame);
    }
    bool timedOut = false;
    REQUIRE_THROWS_AS(outputLeft->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut), dai::MessageQueue::QueueException);
    pipeline.stop();
}

TEST_CASE("Rectification preserves RGB and BGR formats through bypass and remapping", "[Rectification]") {
    const auto type = GENERATE(dai::ImgFrame::Type::RGB888i, dai::ImgFrame::Type::RGB888p, dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::BGR888p);
    const auto alpha =
        GENERATE(std::optional<float>{}, std::optional<float>{-0.5f}, std::optional<float>{0.f}, std::optional<float>{0.5f}, std::optional<float>{1.f});
    const bool resize = GENERATE(false, true);
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    if(alpha) rectify->setAlphaScaling(*alpha);
    if(resize) rectify->setOutputSize(32, 24);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    cv::Mat pixels(48, 64, CV_8UC3);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<cv::Vec3b>(y, x) = cv::Vec3b(x * 3, y * 4, 220 - x);
    pipeline.start();
    for(const bool distorted : {false, true, false}) {
        CAPTURE(type, distorted, alpha, resize);
        const std::vector<float> distortion = {distorted ? -0.1f : 0.f, 0, 0, 0, 0};
        for(int side = 0; side < 2; ++side) {
            const std::array<std::array<float, 3>, 3> intrinsic = {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}};
            dai::ImgTransformation transformation(64, 48, intrinsic);
            transformation.setDistortionCoefficients(distortion);
            transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setCvFrame(pixels, type);
            frame->setTransformation(transformation);
            (side == 0 ? left : right)->send(frame);
        }
        const cv::Mat intrinsic = (cv::Mat_<float>(3, 3) << 80, 0, 32, 0, 80, 24, 0, 0, 1);
        const std::array<std::array<float, 3>, 3> camera = {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}};
        const std::array<std::array<float, 3>, 3> identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
        const auto targetCamera =
            alpha ? dai::impl::rectificationAlphaCameraMatrix(camera, distortion, identity, 64, 48, camera, distortion, identity, 64, 48, *alpha) : camera;
        cv::Mat target = cv::Mat(3, 3, CV_32F, const_cast<float*>(targetCamera[0].data())).clone();
        target.convertTo(target, CV_32F);
        if(resize) {
            target.row(0) *= alpha ? 31.f / 63.f : 0.5f;  // Alpha fits bounds to the output pixel-center extent
            target.row(1) *= alpha ? 23.f / 47.f : 0.5f;
        }
        const cv::Size outputSize = resize ? cv::Size(32, 24) : pixels.size();
        cv::Mat mapX, mapY, expected;
        cv::initUndistortRectifyMap(intrinsic, distortion, cv::Mat::eye(3, 3, CV_32F), target, outputSize, CV_32FC1, mapX, mapY);
        cv::remap(pixels, expected, mapX, mapY, cv::INTER_LINEAR);
        for(auto& queue : {outputLeft, outputRight}) {
            bool timedOut = false;
            auto output = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(output);
            REQUIRE(output->getType() == type);
            REQUIRE(output->getData().size() == static_cast<size_t>(outputSize.area() * 3));
            const auto actualIntrinsic = output->transformation.getIntrinsicMatrix();
            for(int row = 0; row < 3; ++row)
                for(int col = 0; col < 3; ++col) REQUIRE(actualIntrinsic[row][col] == Catch::Approx(target.at<float>(row, col)));
            REQUIRE(cv::norm(output->getCvFrame(), expected, cv::NORM_INF) == 0);
        }
    }
    pipeline.stop();
}

TEST_CASE("Rectification rejects YUV422i input, distorted or already rectified", "[Rectification]") {
    const float k1 = GENERATE(-0.1f, 0.f);  // 0: already rectified, which must not forward a type that remapping rejects
    CAPTURE(k1);
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    pipeline.start();
    for(int side = 0; side < 2; ++side) {
        const std::array<std::array<float, 3>, 3> intrinsic = {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}};
        dai::ImgTransformation transformation(64, 48, intrinsic);
        transformation.setDistortionCoefficients({k1, 0, 0, 0, 0});
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setType(dai::ImgFrame::Type::YUV422i);
        frame->setSize(64, 48);
        frame->fb.stride = 64 * 2;
        frame->setData(std::vector<uint8_t>(64 * 48 * 2, 128));
        frame->setTransformation(transformation);
        (side == 0 ? left : right)->send(frame);
    }
    bool timedOut = false;
    REQUIRE_THROWS_AS(outputLeft->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut), dai::MessageQueue::QueueException);
    pipeline.stop();
}

TEST_CASE("Rectification keeps the 8-bit gray input type through bypass and remapping", "[Rectification]") {
    const auto type = GENERATE(dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::RAW8);
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    cv::Mat pixels(48, 64, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = static_cast<uint8_t>(x * 3 + y);
    pipeline.start();
    for(const bool distorted : {false, true, false}) {
        CAPTURE(type, distorted);
        const std::vector<float> distortion = {distorted ? -0.1f : 0.f, 0, 0, 0, 0};
        for(int side = 0; side < 2; ++side) {
            const std::array<std::array<float, 3>, 3> intrinsic = {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}};
            dai::ImgTransformation transformation(64, 48, intrinsic);
            transformation.setDistortionCoefficients(distortion);
            transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setCvFrame(pixels, type);
            frame->setTransformation(transformation);
            (side == 0 ? left : right)->send(frame);
        }
        const cv::Mat intrinsic = (cv::Mat_<float>(3, 3) << 80, 0, 32, 0, 80, 24, 0, 0, 1);
        cv::Mat mapX, mapY, expected;
        cv::initUndistortRectifyMap(intrinsic, distortion, cv::Mat::eye(3, 3, CV_32F), intrinsic, pixels.size(), CV_32FC1, mapX, mapY);
        cv::remap(pixels, expected, mapX, mapY, cv::INTER_LINEAR);
        for(auto& queue : {outputLeft, outputRight}) {
            bool timedOut = false;
            auto output = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(output);
            REQUIRE(output->getType() == type);
            REQUIRE(output->getStride() == 64);
            REQUIRE(cv::norm(output->getCvFrame(), expected, cv::NORM_INF) == 0);
        }
    }
    pipeline.stop();
}

TEST_CASE("Rectification remaps RAW16 input without truncating it to RAW8", "[Rectification]") {
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    cv::Mat pixels(48, 64, CV_16UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint16_t>(y, x) = static_cast<uint16_t>(1000 + x * 400 + y * 300);
    const std::vector<float> distortion = {-0.1f, 0, 0, 0, 0};
    pipeline.start();
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(64, 48, {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}});
        transformation.setDistortionCoefficients(distortion);
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::RAW16);
        frame->setTransformation(transformation);
        (side == 0 ? left : right)->send(frame);
    }
    const cv::Mat intrinsic = (cv::Mat_<float>(3, 3) << 80, 0, 32, 0, 80, 24, 0, 0, 1);
    cv::Mat mapX, mapY, expected;
    cv::initUndistortRectifyMap(intrinsic, distortion, cv::Mat::eye(3, 3, CV_32F), intrinsic, pixels.size(), CV_32FC1, mapX, mapY);
    cv::remap(pixels, expected, mapX, mapY, cv::INTER_LINEAR);
    for(auto& queue : {outputLeft, outputRight}) {
        bool timedOut = false;
        auto output = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(output);
        REQUIRE(output->getType() == dai::ImgFrame::Type::RAW16);
        REQUIRE(output->getStride() == 64 * 2);
        REQUIRE(output->getData().size() == static_cast<size_t>(64 * 48 * 2));
        REQUIRE(cv::norm(output->getFrame(), expected, cv::NORM_INF) == 0);
    }
    pipeline.stop();
}

namespace {
std::shared_ptr<dai::ImgFrame> pairFrame(bool right, int sequenceNum, std::chrono::steady_clock::time_point timestamp) {
    dai::ImgTransformation transformation(64, 48, {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}});
    transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {right ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setCvFrame(cv::Mat(48, 64, CV_8UC1, cv::Scalar(right ? 200 : 100)), dai::ImgFrame::Type::GRAY8);
    frame->setTransformation(transformation);
    frame->setSequenceNum(sequenceNum);
    frame->setTimestamp(timestamp);
    return frame;
}
}  // namespace

TEST_CASE("Rectification takes a pair that is already synced on inputSync", "[Rectification]") {
    dai::Pipeline pipeline(false);
    auto sync = pipeline.create<dai::node::Sync>();
    sync->setRunOnHost(true);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    auto left = sync->inputs["input1"].createInputQueue();
    auto right = sync->inputs["input2"].createInputQueue();
    sync->out.link(rectify->inputSync);
    auto output1 = rectify->output1.createOutputQueue();
    auto output2 = rectify->output2.createOutputQueue();
    pipeline.start();
    const auto timestamp = std::chrono::steady_clock::now();
    left->send(pairFrame(false, 3, timestamp));
    right->send(pairFrame(true, 3, timestamp));
    bool timedOut = false;
    auto frame1 = output1->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    auto frame2 = output2->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(frame1->getSequenceNum() == 3);
    REQUIRE(frame2->getSequenceNum() == 3);
    REQUIRE(rectify->sync->out.getConnections().empty());
    pipeline.stop();
}

TEST_CASE("Rectification keeps pairing by timestamp after one side loses a frame", "[Rectification]") {
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto synced = rectify->syncedOutput.createOutputQueue();
    pipeline.start();
    const auto start = std::chrono::steady_clock::now();
    const auto at = [&](int i) { return start + std::chrono::milliseconds(33 * i); };
    left->send(pairFrame(false, 0, at(0)));
    for(int i = 1; i <= 3; ++i) {
        left->send(pairFrame(false, i, at(i)));
        right->send(pairFrame(true, i, at(i)));
    }
    for(int i = 1; i <= 3; ++i) {
        bool timedOut = false;
        auto group = synced->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(group->get<dai::ImgFrame>("output1")->getSequenceNum() == i);
        REQUIRE(group->get<dai::ImgFrame>("output2")->getSequenceNum() == i);
    }
    pipeline.stop();
}

TEST_CASE("Rectification pairs frames only within the sync threshold", "[Rectification]") {
    const auto threshold = GENERATE(std::chrono::milliseconds(10), std::chrono::milliseconds(30));
    CAPTURE(threshold.count());
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    rectify->sync->setSyncThreshold(threshold);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto synced = rectify->syncedOutput.createOutputQueue();
    pipeline.start();
    const auto start = std::chrono::steady_clock::now();
    left->send(pairFrame(false, 1, start));
    right->send(pairFrame(true, 1, start + std::chrono::milliseconds(20)));
    bool timedOut = false;
    auto group = synced->get<dai::MessageGroup>(std::chrono::milliseconds(500), timedOut);
    REQUIRE(timedOut == (threshold < std::chrono::milliseconds(20)));
    pipeline.stop();
}

TEST_CASE("Rectification sends the rectified pair as one MessageGroup on syncedOutput", "[Rectification]") {
    // With only syncedOutput linked, or with all three outputs linked
    const auto linkSingleOutputs = GENERATE(false, true);
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto synced = rectify->syncedOutput.createOutputQueue();
    std::shared_ptr<dai::MessageQueue> outputLeft, outputRight;
    if(linkSingleOutputs) {
        outputLeft = rectify->output1.createOutputQueue();
        outputRight = rectify->output2.createOutputQueue();
    }
    cv::Mat pixels(48, 64, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = static_cast<uint8_t>(x * 2 + y * 2);
    const std::vector<float> distortion = {-0.1f, 0, 0, 0, 0};
    pipeline.start();
    const auto pairTimestamp = std::chrono::steady_clock::now();
    const auto pairSystemTimestamp = std::chrono::system_clock::now();
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(64, 48, {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}});
        transformation.setDistortionCoefficients(distortion);
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        frame->setSequenceNum(7);
        frame->setTimestamp(pairTimestamp);
        frame->setTimestampSystem(pairSystemTimestamp);
        (side == 0 ? left : right)->send(frame);
    }
    const cv::Mat intrinsic = (cv::Mat_<float>(3, 3) << 80, 0, 32, 0, 80, 24, 0, 0, 1);
    cv::Mat mapX, mapY, expected;
    cv::initUndistortRectifyMap(intrinsic, distortion, cv::Mat::eye(3, 3, CV_32F), intrinsic, pixels.size(), CV_32FC1, mapX, mapY);
    cv::remap(pixels, expected, mapX, mapY, cv::INTER_LINEAR);

    bool timedOut = false;
    auto group = synced->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(group);
    REQUIRE(group->getSequenceNum() == 7);
    REQUIRE(group->getTimestampSource() == dai::node::Sync::TimestampSource::HOST);
    REQUIRE(group->getTimestamp() == pairTimestamp);
    REQUIRE(group->getTimestampSystem().has_value());
    REQUIRE(group->getTimestampSystem() == group->get<dai::ImgFrame>("output1")->getTimestampSystem());
    for(const auto* name : {"output1", "output2"}) {
        auto frame = group->get<dai::ImgFrame>(name);
        REQUIRE(frame);
        REQUIRE(cv::norm(frame->getFrame(), expected, cv::NORM_INF) == 0);
    }
    if(linkSingleOutputs) {
        // The single outputs send the very frames that are in the group
        auto single1 = outputLeft->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        auto single2 = outputRight->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(single1 == group->get<dai::ImgFrame>("output1"));
        REQUIRE(single2 == group->get<dai::ImgFrame>("output2"));
    }
    pipeline.stop();
}

TEST_CASE("Rectification forwards already rectified frames and resumes remapping when geometry changes", "[Rectification]") {
    const auto change = GENERATE(1, 2, 3);
    const auto resize = GENERATE(false, true);
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    if(resize) rectify->setOutputSize(32, 24);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    auto passthroughLeft = rectify->passthrough1.createOutputQueue();
    auto passthroughRight = rectify->passthrough2.createOutputQueue();
    // Different gradients per side, so a swapped or unremapped output cannot match the reference
    cv::Mat pixelsLeft(48, 64, CV_8UC1), pixelsRight(48, 64, CV_8UC1);
    for(int y = 0; y < 48; ++y) {
        for(int x = 0; x < 64; ++x) {
            pixelsLeft.at<uint8_t>(y, x) = static_cast<uint8_t>(x * 2 + y * 2);
            pixelsRight.at<uint8_t>(y, x) = static_cast<uint8_t>(250 - x * 3 - y);
        }
    }
    const cv::Size inputSize(64, 48);
    const cv::Size outputSize = resize ? cv::Size(32, 24) : inputSize;
    pipeline.start();
    for(const auto stage : {0, 0, change, change, 0, 0}) {
        CAPTURE(stage, resize);
        const std::vector<float> distortion = {stage == 1 ? -0.1f : 0.f, 0, 0, 0, 0};
        const cv::Mat cameraLeft = (cv::Mat_<float>(3, 3) << 80, 0, 32, 0, 80, 24, 0, 0, 1);
        const cv::Mat cameraRight = (cv::Mat_<float>(3, 3) << (stage == 3 ? 90 : 80), 0, 32, 0, 80, 24, 0, 0, 1);
        const float baselineY = stage == 2 ? 1.f : 0.f;
        auto frame = [&](bool rightSide) {
            const auto& camera = rightSide ? cameraRight : cameraLeft;
            std::array<std::array<float, 3>, 3> intrinsic;
            for(int row = 0; row < 3; ++row)
                for(int col = 0; col < 3; ++col) intrinsic[row][col] = camera.at<float>(row, col);
            dai::ImgTransformation transformation(64, 48, intrinsic);
            if(stage == 1) transformation.setDistortionCoefficients(distortion);
            const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
            dai::Extrinsics pose(identity, {rightSide ? 7.5f : 0.f, rightSide ? baselineY : 0.f, 0}, dai::CameraBoardSocket::CAM_A);
            transformation.setExtrinsics(pose);
            auto image = std::make_shared<dai::ImgFrame>();
            image->setCvFrame(rightSide ? pixelsRight : pixelsLeft, dai::ImgFrame::Type::RAW8);
            image->setTransformation(transformation);
            return image;
        };
        const auto inputLeft = frame(false);
        const auto inputRight = frame(true);
        left->send(inputLeft);
        right->send(inputRight);

        // OpenCV reference: both sides are rectified into the left camera, scaled to the output size
        cv::Mat rotationLeft, rotationRight, projectionLeft, projectionRight, disparityToDepth;
        cv::stereoRectify(cv::Mat_<double>(cameraLeft),
                          distortion,
                          cv::Mat_<double>(cameraRight),
                          distortion,
                          inputSize,
                          cv::Mat::eye(3, 3, CV_64F),
                          cv::Vec3d(-7.5, -baselineY, 0),
                          rotationLeft,
                          rotationRight,
                          projectionLeft,
                          projectionRight,
                          disparityToDepth);
        rotationLeft.convertTo(rotationLeft, CV_32F);
        rotationRight.convertTo(rotationRight, CV_32F);
        cv::Mat target = cameraLeft.clone();
        target.row(0) *= static_cast<float>(outputSize.width) / static_cast<float>(inputSize.width);
        target.row(1) *= static_cast<float>(outputSize.height) / static_cast<float>(inputSize.height);
        auto reference = [&](const cv::Mat& pixels, const cv::Mat& camera, const cv::Mat& rotation) {
            cv::Mat mapX, mapY, expected;
            cv::initUndistortRectifyMap(camera, distortion, rotation, target, outputSize, CV_32FC1, mapX, mapY);
            cv::remap(pixels, expected, mapX, mapY, cv::INTER_LINEAR);
            return expected;
        };
        const cv::Mat expectedLeft = reference(pixelsLeft, cameraLeft, rotationLeft);
        const cv::Mat expectedRight = reference(pixelsRight, cameraRight, rotationRight);

        // Bypass is checked by pixel equality with the input; a changed geometry has to change the pixels
        const bool bypass = stage == 0 && !resize;
        if(bypass) {
            REQUIRE(cv::norm(expectedLeft, pixelsLeft, cv::NORM_INF) == 0);
            REQUIRE(cv::norm(expectedRight, pixelsRight, cv::NORM_INF) == 0);
        } else if(!resize) {
            REQUIRE(cv::norm(expectedLeft, pixelsLeft, cv::NORM_INF) + cv::norm(expectedRight, pixelsRight, cv::NORM_INF) > 0);
        }

        auto receive = [](const std::shared_ptr<dai::MessageQueue>& queue) {
            bool timedOut = false;
            auto image = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(image);
            return image;
        };
        auto requireImage = [](const dai::ImgFrame& image, const cv::Mat& expected, const cv::Mat& camera) {
            REQUIRE(image.getType() == dai::ImgFrame::Type::RAW8);
            REQUIRE(static_cast<int>(image.getWidth()) == expected.cols);
            REQUIRE(static_cast<int>(image.getHeight()) == expected.rows);
            REQUIRE(image.getData().size() == expected.total());
            // getCvFrame is not const
            const cv::Mat actual(expected.rows, expected.cols, CV_8UC1, const_cast<uint8_t*>(image.getData().data()), image.getStride());
            REQUIRE(cv::norm(actual, expected, cv::NORM_INF) == 0);
            const auto intrinsic = image.transformation.getIntrinsicMatrix();
            for(int row = 0; row < 3; ++row)
                for(int col = 0; col < 3; ++col) REQUIRE(intrinsic[row][col] == Catch::Approx(camera.at<float>(row, col)));
            REQUIRE(image.transformation.getSize() == std::pair<size_t, size_t>(expected.cols, expected.rows));
        };
        const auto actualLeft = receive(outputLeft);
        const auto actualRight = receive(outputRight);
        requireImage(*actualLeft, expectedLeft, target);
        requireImage(*actualRight, expectedRight, target);
        // Bypass forwards the input message itself, without a copy; remapping publishes a new one
        REQUIRE((actualLeft == inputLeft) == bypass);
        REQUIRE((actualRight == inputRight) == bypass);
        const auto forwardedLeft = receive(passthroughLeft);
        const auto forwardedRight = receive(passthroughRight);
        REQUIRE(forwardedLeft == inputLeft);
        REQUIRE(forwardedRight == inputRight);
        requireImage(*forwardedLeft, pixelsLeft, cameraLeft);
        requireImage(*forwardedRight, pixelsRight, cameraRight);
    }
    pipeline.stop();
}
#endif

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
TEST_CASE("Host Rectification falls back to AUTO for device-only backends", "[Rectification]") {
    const auto backend = GENERATE(dai::Backend::HW, dai::Backend::GPU);
    CAPTURE(backend);
    dai::Pipeline pipeline(false);
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    rectify->setBackend(backend);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    cv::Mat pixels(48, 64, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = static_cast<uint8_t>(x * 3 + y);
    const std::array<std::array<float, 3>, 3> camera = {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}};
    const std::vector<float> distortion = {-0.1f, 0, 0, 0, 0};
    pipeline.start();
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(64, 48, camera);
        transformation.setDistortionCoefficients(distortion);
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        (side == 0 ? left : right)->send(frame);
    }
    const cv::Mat intrinsic = (cv::Mat_<float>(3, 3) << 80, 0, 32, 0, 80, 24, 0, 0, 1);
    cv::Mat mapX, mapY, expected;
    cv::initUndistortRectifyMap(intrinsic, distortion, cv::Mat::eye(3, 3, CV_32F), intrinsic, pixels.size(), CV_32FC1, mapX, mapY);
    cv::remap(pixels, expected, mapX, mapY, cv::INTER_LINEAR);
    for(auto& queue : {outputLeft, outputRight}) {
        bool timedOut = false;
        auto output = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(output);
        REQUIRE(cv::norm(output->getCvFrame(), expected, cv::NORM_INF) == 0);
    }
    REQUIRE(rectify->getBackend() == backend);  // the fallback keeps the requested backend
    pipeline.stop();
}
#endif
