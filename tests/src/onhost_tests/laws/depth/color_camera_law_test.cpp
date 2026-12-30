#include <depthai/pipeline/node/ColorCamera.hpp>
#include <depthai/pipeline/node/MonoCamera.hpp>
#include <set>

#include "../../../helpers/law_test.hpp"
#if defined(_MSC_VER)
    #pragma warning(disable : 4996)
#else
    #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
using Pair = std::tuple<int, int>;
using Res = dai::ColorCameraProperties::SensorResolution;
using dai::node::ColorCamera;
using dai::node::MonoCamera;

static const std::map<Res, Pair> modes = {{Res::THE_1080_P, {1920, 1080}},
                                          {Res::THE_4_K, {3840, 2160}},
                                          {Res::THE_12_MP, {4056, 3040}},
                                          {Res::THE_13_MP, {4208, 3120}},
                                          {Res::THE_720_P, {1280, 720}},
                                          {Res::THE_800_P, {1280, 800}},
                                          {Res::THE_1200_P, {1920, 1200}},
                                          {Res::THE_5_MP, {2592, 1944}},
                                          {Res::THE_4000X3000, {4000, 3000}},
                                          {Res::THE_5312X6000, {5312, 6000}},
                                          {Res::THE_48_MP, {8000, 6000}},
                                          {Res::THE_240X180, {240, 180}},
                                          {Res::THE_1280X962, {1280, 962}},
                                          {Res::THE_2000X1500, {2000, 1500}},
                                          {Res::THE_2028X1520, {2028, 1520}},
                                          {Res::THE_2104X1560, {2104, 1560}},
                                          {Res::THE_1440X1080, {1440, 1080}},
                                          {Res::THE_1352X1012, {1352, 1012}},
                                          {Res::THE_2024X1520, {2024, 1520}}};

TEST_CASE("the ISP image of a ColorCamera is the sensor mode times the scale, rounded up, and a video that fits in the sensor is centred") {
    for(const auto& [mode, size] : modes) {
        const auto [width, height] = size;
        CAPTURE(width, height);
        const auto camera = ColorCamera::create();
        camera->setResolution(mode);
        CHECK(camera->getResolutionSize() == size);
        CHECK(camera->getIspSize() == size);
        if(camera->getVideoWidth() <= width && camera->getVideoHeight() <= height) {  // The automatic size is too large for some small modes
            // The left and the right border differ by at most one pixel
            CHECK_THAT(2 * camera->getSensorCropX() * width + camera->getVideoWidth(), WithinAbs(width, 1.001));
            CHECK_THAT(2 * camera->getSensorCropY() * height + camera->getVideoHeight(), WithinAbs(height, 1.001));
        }
        const std::array<Pair, 2> automatic = {camera->getVideoSize(), camera->getStillSize()};
        for(auto [num, den, vNum, vDen] : {std::array<int, 4>{1, 2, 1, 3}, {3, 16, 13, 16}, {1, 1, 1, 1}, {1, 64, 1, 32}}) {
            camera->setIspScale(num, den, vNum, vDen);
            CHECK(camera->getIspSize() == Pair{int(std::ceil(double(width) * num / den)), int(std::ceil(double(height) * vNum / vDen))});
        }
        camera->setIspScale(0, 2);  // Not a scale
        CHECK((camera->getIspSize() == size && camera->getVideoSize() == automatic[0] && camera->getStillSize() == automatic[1]));
        for(auto [w, h] : {Pair{-1, 480}, {640, -1}}) {  // Both are necessary
            camera->setVideoSize(w, h), camera->setStillSize(w, h);
            CHECK((camera->getVideoSize() == automatic[0] && camera->getStillSize() == automatic[1]));
        }
    }
    using Mono = dai::MonoCameraProperties::SensorResolution;
    for(auto [mono, color] : {std::pair{Mono::THE_720_P, Res::THE_720_P},
                              {Mono::THE_800_P, Res::THE_800_P},
                              {Mono::THE_1200_P, Res::THE_1200_P},
                              {Mono::THE_4000X3000, Res::THE_4000X3000}}) {
        const auto camera = MonoCamera::create();
        camera->setResolution(mono);
        CHECK(camera->getResolutionSize() == modes.at(color));
    }
}

TEST_CASE("a ColorCamera sends the complete sensor as video up to 4K, and as still picture without the last columns that the encoder cannot use") {
    for(auto mode : {Res::THE_1080_P, Res::THE_4_K, Res::THE_12_MP, Res::THE_13_MP, Res::THE_1200_P, Res::THE_4000X3000, Res::THE_5312X6000, Res::THE_48_MP}) {
        const auto camera = ColorCamera::create();
        camera->setResolution(mode);
        const auto [width, height] = modes.at(mode);
        CAPTURE(width, height);
        CHECK(camera->getVideoSize() == Pair{std::min(width, 3840), std::min(height, 2160)});
        CHECK(camera->getStillSize() == Pair{width / 32 * 32, height});
    }
    for(auto mode : {Res::THE_1080_P, Res::THE_4_K}) {
        const auto camera = ColorCamera::create();
        camera->setResolution(mode), camera->setIspScale(1, 2);
        CHECK((camera->getVideoSize() == camera->getIspSize() && camera->getStillSize() == camera->getIspSize()));
    }
}

TEST_CASE("the colour order, the interleaving and the number type choose the type of the preview frames one at a time") {
    using Type = dai::ImgFrame::Type;
    using Order = dai::ColorCameraProperties::ColorOrder;
    const Type types[2][2][2] = {{{Type::BGR888p, Type::BGRF16F16F16p}, {Type::BGR888i, Type::BGRF16F16F16i}},  // [RGB][interleaved][fp16]
                                 {{Type::RGB888p, Type::RGBF16F16F16p}, {Type::RGB888i, Type::RGBF16F16F16i}}};
    const auto camera = ColorCamera::create();
    Rand r(1);
    camera->setPreviewType(types[0][0][0]);
    std::array<int, 3> is{};
    for(int i = 0; i < 200; ++i) {
        const int changed = r.integer(0, 2), value = r.integer(0, 1);
        CAPTURE(is, changed, value);
        if(changed == 0) camera->setColorOrder(value ? Order::RGB : Order::BGR);
        if(changed == 1) camera->setInterleaved(value == 1);
        if(changed == 2) camera->setFp16(value == 1);
        is[changed] = value;
        REQUIRE(camera->getPreviewType() == types[is[0]][is[1]][is[2]]);
    }
}

TEST_CASE("a crop, a socket and a mesh step outside their range are refused") {
    for(int id : {-1, 4}) {
        CHECK_THROWS(ColorCamera::create()->setCamId(id));
        CHECK_THROWS(MonoCamera::create()->setCamId(id));
    }
    for(float bad : {-0.001f, 1.f}) {
        CHECK_THROWS(ColorCamera::create()->setSensorCrop(bad, 0.5f));
        CHECK_THROWS(ColorCamera::create()->setSensorCrop(0.5f, bad));
    }
    for(int bad : {0, -1, 65536}) {
        CHECK_THROWS(dai::node::StereoDepth::create()->setMeshStep(bad, 8));
        CHECK_THROWS(dai::node::StereoDepth::create()->setMeshStep(8, bad));
    }
}

TEST_CASE("the recordings of two cameras have different names, and a camera without a socket cannot be recorded") {
    const auto namesOf = [](auto node) {
        const dai::SourceNode& source = *node;
        node->properties.boardSocket = dai::CameraBoardSocket::AUTO;
        CHECK_THROWS(source.getNodeRecordParams());
        std::set<std::string> names;
        for(auto socket : {dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, dai::CameraBoardSocket::CAM_D}) {
            node->properties.boardSocket = socket;
            CHECK(names.insert(source.getNodeRecordParams().name).second);
        }
        return names;
    };
    const auto names = namesOf(dai::node::Camera::create());  // A recording of one kind of camera node is a replay for each kind
    CHECK(namesOf(ColorCamera::create()) == names);
    CHECK(namesOf(MonoCamera::create()) == names);
}
