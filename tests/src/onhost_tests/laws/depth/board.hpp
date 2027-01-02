#pragma once
#include "../../../helpers/fake_helpers.hpp"
using Sensor = dai::CameraSensorType;
using Platform = dai::Platform;
using Zoo = dai::DeviceModelZoo;
using Size = std::pair<uint32_t, uint32_t>;

inline const std::vector<Zoo> firstModels = {
    Zoo::NEURAL_DEPTH_768X480, Zoo::NEURAL_DEPTH_576X360, Zoo::NEURAL_DEPTH_480X300, Zoo::NEURAL_DEPTH_384X240, Zoo::TOF_NEURAL_FUSION_672X804};
inline const std::vector<Zoo> allModels = {Zoo::TOF_NEURAL_FUSION_672X804,
                                           Zoo::NEURAL_DEPTH_1248X780,
                                           Zoo::NEURAL_DEPTH_1056X660,
                                           Zoo::NEURAL_DEPTH_960X600,
                                           Zoo::NEURAL_DEPTH_864X540,
                                           Zoo::NEURAL_DEPTH_768X480,
                                           Zoo::NEURAL_DEPTH_576X360,
                                           Zoo::NEURAL_DEPTH_480X300,
                                           Zoo::NEURAL_DEPTH_384X240,
                                           Zoo::NEURAL_DEPTH_288X180,
                                           Zoo::NEURAL_DEPTH_192X120};

enum StereoSensor { SMALL, MEDIUM, LARGE };
struct Hardware {
    StereoSensor stereo = SMALL;
    bool tof = false, calibrated = true, gpu = true;
    std::vector<Zoo> models = allModels;
};

struct Board {
    FakeCamera camera;
    std::shared_ptr<dai::Device> device;
    std::vector<dai::StereoPair> pairs;
    std::vector<dai::CameraFeatures> features;
    std::vector<Zoo> models;
    bool fastNeural = true;

    explicit Board(Platform platform = Platform::RVC4, const Hardware& hardware = {}, std::optional<std::string> osVersion = std::string("1.50.0"))
        : camera(platform == Platform::RVC4 ? X_LINK_RVC4 : X_LINK_MYRIAD_X) {
        if(!osVersion) {
            camera.on("getOSVersion", [](const Json&) -> Json { throw std::runtime_error("unsupported"); });
            fastNeural = false;
        } else {
            camera.on("getOSVersion", *osVersion);
            fastNeural = !osVersion->empty() && dai::Version(*osVersion) >= dai::Version(1, 47, 0);
        }
        device = std::make_shared<dai::Device>(camera.info());
        set(hardware);
    }
    bool rvc4() const {
        return camera.platform == X_LINK_RVC4;
    }
    void setFeatures(const std::vector<dai::CameraFeatures>& all) {
        features = all;
        std::vector<Socket> sockets;
        for(const auto& f : all) sockets.push_back(f.socket);
        camera.on("getConnectedCameraFeatures", all);
        camera.on("getConnectedCameras", sockets);
    }
    void set(const Hardware& h) {
        static const std::array<std::vector<std::pair<int, int>>, 3> modes = {
            {{{1280, 800}, {1280, 800}, {640, 400}}, {{2592, 1944}, {2592, 1944}, {1296, 972}}, {{8000, 6000}, {4000, 3000}, {2000, 1500}}}};
        std::vector<dai::CameraFeatures> all = {FakeCamera::sensor(Socket::CAM_A, Sensor::COLOR, modes[LARGE]),
                                                FakeCamera::sensor(Socket::CAM_B, Sensor::MONO, modes[h.stereo]),
                                                FakeCamera::sensor(Socket::CAM_C, Sensor::MONO, modes[h.stereo])};
        for(auto& f : all) {
            if(f.width != 8000) continue;
            f.configs.push_back(f.configs[1]);
            f.configs.back().width = 4800, f.configs.back().height = 3600, f.configs.back().fov = dai::Rect(0.2f, 0.2f, 0.6f, 0.6f, true);
        }
        if(h.tof) all.push_back(FakeCamera::sensor(Socket::CAM_D, Sensor::TOF, {rvc4() ? std::pair{1344, 7244} : std::pair{1280, 960}}));
        setFeatures(all);

        dai::CalibrationHandler calibration;
        const std::vector<std::vector<float>> same = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for(auto socket : {Socket::CAM_A, Socket::CAM_B, Socket::CAM_C})
            calibration.setCameraIntrinsics(socket, {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, 1280, 800);
        calibration.setCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, same, {-7.5f, 0, 0}, {-7.5f, 0, 0});
        calibration.setCameraExtrinsics(Socket::CAM_A, Socket::CAM_C, same, {0, -3.75f, 0}, {0, -3.75f, 0});
        camera.setCalibration(h.calibrated ? calibration : dai::CalibrationHandler());
        camera.on("isCalibrationAvailable", h.calibrated);
        pairs.clear();
        if(h.calibrated) pairs = {{Socket::CAM_B, Socket::CAM_C, 7.5f, false}, {Socket::CAM_A, Socket::CAM_C, 3.75f, true}};

        models = h.models;
        if(!rvc4()) return;
        camera.on("getSupportedDeviceModels", models);
        camera.on("isNeuralDepthSupported", models.size() >= 4);  // An OS has at least the first four models, or none
        camera.on("hasGPU", h.gpu);
    }
};
