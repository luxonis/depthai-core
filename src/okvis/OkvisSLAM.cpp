#include "depthai/okvis/OkvisSLAM.hpp"

#include <glog/logging.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <map>
#include <mutex>
#include <okvis/Parameters.hpp>
#include <okvis/ThreadedSlam.hpp>
#include <okvis/ViParametersReader.hpp>
#include <okvis/cameras/EquidistantDistortion.hpp>
#include <okvis/cameras/PinholeCamera.hpp>
#include <okvis/cameras/RadialTangentialDistortion.hpp>
#include <okvis/cameras/RadialTangentialDistortion8.hpp>
#include <opencv2/core.hpp>
#include <thread>
#if defined(__linux__) && defined(__aarch64__)
    #include <pthread.h>
    #include <sched.h>
#endif

#include "../utility/PimplImpl.hpp"
#include "OkvisHelpers.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/utility/LockingQueue.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ImgFrameView.hpp"
#include "utility/ImuResampler.hpp"

namespace dai {
namespace node {

namespace {

int64_t toNs(std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration> t) {
    return std::chrono::time_point_cast<std::chrono::nanoseconds>(t).time_since_epoch().count();
}

constexpr size_t MAX_FRAMES_IN_FLIGHT = 128;

Eigen::Isometry3d opticalToFlu() {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    Eigen::Matrix3d R;
    R << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    T.linear() = R;
    return T;
}

template <typename Matrix>
Eigen::Isometry3d toIsometry(const Matrix& m) {
    Eigen::Matrix3d R;
    for(int r = 0; r < 3; r++)
        for(int c = 0; c < 3; c++) R(r, c) = double(m[r][c]);
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::Quaterniond(R).normalized().toRotationMatrix();
    T.translation() = Eigen::Vector3d(double(m[0][3]), double(m[1][3]), double(m[2][3]));
    return T;
}

okvis::kinematics::Transformation toOkvisTransform(const Eigen::Isometry3d& T) {
    return okvis::kinematics::Transformation(T.translation(), Eigen::Quaterniond(T.linear()).normalized());
}

Eigen::Isometry3d fromOkvisTransform(const okvis::kinematics::Transformation& T) {
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.linear() = T.q().normalized().toRotationMatrix();
    out.translation() = T.r();
    return out;
}

cv::Mat toGray8(const std::shared_ptr<ImgFrame>& frame) {
    if(frame->getType() == ImgFrame::Type::RAW16) {
        const int w = static_cast<int>(frame->getWidth());
        const int h = static_cast<int>(frame->getHeight());
        const size_t stride = frame->getStride();
        const uint8_t* src = frame->getData().data();
        cv::Mat img(h, w, CV_8UC1);
        for(int y = 0; y < h; y++) {
            const auto* row = reinterpret_cast<const uint16_t*>(src + y * stride);
            uint8_t* dst = img.ptr<uint8_t>(y);
            for(int x = 0; x < w; x++) dst[x] = static_cast<uint8_t>(row[x] >> 8);
        }
        return img;
    }
    return utility::getCvFrameView(*frame).clone();
}

std::string findVocabularyDir(const std::string& explicitDir) {
    std::vector<std::string> candidates;
    if(!explicitDir.empty()) {
        candidates.push_back(explicitDir);
    } else {
        if(const char* envDir = std::getenv("OKVIS_VOCABULARY_DIR")) {
            if(*envDir) candidates.emplace_back(envDir);
        }
        candidates.insert(candidates.end(), {".", "/app", "/app/libs", "/usr/local/share/okvis"});
    }
    for(const auto& dir : candidates) {
        std::ifstream f(dir + "/small_voc.yml.gz");
        if(f.good()) return dir;
    }
    throw std::runtime_error("OkvisSLAM: DBoW2 vocabulary 'small_voc.yml.gz' not found. Call setVocabularyDir() or set OKVIS_VOCABULARY_DIR.");
}

void ensureGlogInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() {
        if(!google::IsGoogleLoggingInitialized()) {
            google::InitGoogleLogging("depthai_okvis");
            FLAGS_minloglevel = 2;
            FLAGS_logtostderr = 1;
        }
    });
}

#if defined(__linux__) && defined(__aarch64__)
class BigCoreAffinity {
    cpu_set_t callerSet;
    bool active = false;

   public:
    BigCoreAffinity() {
        if(pthread_getaffinity_np(pthread_self(), sizeof(callerSet), &callerSet) != 0) return;
        std::vector<std::pair<int, int>> caps;
        int maxCap = 0;
        for(int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
            std::ifstream f("/sys/devices/system/cpu/cpu" + std::to_string(cpu) + "/cpu_capacity");
            int cap = 0;
            if(f >> cap && cap > 0) {
                caps.emplace_back(cpu, cap);
                maxCap = std::max(maxCap, cap);
            }
        }
        if(caps.empty() || maxCap <= 0) return;
        cpu_set_t big;
        CPU_ZERO(&big);
        int bigCount = 0;
        for(const auto& [cpu, cap] : caps) {
            if(cap * 2 >= maxCap) {
                CPU_SET(cpu, &big);
                ++bigCount;
            }
        }
        if(bigCount == 0 || static_cast<size_t>(bigCount) >= caps.size()) return;
        cpu_set_t effective;
        CPU_AND(&effective, &big, &callerSet);
        if(CPU_COUNT(&effective) == 0 || CPU_EQUAL(&effective, &callerSet)) return;
        if(pthread_setaffinity_np(pthread_self(), sizeof(effective), &effective) == 0) {
            active = true;
        }
    }
    ~BigCoreAffinity() {
        if(active) pthread_setaffinity_np(pthread_self(), sizeof(callerSet), &callerSet);
    }
};
#endif

}  // namespace

class OkvisSLAM::Impl {
   public:
    std::unique_ptr<okvis::ThreadedSlam> estimator;
    okvis::ViParameters params;

    Eigen::Isometry3d localTransform = []() {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        return T;
    }();
    Eigen::Isometry3d T_i_body = Eigen::Isometry3d::Identity();

    utility::ImuResampler imuResampler;
    bool imuCalibLoaded = false;
    std::atomic<bool> imuStarted{false};
    int64_t lastImuTsNs = 0;
    int64_t prevResampledTsNs = -1;
    std::atomic<int64_t> deviceMinusHostNs{0};

    struct PublishedResult {
        std::shared_ptr<Odometry> odom;
        std::shared_ptr<ImgFrame> frame;
        std::shared_ptr<PointCloudData> mapPoints;
    };

    std::mutex publishMtx;
    std::condition_variable publishCv;
    std::deque<PublishedResult> publishQueue;
    static constexpr size_t MAX_PUBLISH_QUEUE = 16;
    LockingQueue<std::shared_ptr<Odometry>> imuPublishQueue{MAX_PUBLISH_QUEUE, false};

    std::atomic<bool> ready{false};
    std::atomic<bool> stopping{false};
    std::mutex initializationMtx;
    std::string vocabularyDir;

    bool haveLastGoodPose = false;
    Eigen::Isometry3d lastGoodPose = Eigen::Isometry3d::Identity();

    std::mutex framesMtx;
    std::map<int64_t, std::shared_ptr<ImgFrame>> frames;
    int64_t lastFrameTsNs = -1;

    std::mutex propMtx;
    okvis_slam::OkvisImuOdometry imuOdometry;
    Odometry::TrackingStatus frameStatus = Odometry::TrackingStatus::OK;

    std::shared_ptr<Odometry> makeOdometry(const Eigen::Isometry3d& T_ws,
                                           const Eigen::Vector3d& v_w,
                                           const Eigen::Vector3d& omega_s,
                                           int64_t tNs,
                                           int64_t tDeviceNs,
                                           Odometry::TrackingStatus status) const {
        const Eigen::Isometry3d pose = localTransform * T_ws * T_i_body;
        const Eigen::Quaterniond q(pose.linear());
        const Eigen::Vector3d t = pose.translation();
        const Eigen::Vector3d vel = localTransform.linear() * (v_w + T_ws.linear() * omega_s.cross(T_i_body.translation()));
        const Eigen::Vector3d gyro = T_i_body.linear().transpose() * omega_s;

        auto out = std::make_shared<Odometry>(t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w(), Point3d(vel.x(), vel.y(), vel.z()));
        out->angularVelocity = Point3d(gyro.x(), gyro.y(), gyro.z());
        out->status = status;
        out->mapStatus = params.estimator.do_loop_closures ? Odometry::MapStatus::LOCALIZED : Odometry::MapStatus::NONE;
        out->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(tNs)));
        out->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(tDeviceNs)));
        return out;
    }

    std::shared_ptr<ImgFrame> takeFrame(int64_t tNs) {
        std::lock_guard<std::mutex> lck(framesMtx);
        const auto it = frames.find(tNs);
        if(it == frames.end()) return nullptr;
        auto frame = it->second;
        frames.erase(frames.begin(), std::next(it));
        return frame;
    }
};

OkvisSLAM::OkvisSLAM() = default;
OkvisSLAM::~OkvisSLAM() {
    auto& d = *pimpl;
    d.stopping = true;
    d.publishCv.notify_all();
}

void OkvisSLAM::buildInternal() {
    sync->out.link(inSync);
    inSync.addCallback(std::bind(&OkvisSLAM::stereoCB, this, std::placeholders::_1));
    imu.addCallback(std::bind(&OkvisSLAM::imuCB, this, std::placeholders::_1));
}

void OkvisSLAM::onStart() {
    auto& d = *pimpl;
    d.vocabularyDir = findVocabularyDir(properties.vocabularyDir);
    ensureGlogInitialized();
    if(!properties.configPath.empty()) {
        cv::FileStorage config(properties.configPath, cv::FileStorage::READ);
        const auto cameras = config["cameras"];
        if(!cameras.isSeq() || cameras.size() != 2) {
            throw std::runtime_error("OkvisSLAM: expected two camera entries in " + properties.configPath);
        }
        for(const auto& camera : cameras) {
            const auto type = camera["distortion_type"];
            const auto distortion = static_cast<std::string>(type);
            const size_t coefficientCount = (distortion == "radialtangential8" || distortion == "plumb_bob8") ? 8 : 4;
            const auto coefficients = camera["distortion_coefficients"];
            const auto isSequence = [&](const char* name, size_t count) {
                const auto field = camera[name];
                return field.isSeq() && field.size() == count;
            };
            if(!isSequence("T_SC", 16) || !isSequence("image_dimension", 2) || !isSequence("focal_length", 2) || !isSequence("principal_point", 2)
               || !type.isString() || !coefficients.isSeq() || coefficients.size() < coefficientCount) {
                throw std::runtime_error("OkvisSLAM: incomplete camera calibration in " + properties.configPath);
            }
        }
        okvis::ViParametersReader reader(properties.configPath);
        reader.getParameters(d.params);
        if(d.params.nCameraSystem.numCameras() != 2 || d.params.nCameraSystem.distortionType(0) != d.params.nCameraSystem.distortionType(1)) {
            throw std::runtime_error("OkvisSLAM: configure two cameras with the same distortion type in " + properties.configPath);
        }
    } else if(auto pipeline = getParentPipeline(); pipeline.isCalibrationDataAvailable()) {
        const auto calibHandler = pipeline.getCalibrationData();
        if(!properties.imuExtrinsics && static_cast<int>(calibHandler.getEepromData().imuExtrinsics.toCameraSocket) < 0) {
            throw std::runtime_error(
                "OkvisSLAM: no camera-to-IMU extrinsics in device calibration. Calibrate IMU extrinsics, pass setImuExtrinsics(), or provide a YAML via "
                "setConfigPath().");
        }
    }
}

void OkvisSLAM::setConfig(const OkvisConfig& config) {
    if(config.doLoopClosures.has_value()) properties.doLoopClosures = config.doLoopClosures;
    if(config.doFinalBa.has_value()) properties.doFinalBa = config.doFinalBa;
    if(config.enforceRealtime.has_value()) properties.enforceRealtime = config.enforceRealtime;
    if(config.onlineExtrinsics.has_value()) properties.onlineExtrinsics = config.onlineExtrinsics;
    if(config.maxKeypoints > 0) properties.maxKeypoints = config.maxKeypoints;
    if(config.detectionThreshold > 0.0) properties.detectionThreshold = config.detectionThreshold;
    if(config.absoluteThreshold > 0.0) properties.absoluteThreshold = config.absoluteThreshold;
    if(config.numKeyframes > 0) properties.numKeyframes = config.numKeyframes;
}

void OkvisSLAM::setDefaultConfig() {
    properties = OkvisSLAMProperties{};
    pimpl->localTransform = Eigen::Isometry3d::Identity();
    pimpl->localTransform.linear() = Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

void OkvisSLAM::setLocalTransform(const std::shared_ptr<TransformData>& transform) {
    properties.localTransform = transform->transform;
    pimpl->localTransform = toIsometry(transform->transform.matrix);
}

void OkvisSLAM::setImuExtrinsics(const std::shared_ptr<TransformData>& imuExtr) {
    properties.imuExtrinsics = imuExtr->transform;
}

void OkvisSLAM::runSyncOnHost(bool runOnHost) {
    sync->setRunOnHost(runOnHost);
}

void OkvisSLAM::initialize(const std::vector<std::shared_ptr<ImgFrame>>& frames) {
    auto& d = *pimpl;
    if(properties.localTransform) {
        d.localTransform = toIsometry(properties.localTransform->matrix);
    }

    if(properties.configPath.empty()) {
        CalibrationHandler calibHandler = getParentPipeline().getCalibrationData();

        d.params = okvis::ViParameters();
        CameraBoardSocket firstCam = CameraBoardSocket::AUTO;
        Eigen::Isometry3d T_SC_0 = Eigen::Isometry3d::Identity();

        struct CamSpec {
            CameraBoardSocket camID;
            int w;
            int h;
            double fx;
            double fy;
            double cx;
            double cy;
            CameraModel model;
            std::vector<float> dist;
            std::shared_ptr<const okvis::kinematics::Transformation> T_SC_ptr;
            std::optional<std::tuple<std::array<double, 4>, double, double>> eqFit;
            std::optional<std::tuple<std::array<double, 4>, double, double>> rt4Fit;
        };
        std::vector<CamSpec> specs;
        specs.reserve(frames.size());

        for(size_t idx = 0; idx < frames.size(); ++idx) {
            const auto& frame = frames[idx];
            const int w = static_cast<int>(frame->getWidth());
            const int h = static_cast<int>(frame->getHeight());
            const auto camID = static_cast<CameraBoardSocket>(frame->getInstanceNum());

            Eigen::Isometry3d T_SC = Eigen::Isometry3d::Identity();
            if(idx == 0) {
                if(properties.imuExtrinsics) {
                    T_SC = toIsometry(properties.imuExtrinsics->matrix);
                } else {
                    const auto imuSocket = calibHandler.getEepromData().imuExtrinsics.toCameraSocket;
                    if(static_cast<int>(imuSocket) < 0) {
                        throw std::runtime_error("OkvisSLAM: no camera-to-IMU extrinsics in device calibration for " + toString(camID)
                                                 + ". Calibrate IMU extrinsics, pass setImuExtrinsics(), or provide a YAML via setConfigPath().");
                    }
                    T_SC = toIsometry(calibHandler.getCameraToImuExtrinsics(camID, properties.useSpecTranslation, LengthUnit::METER));
                }
                T_SC_0 = T_SC;
                firstCam = camID;
            } else {
                const auto T_c0_ck = toIsometry(calibHandler.getCameraExtrinsics(camID, firstCam, false, LengthUnit::METER));
                T_SC = T_SC_0 * T_c0_ck;
            }

            const bool haveFrameK = frame->getTransformation().isValid();
            const auto frameK = haveFrameK ? frame->getTransformation().getIntrinsicMatrix() : std::array<std::array<float, 3>, 3>{};
            const auto K = haveFrameK ? std::vector<std::vector<float>>{{frameK[0][0], frameK[0][1], frameK[0][2]},
                                                                        {frameK[1][0], frameK[1][1], frameK[1][2]},
                                                                        {frameK[2][0], frameK[2][1], frameK[2][2]}}
                                      : calibHandler.getCameraIntrinsics(camID, w, h);
            const auto model = calibHandler.getDistortionModel(camID);
            if(model != CameraModel::Perspective && model != CameraModel::Fisheye) {
                throw std::runtime_error("OkvisSLAM: unsupported camera distortion model for " + toString(camID));
            }
            const auto dist = calibHandler.getDistortionCoefficients(camID);
            const double fx = double(K[0][0]);
            const double fy = double(K[1][1]);
            const double cx = double(K[0][2]);
            const double cy = double(K[1][2]);

            CamSpec spec{camID,
                         w,
                         h,
                         fx,
                         fy,
                         cx,
                         cy,
                         model,
                         dist,
                         std::make_shared<const okvis::kinematics::Transformation>(toOkvisTransform(T_SC)),
                         std::nullopt,
                         std::nullopt};
            if(model == CameraModel::Perspective) {
                spec.eqFit = okvis_slam::tryRefitRationalToEquidistant(dist, w, h, fx, fy, cx, cy);
                spec.rt4Fit = okvis_slam::tryRefitRationalToRadTan4(dist, w, h, fx, fy, cx, cy);
            }
            specs.push_back(std::move(spec));
        }

        const auto model = specs.front().model;
        if(std::any_of(specs.begin(), specs.end(), [&](const CamSpec& s) { return s.model != model; })) {
            throw std::runtime_error("OkvisSLAM: configure matching distortion models for " + toString(specs.front().camID) + " and "
                                     + toString(specs.back().camID) + ", or provide a YAML via setConfigPath().");
        }
        const bool allPerspective = model == CameraModel::Perspective;
        const bool allEqFit = allPerspective && std::all_of(specs.begin(), specs.end(), [](const CamSpec& s) { return s.eqFit.has_value(); });
        const bool allRt4Fit = allPerspective && !allEqFit && std::all_of(specs.begin(), specs.end(), [](const CamSpec& s) { return s.rt4Fit.has_value(); });

        for(const auto& s : specs) {
            okvis::cameras::NCameraSystem::CameraType camType;
            camType.isColour = false;
            camType.depthType.isDepthCamera = false;
            camType.isUsed = true;

            if(s.model == CameraModel::Fisheye) {
                std::array<double, 4> dc{};
                for(size_t i = 0; i < std::min<size_t>(s.dist.size(), 4); ++i) dc[i] = double(s.dist[i]);
                auto cam = std::make_shared<okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion>>(
                    s.w, s.h, s.fx, s.fy, s.cx, s.cy, okvis::cameras::EquidistantDistortion(dc[0], dc[1], dc[2], dc[3]));
                cam->initialiseUndistortMaps();
                cam->initialiseCameraAwarenessMaps();
                d.params.nCameraSystem.addCamera(
                    s.T_SC_ptr, std::static_pointer_cast<const okvis::cameras::CameraBase>(cam), okvis::cameras::NCameraSystem::Equidistant, true, camType);
            } else if(allEqFit) {
                const auto& [k, errPx, fovDeg] = *s.eqFit;
                LOG(INFO) << "OkvisSLAM: " << toString(s.camID) << " rational distortion refitted as equidistant within " << fovDeg << " deg (max error "
                          << errPx << " px)";
                auto cam = std::make_shared<okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion>>(
                    s.w, s.h, s.fx, s.fy, s.cx, s.cy, okvis::cameras::EquidistantDistortion(k[0], k[1], k[2], k[3]));
                cam->initialiseUndistortMaps();
                cam->initialiseCameraAwarenessMaps();
                d.params.nCameraSystem.addCamera(
                    s.T_SC_ptr, std::static_pointer_cast<const okvis::cameras::CameraBase>(cam), okvis::cameras::NCameraSystem::Equidistant, true, camType);
            } else if(allRt4Fit) {
                const auto& [k, rmsPx, maxPx] = *s.rt4Fit;
                LOG(INFO) << "OkvisSLAM: " << toString(s.camID) << " rational distortion refitted as radialtangential (rms " << rmsPx << " px, max " << maxPx
                          << " px)";
                auto cam = std::make_shared<okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion>>(
                    s.w, s.h, s.fx, s.fy, s.cx, s.cy, okvis::cameras::RadialTangentialDistortion(k[0], k[1], k[2], k[3]));
                cam->initialiseUndistortMaps();
                cam->initialiseCameraAwarenessMaps();
                d.params.nCameraSystem.addCamera(s.T_SC_ptr,
                                                 std::static_pointer_cast<const okvis::cameras::CameraBase>(cam),
                                                 okvis::cameras::NCameraSystem::RadialTangential,
                                                 true,
                                                 camType);
            } else {
                std::array<double, 8> dc{};
                for(size_t i = 0; i < std::min<size_t>(s.dist.size(), 8); ++i) dc[i] = double(s.dist[i]);
                auto cam = std::make_shared<okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion8>>(
                    s.w, s.h, s.fx, s.fy, s.cx, s.cy, okvis::cameras::RadialTangentialDistortion8(dc[0], dc[1], dc[2], dc[3], dc[4], dc[5], dc[6], dc[7]));
                cam->initialiseUndistortMaps();
                cam->initialiseCameraAwarenessMaps();
                d.params.nCameraSystem.addCamera(s.T_SC_ptr,
                                                 std::static_pointer_cast<const okvis::cameras::CameraBase>(cam),
                                                 okvis::cameras::NCameraSystem::RadialTangential8,
                                                 true,
                                                 camType);
            }
        }

        d.params.camera.timestamp_tolerance = 0.005;
        d.params.camera.sync_cameras = {0, 1};
        d.params.camera.image_delay = 0.0;
        d.params.camera.online_calibration.do_extrinsics = false;
        d.params.camera.online_calibration.do_extrinsics_final_ba = false;
        d.params.camera.online_calibration.sigma_r = 0.01;
        d.params.camera.online_calibration.sigma_alpha = 0.1;
        d.params.camera.online_calibration.sigma_r_final_ba = 0.03;
        d.params.camera.online_calibration.sigma_alpha_final_ba = 0.3;

        d.params.imu.use = true;
        d.params.imu.T_BS = okvis::kinematics::Transformation::Identity();
        d.params.imu.a_max = 156.9;
        d.params.imu.g_max = 35.0;
        d.params.imu.sigma_g_c = 2.0e-3;
        d.params.imu.sigma_a_c = 2.0e-2;
        d.params.imu.sigma_bg = 0.03;
        d.params.imu.sigma_ba = 0.3;
        d.params.imu.sigma_gw_c = 2.0e-4;
        d.params.imu.sigma_aw_c = 2.0e-2;
        d.params.imu.g = 9.81007;
        d.params.imu.g0 = Eigen::Vector3d::Zero();
        d.params.imu.a0 = Eigen::Vector3d::Zero();

        d.params.frontend.detection_threshold = 36.0;
        d.params.frontend.absolute_threshold = 20.0;
        d.params.frontend.matching_threshold = 60.0;
        d.params.frontend.octaves = 0;
#ifdef __aarch64__
        d.params.frontend.max_num_keypoints = 200;
        d.params.frontend.num_matching_threads = 1;
#else
        d.params.frontend.max_num_keypoints = 600;
        d.params.frontend.num_matching_threads = 4;
#endif
        d.params.frontend.keyframe_overlap = 0.60;
        d.params.frontend.use_cnn = false;
        d.params.frontend.parallelise_detection = true;

        d.params.estimator.num_keyframes = 5;
        d.params.estimator.num_loop_closure_frames = 3;
        d.params.estimator.num_imu_frames = 3;
        d.params.estimator.do_loop_closures = true;
        d.params.estimator.do_final_ba = false;
        d.params.estimator.enforce_realtime = true;
        d.params.estimator.realtime_min_iterations = 2;
        d.params.estimator.realtime_max_iterations = 8;
        d.params.estimator.realtime_time_limit = 0.030;
#ifdef __aarch64__
        d.params.estimator.realtime_num_threads = 1;
        d.params.estimator.full_graph_num_threads = 1;
#else
        d.params.estimator.realtime_num_threads = 3;
        d.params.estimator.full_graph_num_threads = 2;
#endif
        d.params.estimator.full_graph_iterations = 15;
        d.params.estimator.p_dbow = 0.4;
        d.params.estimator.drift_percentage_heuristic = 2.0;

        d.params.output.display_matches = false;
        d.params.output.display_overhead = false;
    }

    d.params.frontend.use_cnn = false;
    d.params.output.display_matches = false;
    d.params.output.display_overhead = false;

    if(properties.doLoopClosures.has_value()) d.params.estimator.do_loop_closures = *properties.doLoopClosures;
    if(properties.doFinalBa.has_value()) d.params.estimator.do_final_ba = *properties.doFinalBa;
    if(properties.enforceRealtime.has_value()) d.params.estimator.enforce_realtime = *properties.enforceRealtime;
    if(properties.onlineExtrinsics.has_value()) d.params.camera.online_calibration.do_extrinsics = *properties.onlineExtrinsics;
    if(properties.numThreads > 0) {
        d.params.estimator.realtime_num_threads = properties.numThreads;
        d.params.estimator.full_graph_num_threads = std::max(1, properties.numThreads / 2);
        d.params.frontend.num_matching_threads = properties.numThreads;
    }
    if(properties.maxKeypoints > 0) d.params.frontend.max_num_keypoints = properties.maxKeypoints;
    if(properties.detectionThreshold > 0.0) d.params.frontend.detection_threshold = properties.detectionThreshold;
    if(properties.absoluteThreshold > 0.0) d.params.frontend.absolute_threshold = properties.absoluteThreshold;
    if(properties.numKeyframes > 0) d.params.estimator.num_keyframes = properties.numKeyframes;

    const Eigen::Isometry3d T_SC0 = fromOkvisTransform(*d.params.nCameraSystem.T_SC(0));
    d.T_i_body = T_SC0 * opticalToFlu().inverse();
    {
        std::lock_guard<std::mutex> lck(d.propMtx);
        d.imuOdometry.setGravity(d.params.imu.g);
    }

#if defined(__linux__) && defined(__aarch64__)
    BigCoreAffinity bigCores;
#endif
    d.estimator = std::make_unique<okvis::ThreadedSlam>(d.params, d.vocabularyDir);
    d.estimator->setBlocking(properties.blocking);

    d.estimator->setOptimisedGraphCallback([this](const okvis::State& state,
                                                  const okvis::TrackingState& trackingState,
                                                  std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>>,
                                                  std::shared_ptr<const okvis::MapPointVector> landmarks) {
        auto& impl = *pimpl;
        if(impl.stopping) return;
        const int64_t tNs = static_cast<int64_t>(state.timestamp.toNSec());
        const auto frame = impl.takeFrame(tNs);

        const Eigen::Isometry3d T_WS = fromOkvisTransform(state.T_WS);
        Odometry::TrackingStatus status = Odometry::TrackingStatus::OK;
        switch(trackingState.trackingQuality) {
            case okvis::TrackingQuality::Good:
                status = Odometry::TrackingStatus::OK;
                break;
            case okvis::TrackingQuality::Marginal:
                status = Odometry::TrackingStatus::DEGRADED;
                break;
            case okvis::TrackingQuality::Lost:
                status = Odometry::TrackingStatus::LOST;
                break;
        }
        Eigen::Isometry3d poseToSend = T_WS;
        Eigen::Vector3d velToSend = state.v_W;
        Eigen::Vector3d omegaToSend = state.omega_S;
        const bool nonFinite = !T_WS.matrix().allFinite() || !state.v_W.allFinite() || !state.omega_S.allFinite();
        if(nonFinite) {
            status = Odometry::TrackingStatus::LOST;
        }
        {
            std::lock_guard<std::mutex> lck(impl.propMtx);
            impl.frameStatus = status;
            if(status == Odometry::TrackingStatus::LOST) {
                if(impl.haveLastGoodPose) {
                    poseToSend = impl.lastGoodPose;
                } else if(nonFinite) {
                    poseToSend = Eigen::Isometry3d::Identity();
                }
                velToSend.setZero();
                omegaToSend.setZero();
                impl.imuOdometry.restart(tNs, poseToSend, velToSend, state.b_g, state.b_a, true);
            } else {
                impl.lastGoodPose = T_WS;
                impl.haveLastGoodPose = true;
                impl.imuOdometry.restart(tNs, T_WS, state.v_W, state.b_g, state.b_a, false);
            }
        }
        const auto captureTimeNs = static_cast<int64_t>((state.timestamp + okvis::Duration(impl.params.camera.image_delay)).toNSec());
        auto out = impl.makeOdometry(poseToSend, velToSend, omegaToSend, captureTimeNs, captureTimeNs + impl.deviceMinusHostNs.load(), status);
        if(frame) {
            out->setTimestampDevice(frame->getTimestampDevice(CameraExposureOffset::MIDDLE));
            out->setSequenceNum(frame->getSequenceNum());
        }

        std::shared_ptr<PointCloudData> pcl;
        if(properties.publishMapPoints && landmarks && !landmarks->empty()) {
            std::vector<Point3f> pts;
            pts.reserve(landmarks->size());
            for(const auto& lm : *landmarks) {
                if(std::abs(lm.point[3]) < 1e-6) continue;
                const Eigen::Vector3d pW = lm.point.head<3>() / lm.point[3];
                const Eigen::Vector3d pMap = impl.localTransform * pW;
                if(!pMap.allFinite()) continue;
                pts.emplace_back(static_cast<float>(pMap.x()), static_cast<float>(pMap.y()), static_cast<float>(pMap.z()));
            }
            if(!pts.empty()) {
                pcl = std::make_shared<PointCloudData>();
                pcl->setPoints(pts);
                pcl->setTimestamp(out->getTimestamp());
                pcl->setTimestampDevice(out->getTimestampDevice());
                pcl->setSequenceNum(out->getSequenceNum());
            }
        }

        {
            std::lock_guard<std::mutex> lck(impl.publishMtx);
            if(impl.stopping) return;
            if(impl.publishQueue.size() >= OkvisSLAM::Impl::MAX_PUBLISH_QUEUE) {
                impl.publishQueue.pop_front();
            }
            impl.publishQueue.push_back(OkvisSLAM::Impl::PublishedResult{std::move(out), frame, std::move(pcl)});
        }
        impl.publishCv.notify_one();
    });

    d.ready.store(true, std::memory_order_release);
    d.publishCv.notify_all();
}

void OkvisSLAM::stereoCB(std::shared_ptr<ADatatype> in) {
    auto group = std::dynamic_pointer_cast<MessageGroup>(in);
    if(!group) return;
    auto& d = *pimpl;
    if(d.stopping) return;

    if(!d.ready.load(std::memory_order_acquire)) {
        if(!d.imuStarted) return;
        std::lock_guard<std::mutex> lock(d.initializationMtx);
        if(d.stopping) return;
        std::vector<std::shared_ptr<ImgFrame>> imgFrames;
        if(auto l = group->get<ImgFrame>(leftInputName)) imgFrames.push_back(l);
        if(auto r = group->get<ImgFrame>(rightInputName)) imgFrames.push_back(r);
        if(imgFrames.size() < 2) {
            imgFrames.clear();
            for(auto& msg : *group) {
                if(auto f = std::dynamic_pointer_cast<ImgFrame>(msg.second)) imgFrames.push_back(f);
            }
        }
        if(imgFrames.size() < 2) return;
        if(!d.ready) initialize(imgFrames);
    }
    if(d.stopping) return;

    auto leftFrame = group->get<ImgFrame>(leftInputName);
    auto rightFrame = group->get<ImgFrame>(rightInputName);
    if(!leftFrame || !rightFrame) {
        std::vector<std::shared_ptr<ImgFrame>> imgs;
        for(auto& msg : *group) {
            if(auto f = std::dynamic_pointer_cast<ImgFrame>(msg.second)) imgs.push_back(f);
        }
        if(imgs.size() < 2) return;
        leftFrame = imgs[0];
        rightFrame = imgs[1];
    }

    const int64_t tNs = toNs(leftFrame->getTimestamp(CameraExposureOffset::MIDDLE));
    if(tNs <= 0 || tNs <= d.lastFrameTsNs) return;
    d.lastFrameTsNs = tNs;

    okvis::Time stamp;
    stamp.fromNSec(static_cast<uint64_t>(tNs));
    {
        std::lock_guard<std::mutex> lck(d.framesMtx);
        const auto corrected = stamp - okvis::Duration(d.params.camera.image_delay);
        d.frames[static_cast<int64_t>(corrected.toNSec())] = leftFrame;
        if(d.frames.size() > MAX_FRAMES_IN_FLIGHT) d.frames.erase(d.frames.begin());
    }

    std::map<size_t, cv::Mat> images;
    images[0] = toGray8(leftFrame);
    images[1] = toGray8(rightFrame);
    d.estimator->addImages(stamp, images);
}

void OkvisSLAM::imuCB(std::shared_ptr<ADatatype> imuData) {
    auto imuPackets = std::dynamic_pointer_cast<IMUData>(imuData);
    if(!imuPackets) return;
    auto& d = *pimpl;
    if(d.stopping) return;

    if(!d.imuCalibLoaded) {
        d.imuCalibLoaded = true;
        if(properties.useImuCalibration && properties.configPath.empty()) {
            CalibrationHandler ch = getParentPipeline().getCalibrationData();
            d.imuResampler.setCalibration(ch.getEepromData());
        }
        d.imuResampler.setTimeOffset(properties.imuTimeOffsetNs);
    }

    if(!imuPackets->packets.empty()) {
        const auto& g = imuPackets->packets.back().gyroscope;
        d.deviceMinusHostNs = toNs(g.tsDevice.get()) - toNs(g.timestamp.get());
    }
    d.imuStarted = true;

    for(const auto& s : d.imuResampler.add(*imuPackets)) {
        if(s.tNs <= 0 || s.tNs <= d.lastImuTsNs) continue;
        const int64_t midTsNs = (d.prevResampledTsNs > 0 && (s.tNs - d.prevResampledTsNs) <= 50'000'000) ? (d.prevResampledTsNs + s.tNs) / 2 : s.tNs;
        d.prevResampledTsNs = s.tNs;
        d.lastImuTsNs = s.tNs;
        if(!d.ready.load(std::memory_order_acquire)) continue;
        okvis::Time stamp;
        stamp.fromNSec(static_cast<uint64_t>(midTsNs));
        d.estimator->addImuMeasurement(stamp, s.accel, s.gyro);

        std::shared_ptr<Odometry> odomOut;
        {
            std::lock_guard<std::mutex> lck(d.propMtx);
            if(d.imuOdometry.add(okvis_slam::ImuSample{midTsNs, s.accel, s.gyro})) {
                const bool stale = d.imuOdometry.stale();
                const auto status = stale ? Odometry::TrackingStatus::LOST : d.frameStatus;
                const bool lost = status == Odometry::TrackingStatus::LOST;
                odomOut = d.makeOdometry(d.imuOdometry.pose(),
                                         lost ? Eigen::Vector3d::Zero() : d.imuOdometry.velocity(),
                                         lost ? Eigen::Vector3d::Zero() : d.imuOdometry.angularVelocity(),
                                         midTsNs,
                                         midTsNs + d.deviceMinusHostNs.load(),
                                         status);
            }
        }
        if(odomOut && !d.stopping) d.imuPublishQueue.push(std::move(odomOut));
    }
}

void OkvisSLAM::run() {
    auto& d = *pimpl;
#if defined(__linux__) && defined(__aarch64__)
    BigCoreAffinity bigCores;
#endif
    auto drainPublishQueue = [&]() {
        std::deque<OkvisSLAM::Impl::PublishedResult> local;
        {
            std::lock_guard<std::mutex> lck(d.publishMtx);
            local.swap(d.publishQueue);
        }
        for(auto& item : local) {
            if(d.stopping) break;
            try {
                if(item.odom) transform.send(item.odom);
                if(item.frame) passthrough.send(item.frame);
                if(item.mapPoints) mapPoints.send(item.mapPoints);
            } catch(const MessageQueue::QueueException&) {
                break;
            }
        }
    };

    JoiningThread imuPublisher([this, &d] {
        ThreadedNode::Impl::current() = this;
        std::shared_ptr<Odometry> odom;
        try {
            while(d.imuPublishQueue.waitAndPop(odom)) {
                imuOdom.trySend(odom);
            }
        } catch(const MessageQueue::QueueException&) {
        } catch(const std::exception& e) {
            ThreadedNode::pimpl->logger->error("OkvisSLAM: IMU odometry subscriber failed: {}", e.what());
            stopPipeline();
        } catch(...) {
            ThreadedNode::pimpl->logger->error("OkvisSLAM: IMU odometry subscriber failed");
            stopPipeline();
        }
    });
    try {
        while(mainLoop() && !d.stopping) {
            if(!d.ready.load(std::memory_order_acquire)) {
                std::unique_lock<std::mutex> lck(d.publishMtx);
                d.publishCv.wait_for(
                    lck, std::chrono::milliseconds(5), [&]() { return d.ready.load(std::memory_order_acquire) || d.stopping.load() || !mainLoop(); });
                continue;
            }
            const bool processed = d.estimator->processFrame();
            drainPublishQueue();
            if(!processed) {
                std::unique_lock<std::mutex> lck(d.publishMtx);
                d.publishCv.wait_for(lck, std::chrono::milliseconds(1), [&]() { return !d.publishQueue.empty() || d.stopping.load() || !mainLoop(); });
            }
        }
    } catch(...) {
        d.imuPublishQueue.destruct();
        throw;
    }
    d.imuPublishQueue.destruct();
    d.stopping = true;
    okvis::ThreadedSlam* estimator;
    {
        std::lock_guard<std::mutex> lock(d.initializationMtx);
        estimator = d.estimator.get();
    }
    if(estimator) {
        estimator->stopThreading();
        if(d.params.estimator.do_final_ba && d.haveLastGoodPose) {
            estimator->doFinalBa();
        }
    }
}

void OkvisSLAM::stop() {
    auto& d = *pimpl;
    d.stopping = true;
    d.imuPublishQueue.destruct();
    {
        std::lock_guard<std::mutex> lck(d.publishMtx);
        d.publishQueue.clear();
    }
    d.publishCv.notify_all();
    ThreadedNode::stop();
}

}  // namespace node
}  // namespace dai
