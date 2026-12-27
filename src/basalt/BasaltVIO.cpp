#include "depthai/basalt/BasaltVIO.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    #include <pthread.h>
#endif

#include "../utility/PimplImpl.hpp"
#include "ImuPropagation.hpp"
#include "basalt/calibration/calibration.hpp"
#include "basalt/serialization/headers_serialization.h"
#include "basalt/spline/se3_spline.h"
#include "basalt/utils/common_types.h"
#include "basalt/utils/vio_config.h"
#include "basalt/vi_estimator/vio_estimator.h"
#include "cereal/archives/json.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/pipeline/datatype/TransformData.hpp"
#include "depthai/utility/JoiningThread.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "tbb/concurrent_queue.h"
#include "utility/ImuResampler.hpp"
namespace dai {

namespace node {

class BasaltVIO::Impl {
   public:
    using SE3 = basalt::PoseState<double>::SE3;
    Impl() {
        flowOut->set_capacity(10);  // as Basalt's own queues: back-pressure the optical flow when the estimator lags
    }
    std::shared_ptr<tbb::concurrent_bounded_queue<basalt::OpticalFlowInput::Ptr>> imageDataQueue;
    std::shared_ptr<tbb::concurrent_bounded_queue<basalt::ImuData<double>::Ptr>> imuDataQueue;
    // Set (release) by initialize() on the stereo thread once the estimator and its queues exist; the IMU thread and
    // stop() read the queues only after an acquire of it.
    std::atomic<bool> estimatorReady{false};
    // Created up front so run() blocks on it instead of spinning until initialize().
    std::shared_ptr<tbb::concurrent_bounded_queue<basalt::PoseVelBiasState<double>::Ptr>> outStateQueue =
        std::make_shared<tbb::concurrent_bounded_queue<basalt::PoseVelBiasState<double>::Ptr>>();
    std::shared_ptr<basalt::Calibration<double>> calib;

    basalt::OpticalFlowBase::Ptr optFlowPtr;
    basalt::VioEstimatorBase::Ptr vio;
    basalt::VioConfig vioConfig;

    std::vector<int64_t> vioTNSec;
    std::shared_ptr<basalt::PoseState<double>::SE3> localTransform;
    std::atomic<bool> imuStarted{false};

    utility::ImuResampler imuResampler;
    bool imuCalibLoaded = false;
    std::atomic<int64_t> firstImuTNs{0}, lastImuTNs{0}, numImu{0};  // read by initialize() for the measured rate

    // Per frame, until its pose is out: the left image (passthrough) and the keypoints the optical flow tracked.
    struct Frame {
        std::shared_ptr<ImgFrame> left;
        size_t keypoints = 0;
    };
    std::mutex framesMtx;
    std::map<int64_t, Frame> frames;
    std::shared_ptr<tbb::concurrent_bounded_queue<basalt::OpticalFlowResult::Ptr>> flowOut =
        std::make_shared<tbb::concurrent_bounded_queue<basalt::OpticalFlowResult::Ptr>>();
    JoiningThread flowForwarder;  // counts keypoints between the optical flow and the estimator

    // Tracking health: published pose = anchor * T_w_i (Basalt world); the anchor is re-chosen after each reset.
    SE3 anchor, lastGood;
    bool resetPending = false;
    bool restartPending = false;  // accel bias restart (keeps motion): poses stay published, no re-anchor
    int64_t lastRestartNs = std::numeric_limits<int64_t>::min() / 2;

    // IMU-rate output, guarded by propMtx: created in initialize(), restarted from every published frame state.
    std::mutex propMtx;
    std::unique_ptr<basalt_vio::ImuOdometry> imuOdometry;
    Odometry::TrackingStatus frameStatus = Odometry::TrackingStatus::OK;
    std::atomic<int64_t> deviceMinusHostNs{0};  // clock offset of the latest IMU report (IMU thread), for device stamps in run()

    std::shared_ptr<Odometry> odometry(
        const SE3& T_w_i, const Eigen::Vector3d& vel_w_i, const Eigen::Vector3d& gyro_i, int64_t tNs, int64_t tDeviceNs, Odometry::TrackingStatus status) const;
    std::shared_ptr<Odometry> propagateTo(const basalt::ImuData<double>& raw);

    Frame takeFrame(int64_t tNs) {
        std::lock_guard<std::mutex> lck(framesMtx);
        Frame f;
        auto it = frames.find(tNs);
        if(it != frames.end()) f = it->second;
        frames.erase(frames.begin(), frames.upper_bound(tNs));
        return f;
    }
};

namespace {
int64_t toNs(std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration> t) {
    return std::chrono::time_point_cast<std::chrono::nanoseconds>(t).time_since_epoch().count();
}

constexpr size_t MIN_KEYPOINTS = 15;                // fewer tracked in the left image: DEGRADED
constexpr double MAX_SPEED = 10.0;                  // m/s; faster: diverged
constexpr double MAX_ACCEL_BIAS = 0.5;              // m/s^2; larger: restart from the current motion (indoor runs peak at 0.3)
constexpr double MAX_GYRO_BIAS = 0.2;               // rad/s
constexpr int64_t RESTART_LOOP_NS = 2'000'000'000;  // accel bias high again this soon after a restart: diverged
constexpr size_t MAX_FRAMES_IN_FLIGHT = 100;        // bound if the estimator stops producing poses
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
constexpr int DEFAULT_DETECTION_RETRY_FRAMES = 8;  // fits 60 FPS in about one RVC4 core
#else
constexpr int DEFAULT_DETECTION_RETRY_FRAMES = 1;
#endif

// Basalt's camera pose is RDF; the API outputs FLU.
const basalt::PoseState<double>::SE3 OPTICAL_TO_FLU(Eigen::Quaterniond(Eigen::Matrix3d((Eigen::Matrix3d() << 0, 0, 1, -1, 0, 0, 0, -1, 0).finished())),
                                                    Eigen::Vector3d::Zero());

bool diverged(const basalt::PoseVelBiasState<double>& s) {
    return !s.T_w_i.matrix().allFinite() || !s.vel_w_i.allFinite() || s.vel_w_i.norm() > MAX_SPEED || !s.bias_accel.allFinite()
           || !(s.bias_gyro.norm() <= MAX_GYRO_BIAS);
}

std::string toJson(basalt::VioConfig& config) {
    std::ostringstream os;
    config.save(os);
    return os.str();
}

basalt::VioConfig fromJson(const std::string& json) {
    basalt::VioConfig config;
    std::istringstream is(json);
    config.load(is);
    return config;
}

#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
class BigCoreAffinity {  // Basalt's threads inherit it: on the A510s the optical flow can't keep 60 FPS
    cpu_set_t callerSet;

   public:
    BigCoreAffinity() {
        pthread_getaffinity_np(pthread_self(), sizeof(callerSet), &callerSet);
        cpu_set_t big;
        CPU_ZERO(&big);
        for(int cpu = 3; cpu <= 5; cpu++) CPU_SET(cpu, &big);
        pthread_setaffinity_np(pthread_self(), sizeof(big), &big);
    }
    ~BigCoreAffinity() {
        pthread_setaffinity_np(pthread_self(), sizeof(callerSet), &callerSet);
    }
};
#endif

// Rows of a 4x4 (or 3x4) rigid transform: Transform::matrix or the CalibrationHandler's vector<vector<float>>.
template <typename Matrix>
basalt::PoseState<double>::SE3 toSE3(const Matrix& m) {
    Eigen::Matrix3d R;
    for(int r = 0; r < 3; r++)
        for(int c = 0; c < 3; c++) R(r, c) = m[r][c];
    return {Eigen::Quaterniond(R).normalized(), Eigen::Vector3d(m[0][3], m[1][3], m[2][3])};
}

std::array<std::array<float, 3>, 3> toMatrix3(const std::vector<std::vector<float>>& m) {
    std::array<std::array<float, 3>, 3> out{};
    for(int r = 0; r < 3; r++)
        for(int c = 0; c < 3; c++) out[r][c] = m[r][c];
    return out;
}

// Yaw + translation (Basalt world is gravity-aligned, z up) that maps pose `now` onto `target`: roll and pitch stay
// observable from gravity, so only the unobservable part is re-anchored.
basalt::PoseState<double>::SE3 reanchor(const basalt::PoseState<double>::SE3& target, const basalt::PoseState<double>::SE3& now) {
    const Eigen::Matrix3d d = target.so3().matrix() * now.so3().matrix().transpose();
    const auto yaw = Sophus::SO3d::rotZ(std::atan2(d(1, 0) - d(0, 1), d(0, 0) + d(1, 1)));
    return {yaw, target.translation() - yaw * now.translation()};
}
}  // namespace

BasaltVIO::BasaltVIO() = default;
BasaltVIO::BasaltVIO(std::unique_ptr<Properties> props) : DeviceNodeCRTP(std::move(props)) {  // firmware: no buildInternal
    addCallbacks();
}
BasaltVIO::~BasaltVIO() = default;

void BasaltVIO::addCallbacks() {
    inSync.addCallback(std::bind(&BasaltVIO::stereoCB, this, std::placeholders::_1));
    imu.addCallback(std::bind(&BasaltVIO::imuCB, this, std::placeholders::_1));
}

void BasaltVIO::buildInternal() {
    sync->out.link(inSync);
    addCallbacks();
    setDefaultVIOConfig();
}

void BasaltVIO::setLocalTransform(const std::shared_ptr<TransformData>& transform) {
    properties.localTransform = transform->transform;
}

std::shared_ptr<Odometry> BasaltVIO::Impl::odometry(
    const SE3& T_w_i, const Eigen::Vector3d& vel_w_i, const Eigen::Vector3d& gyro_i, int64_t tNs, int64_t tDeviceNs, Odometry::TrackingStatus status) const {
    const auto T_i_body = calib->T_i_c[0] * OPTICAL_TO_FLU.inverse();
    const auto pose = *localTransform * T_w_i * T_i_body;
    const Eigen::Vector3d vel = localTransform->so3() * vel_w_i;
    const Eigen::Vector3d gyro = T_i_body.so3().inverse() * gyro_i;
    auto out = std::make_shared<Odometry>(pose.translation().x(),
                                          pose.translation().y(),
                                          pose.translation().z(),
                                          pose.unit_quaternion().x(),
                                          pose.unit_quaternion().y(),
                                          pose.unit_quaternion().z(),
                                          pose.unit_quaternion().w(),
                                          Point3d(vel.x(), vel.y(), vel.z()));
    out->angularVelocity = Point3d(gyro.x(), gyro.y(), gyro.z());
    out->status = status;
    out->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(tNs)));
    out->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(tDeviceNs)));
    return out;
}

void BasaltVIO::run() {
    basalt::PoseVelBiasState<double>::Ptr data;
    auto& d = *pimpl;
    while(mainLoop()) {
        d.outStateQueue->pop(data);
        if(!data) continue;
        const auto frame = d.takeFrame(data->t_ns);

        const bool fresh = data->input_images && data->input_images->state_reset;  // first pose after a reset (ours or Basalt's own)
        const bool restarted = fresh && d.restartPending;
        if(fresh) d.resetPending = d.restartPending = false;
        const bool biasHigh = !(data->bias_accel.norm() <= MAX_ACCEL_BIAS);
        const bool restartLoop = biasHigh && !d.restartPending && data->t_ns - d.lastRestartNs < RESTART_LOOP_NS;  // restarts don't help
        if((diverged(*data) || restartLoop) && !d.resetPending) {
            ThreadedNode::pimpl->logger->warn("BasaltVIO diverged (speed {:.1f} m/s, accel bias {:.2f}, gyro bias {:.3f}); resetting",
                                              data->vel_w_i.norm(),
                                              data->bias_accel.norm(),
                                              data->bias_gyro.norm());
            d.vio->scheduleResetState();
            d.resetPending = true;
            d.restartPending = false;  // the full reset replaces a requested restart
        } else if(biasHigh && !d.resetPending && !d.restartPending) {
            // Weakly observed accel bias (e.g. walking outdoors with distant features) drifts: restart the estimator from
            // the current pose and velocity, so the output keeps moving instead of freezing and jumping
            ThreadedNode::pimpl->logger->info("BasaltVIO accel bias {:.2f} m/s^2; restarting from the current motion", data->bias_accel.norm());
            d.vio->scheduleResetState(true);
            d.restartPending = true;
            d.lastRestartNs = data->t_ns;
        }
        auto status = Odometry::TrackingStatus::LOST;  // until the reset takes effect, hold the last good pose
        Eigen::Vector3d vel = Eigen::Vector3d::Zero();
        if(!d.resetPending) {
            if(fresh && !restarted) d.anchor = reanchor(d.lastGood, data->T_w_i);
            d.lastGood = d.anchor * data->T_w_i;
            vel = d.anchor.so3() * data->vel_w_i;
            status = frame.left && frame.keypoints < MIN_KEYPOINTS ? Odometry::TrackingStatus::DEGRADED : Odometry::TrackingStatus::OK;
        }
        auto published = *data;
        published.input_images.reset();
        published.T_w_i = d.lastGood;
        published.vel_w_i = vel;
        Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
        {
            std::lock_guard<std::mutex> lck(d.propMtx);
            d.frameStatus = status;
            d.imuOdometry->restart(published, status == Odometry::TrackingStatus::LOST);
            if(status != Odometry::TrackingStatus::LOST) gyro = d.imuOdometry->angularVelocity();
        }
        auto out = d.odometry(published.T_w_i, published.vel_w_i, gyro, published.t_ns, published.t_ns + d.deviceMinusHostNs, status);
        if(frame.left) {
            out->setTimestampDevice(frame.left->getTimestampDevice(CameraExposureOffset::MIDDLE));
            out->setSequenceNum(frame.left->getSequenceNum());
        }
        transform.send(out);
        if(frame.left) passthrough.send(frame.left);
    }
}

std::shared_ptr<Odometry> BasaltVIO::Impl::propagateTo(const basalt::ImuData<double>& raw) {
    std::lock_guard<std::mutex> lck(propMtx);
    if(!imuOdometry || !imuOdometry->add(raw)) return nullptr;
    const bool stale = imuOdometry->stale();
    const auto status = stale ? Odometry::TrackingStatus::LOST : frameStatus;
    const bool lost = status == Odometry::TrackingStatus::LOST;
    const auto& x = imuOdometry->pose();
    return odometry(x.T_w_i,
                    lost ? Eigen::Vector3d::Zero() : x.vel_w_i,
                    lost ? Eigen::Vector3d::Zero() : imuOdometry->angularVelocity(),
                    raw.t_ns,
                    raw.t_ns + deviceMinusHostNs,
                    status);
}

void BasaltVIO::stereoCB(std::shared_ptr<ADatatype> in) {
    auto group = std::dynamic_pointer_cast<MessageGroup>(in);
    if(group == nullptr) return;
    if(!initialized) {
        if(!pimpl->imuStarted || initFailed) return;  // Wait for IMU; else Basalt's first frames have no IMU data
        std::vector<std::shared_ptr<ImgFrame>> imgFrames;
        for(auto& msg : *group) {
            imgFrames.emplace_back(std::dynamic_pointer_cast<ImgFrame>(msg.second));
        }

        // This runs on the sender's thread (the XLink reader with the default on-device Sync): an exception would
        // surface there as a communication error, so report it as this node's error and stop the pipeline.
        try {
            initialize(imgFrames);
        } catch(const std::exception& ex) {
            initFailed = true;
            ThreadedNode::pimpl->logger->error("BasaltVIO failed to start, stopping the pipeline: {}", ex.what());
            stopPipeline();
            return;
        }
    }
    int i = 0;
    std::shared_ptr<ImgFrame> left;
    basalt::OpticalFlowInput::Ptr data(new basalt::OpticalFlowInput(2));
    for(auto& msg : *group) {
        std::shared_ptr<ImgFrame> imgFrame = std::dynamic_pointer_cast<ImgFrame>(msg.second);
        if(i == 0) left = imgFrame;
        auto t = imgFrame->getTimestamp(CameraExposureOffset::MIDDLE);
        int64_t tNS = toNs(t);
        auto exposure = imgFrame->getExposureTime();

        double exposureMS = std::chrono::duration<double, std::milli>(exposure).count();
        data->img_data[i].img = std::make_shared<basalt::ManagedImage<uint16_t>>(imgFrame->getWidth(), imgFrame->getHeight());
        data->t_ns = tNS;
        data->img_data[i].exposure = exposureMS;
        const size_t w = imgFrame->getWidth(), h = imgFrame->getHeight();
        const size_t stride = imgFrame->getStride();
        const uint8_t* dataIN = imgFrame->getData().data();
        uint16_t* data_out = data->img_data[i].img->ptr;
        if(imgFrame->getType() == ImgFrame::Type::RAW16) {  // full 16-bit input, Basalt's native depth
            for(size_t y = 0; y < h; y++) std::memcpy(data_out + y * w, dataIN + y * stride, w * sizeof(uint16_t));
        } else {
            for(size_t y = 0; y < h; y++) {
                const uint8_t* row = dataIN + y * stride;
                for(size_t x = 0; x < w; x++) data_out[y * w + x] = uint16_t(row[x]) << 8;
            }
        }
        i++;
    }
    {
        std::lock_guard<std::mutex> lck(pimpl->framesMtx);
        auto& frames = pimpl->frames;
        frames[data->t_ns].left = left;
        if(frames.size() > MAX_FRAMES_IN_FLIGHT) frames.erase(frames.begin());
    }
    pimpl->imageDataQueue->push(data);
};

void BasaltVIO::imuCB(std::shared_ptr<ADatatype> imuData) {
    auto imuPackets = std::dynamic_pointer_cast<IMUData>(imuData);
    if(!imuPackets) {
        return;
    }
    auto& d = *pimpl;
    if(!d.imuCalibLoaded) {
        d.imuCalibLoaded = true;
        if(properties.useImuCalibration && properties.calibrationPath.empty()) d.imuResampler.setCalibration(readCalibration().getEepromData());
        d.imuResampler.setTimeOffset(properties.imuTimeOffsetNs);
    }
    if(!imuPackets->packets.empty()) {
        const auto& g = imuPackets->packets.back().gyroscope;
        d.deviceMinusHostNs = toNs(g.tsDevice.get()) - toNs(g.timestamp.get());
    }
    d.imuStarted = true;
    for(const auto& s : d.imuResampler.add(*imuPackets)) {
        if(d.numImu++ == 0) d.firstImuTNs = s.tNs;
        d.lastImuTNs = s.tNs;
        if(!d.estimatorReady.load(std::memory_order_acquire)) continue;
        auto data = std::make_shared<basalt::ImuData<double>>();
        data->t_ns = s.tNs;
        data->accel = s.accel;
        data->gyro = s.gyro;
        auto out = d.propagateTo(*data);  // before the push: Basalt calibrates the sample in place
        d.imuDataQueue->push(data);
        if(out) imuOdom.trySend(out);  // a slow reader must not stall the VIO's IMU input
    }
};

void BasaltVIO::stop() {
    ThreadedNode::stop();
    if(pimpl->estimatorReady.load(std::memory_order_acquire)) {
        pimpl->imageDataQueue->push(nullptr);
        pimpl->imuDataQueue->push(nullptr);
    }
    pimpl->outStateQueue->push(nullptr);  // wake run(), which may wait before the estimator exists
}

void BasaltVIO::setImuExtrinsics(const std::shared_ptr<TransformData>& imuExtr) {
    properties.imuExtrinsics = imuExtr->transform;
}

void BasaltVIO::setAccelBias(const std::vector<double>& accelBias) {
    if(accelBias.size() != 9) {
        throw std::invalid_argument("Accelerometer bias vector must have 9 elements.");
    }
    properties.accelBias = accelBias;
}

void BasaltVIO::setAccelNoiseStd(const std::vector<double>& accelNoiseStd) {
    if(accelNoiseStd.size() != 3) {
        throw std::invalid_argument("Accelerometer noise vector must have 3 elements.");
    }
    properties.accelNoiseStd = accelNoiseStd;
}

void BasaltVIO::setGyroNoiseStd(const std::vector<double>& gyroNoiseStd) {
    if(gyroNoiseStd.size() != 3) {
        throw std::invalid_argument("Gyroscope noise vector must have 3 elements.");
    }
    properties.gyroNoiseStd = gyroNoiseStd;
}

void BasaltVIO::setAccelBiasStd(const std::vector<double>& accelBiasStd) {
    if(accelBiasStd.size() != 3) {
        throw std::invalid_argument("Accelerometer bias random walk vector must have 3 elements.");
    }
    properties.accelBiasStd = accelBiasStd;
}

void BasaltVIO::setGyroBiasStd(const std::vector<double>& gyroBiasStd) {
    if(gyroBiasStd.size() != 3) {
        throw std::invalid_argument("Gyroscope bias random walk vector must have 3 elements.");
    }
    properties.gyroBiasStd = gyroBiasStd;
}

void BasaltVIO::setGyroBias(const std::vector<double>& gyroBias) {
    if(gyroBias.size() != 12) {
        throw std::invalid_argument("Gyroscope bias vector must have 12 elements.");
    }
    properties.gyroBias = gyroBias;
}

void BasaltVIO::initialize(std::vector<std::shared_ptr<ImgFrame>> frames) {
    using Scalar = double;
    const auto& props = properties;
    pimpl->calib = std::make_shared<basalt::Calibration<Scalar>>();
    pimpl->calib->imu_update_rate = props.imuUpdateRate;

    CalibrationHandler calibHandler;
    if(!props.calibrationPath.empty()) {
        std::ifstream is(props.calibrationPath);
        if(!is) throw std::runtime_error("Cannot open Basalt calibration " + props.calibrationPath);
        cereal::JSONInputArchive archive(is);
        archive(*pimpl->calib);
        frames.clear();  // cameras fully given by the file
    } else {
        calibHandler = readCalibration();
    }
    const int64_t n = pimpl->numImu, t0 = pimpl->firstImuTNs, t1 = pimpl->lastImuTNs;
    if(n > 50 && t1 > t0) pimpl->calib->imu_update_rate = double(n - 1) * 1e9 / double(t1 - t0);  // measured: e.g. 235 Hz on RVC4 for 200

    CameraBoardSocket firstCamera = CameraBoardSocket::AUTO;

    for(const auto& frame : frames) {
        Eigen::Vector2i resolution;
        resolution << frame->getWidth(), frame->getHeight();
        pimpl->calib->resolution.push_back(resolution);
        auto camID = static_cast<CameraBoardSocket>(frame->getInstanceNum());
        if(pimpl->calib->T_i_c.empty()) {  // first camera: IMU extrinsics (user, or device with spec or calibrated translation)
            basalt::Calibration<Scalar>::SE3 T_i_c;
            if(props.imuExtrinsics) {
                T_i_c = toSE3(props.imuExtrinsics->matrix);
            } else {
                T_i_c = toSE3(calibHandler.getCameraToImuExtrinsics(camID, props.useSpecTranslation, LengthUnit::METER));
            }
            pimpl->calib->T_i_c.push_back(T_i_c);
            firstCamera = camID;
        } else {  // other cameras: chain through the calibrated stereo extrinsics, never the board spec
            auto T_c0_ck = toSE3(calibHandler.getCameraExtrinsics(camID, firstCamera, false, LengthUnit::METER));
            pimpl->calib->T_i_c.push_back(pimpl->calib->T_i_c.front() * T_c0_ck);
        }
        // The frame's own transformation holds the intrinsics of this output (crop and scale included); a host-made
        // frame without one falls back to the calibration scaled to the frame size.
        const auto& transformation = frame->getTransformation();
        const bool fromFrame = transformation.isValid();
        auto intrinsics =
            fromFrame ? transformation.getIntrinsicMatrix() : toMatrix3(calibHandler.getCameraIntrinsics(camID, frame->getWidth(), frame->getHeight()));
        auto model = fromFrame ? transformation.getDistortionModel() : calibHandler.getDistortionModel(camID);
        auto distCoeffs = fromFrame ? transformation.getDistortionCoefficients() : calibHandler.getDistortionCoefficients(camID);
        distCoeffs.resize(std::max<size_t>(distCoeffs.size(), 8), 0.0f);  // an undistorted frame may carry no coefficients
        ThreadedNode::pimpl->logger->debug("BasaltVIO camera {} {}x{}: fx={} fy={} cx={} cy={} ({})",
                                           static_cast<int>(camID),
                                           frame->getWidth(),
                                           frame->getHeight(),
                                           intrinsics[0][0],
                                           intrinsics[1][1],
                                           intrinsics[0][2],
                                           intrinsics[1][2],
                                           fromFrame ? "frame transformation" : "calibration");
        basalt::GenericCamera<Scalar> camera;
        if(model == CameraModel::Perspective) {
            basalt::PinholeRadtan8Camera<Scalar>::VecN params;
            double fx = double(intrinsics[0][0]);
            double fy = double(intrinsics[1][1]);
            double cx = double(intrinsics[0][2]);
            double cy = double(intrinsics[1][2]);
            double k1 = double(distCoeffs[0]);
            double k2 = double(distCoeffs[1]);
            double p1 = double(distCoeffs[2]);
            double p2 = double(distCoeffs[3]);
            double k3 = double(distCoeffs[4]);
            double k4 = double(distCoeffs[5]);
            double k5 = double(distCoeffs[6]);
            double k6 = double(distCoeffs[7]);
            params << fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6;
            basalt::PinholeRadtan8Camera<Scalar> pinhole(params);
            camera.variant = pinhole;
        } else if(model == CameraModel::Fisheye) {
            double fx = double(intrinsics[0][0]);
            double fy = double(intrinsics[1][1]);
            double cx = double(intrinsics[0][2]);
            double cy = double(intrinsics[1][2]);
            double k1 = double(distCoeffs[0]);
            double k2 = double(distCoeffs[1]);
            double k3 = double(distCoeffs[2]);
            double k4 = double(distCoeffs[3]);
            basalt::KannalaBrandtCamera4<Scalar>::VecN params;
            params << fx, fy, cx, cy, k1, k2, k3, k4;
            basalt::KannalaBrandtCamera4<Scalar> kannala(params);
            camera.variant = kannala;
        } else {
            throw std::runtime_error("Unknown distortion model");
        }
        pimpl->calib->intrinsics.push_back(camera);
    }
    if(!props.accelBias.empty()) pimpl->calib->calib_accel_bias.getParam() = Eigen::Map<const Eigen::Matrix<Scalar, 9, 1>>(props.accelBias.data());
    if(!props.gyroBias.empty()) pimpl->calib->calib_gyro_bias.getParam() = Eigen::Map<const Eigen::Matrix<Scalar, 12, 1>>(props.gyroBias.data());
    // Gyro bias random walk measured by Allan deviation of 1 h static logs;
    // Basalt's default 1e-4 is ~30x too loose and turns small vision errors into yaw drift (TUM-VI corridor). Accel
    // bias walk and white noise keep Basalt's defaults: the measured accel value (2.6e-4) made ZUPT standstill worse.
    // shortcut: only BNO086 is measured (two RVC2, max axis 2.8e-6); BMI270 and LSM6DSV need 1 h static logs first
    std::string model = props.imuModel;
    if(model.empty() && props.calibrationPath.empty() && props.gyroBiasStd.empty()) model = readImuModel();
    if(model.rfind("BNO086", 0) == 0) pimpl->calib->gyro_bias_std.setConstant(3e-6);
    auto set3 = [](Eigen::Vector3d& dst, const std::vector<double>& v) {
        if(!v.empty()) dst = Eigen::Vector3d(v[0], v[1], v[2]);
    };
    set3(pimpl->calib->accel_noise_std, props.accelNoiseStd);
    set3(pimpl->calib->gyro_noise_std, props.gyroNoiseStd);
    set3(pimpl->calib->accel_bias_std, props.accelBiasStd);
    set3(pimpl->calib->gyro_bias_std, props.gyroBiasStd);
    pimpl->vioConfig = fromJson(props.config);
    if(pimpl->vioConfig.optical_flow_detection_retry_frames < 0) pimpl->vioConfig.optical_flow_detection_retry_frames = DEFAULT_DETECTION_RETRY_FRAMES;
    pimpl->vioConfig.num_threads = props.numThreads;
    // Basalt output in FLU world coordinates unless the user set another local transform.
    pimpl->localTransform = std::make_shared<basalt::PoseState<double>::SE3>(
        props.localTransform ? toSE3(props.localTransform->matrix) : basalt::PoseState<double>::SE3(Sophus::SO3d::rotZ(-M_PI / 2), Eigen::Vector3d::Zero()));
    {
        std::lock_guard<std::mutex> lck(pimpl->propMtx);
        pimpl->imuOdometry = std::make_unique<basalt_vio::ImuOdometry>(*pimpl->calib);
    }

#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    BigCoreAffinity bigCores;
#endif
    pimpl->optFlowPtr = basalt::OpticalFlowFactory::getOpticalFlow(pimpl->vioConfig, *pimpl->calib);
    pimpl->optFlowPtr->show_gui = false;
    pimpl->optFlowPtr->start();
    pimpl->imageDataQueue = pimpl->optFlowPtr->input_img_queue;
    pimpl->vio = basalt::VioEstimatorFactory::getVioEstimator(pimpl->vioConfig, *pimpl->calib, basalt::constants::g, true, true);
    pimpl->vio->initialize(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    pimpl->imuDataQueue = pimpl->vio->imu_data_queue;
    pimpl->optFlowPtr->output_queue = pimpl->flowOut;
    pimpl->flowForwarder = std::thread([&d = *pimpl] {
        basalt::OpticalFlowResult::Ptr r;
        do {
            d.flowOut->pop(r);
            if(r) {
                std::lock_guard<std::mutex> lck(d.framesMtx);
                auto it = d.frames.find(r->t_ns);
                if(it != d.frames.end()) it->second.keypoints = r->keypoints.at(0).size();
            }
            d.vio->vision_data_queue->push(r);
        } while(r);
    });
    pimpl->vio->out_state_queue = pimpl->outStateQueue;
    pimpl->vio->opt_flow_depth_guess_queue = pimpl->optFlowPtr->input_depth_queue;
    pimpl->vio->opt_flow_state_queue = pimpl->optFlowPtr->input_state_queue;
    pimpl->vio->opt_flow_lm_bundle_queue = pimpl->optFlowPtr->input_lm_bundle_queue;
    pimpl->estimatorReady.store(true, std::memory_order_release);
    initialized = true;
}
void BasaltVIO::setConfigPath(const std::string& path) {
    std::ifstream is(path);
    if(!is) throw std::runtime_error("Cannot open Basalt config " + path);
    auto c = fromJson(properties.config);
    c.load(is);
    properties.config = toJson(c);
}

void BasaltVIO::setImuTimeOffset(std::chrono::nanoseconds offset) {
    properties.imuTimeOffsetNs = offset.count();
}

void BasaltVIO::setRunOnHost(bool runOnHost) {
    properties.runOnHostMode = runOnHost ? 1 : 2;
}

bool BasaltVIO::runOnHost() const {
    return properties.runOnHostMode != 2;  // automatic = host until the device path's latency matches it
}

void BasaltVIO::buildStage1() {
    if(!properties.calibrationPath.empty() && !std::ifstream(properties.calibrationPath)) {
        throw std::runtime_error("BasaltVIO: cannot open the calibration " + properties.calibrationPath);
    }
    if(runOnHost()) return;
    const auto device = getDevice();
    if(!device || device->getPlatform() != Platform::RVC4 || !properties.calibrationPath.empty()) {
        const std::string platform = device ? platform2string(device->getPlatform()) : "no device";
        throw std::runtime_error("BasaltVIO: setRunOnHost(false) needs an RVC4 device and no setCalibrationPath (device: " + platform
                                 + "); use setRunOnHost(true)");
    }
}

CalibrationHandler BasaltVIO::readCalibration() {
    return getParentPipeline().getCalibrationData();
}

std::string BasaltVIO::readImuModel() {
    const auto device = getParentPipeline().getDefaultDevice();
    return device ? device->getConnectedIMU() : "";
}

void BasaltVIO::runSyncOnHost(bool runOnHost) {
    sync->setRunOnHost(runOnHost);
}
void BasaltVIO::setConfig(const BasaltVIO::VioConfig& config) {
    auto c = fromJson(properties.config);
    c.optical_flow_type = config.optical_flow_type;
    c.optical_flow_detection_grid_size = config.optical_flow_detection_grid_size;
    c.optical_flow_detection_num_points_cell = config.optical_flow_detection_num_points_cell;
    c.optical_flow_detection_min_threshold = config.optical_flow_detection_min_threshold;
    c.optical_flow_detection_max_threshold = config.optical_flow_detection_max_threshold;
    c.optical_flow_detection_nonoverlap = config.optical_flow_detection_nonoverlap;
    c.optical_flow_max_recovered_dist2 = config.optical_flow_max_recovered_dist2;
    c.optical_flow_pattern = config.optical_flow_pattern;
    c.optical_flow_max_iterations = config.optical_flow_max_iterations;
    c.optical_flow_epipolar_error = config.optical_flow_epipolar_error;
    c.optical_flow_levels = config.optical_flow_levels;
    c.optical_flow_skip_frames = config.optical_flow_skip_frames;
    c.optical_flow_matching_guess_type = static_cast<basalt::MatchingGuessType>(config.optical_flow_matching_guess_type);
    c.optical_flow_matching_default_depth = config.optical_flow_matching_default_depth;
    c.optical_flow_image_safe_radius = config.optical_flow_image_safe_radius;
    c.optical_flow_recall_enable = config.optical_flow_recall_enable;
    c.optical_flow_recall_all_cams = config.optical_flow_recall_all_cams;
    c.optical_flow_recall_num_points_cell = config.optical_flow_recall_num_points_cell;
    c.optical_flow_recall_over_tracking = config.optical_flow_recall_over_tracking;
    c.optical_flow_recall_update_patch_viewpoint = config.optical_flow_recall_update_patch_viewpoint;
    c.optical_flow_recall_max_patch_dist = config.optical_flow_recall_max_patch_dist;
    c.optical_flow_recall_max_patch_norms = config.optical_flow_recall_max_patch_norms;
    c.vio_linearization_type = static_cast<basalt::LinearizationType>(config.vio_linearization_type);
    c.vio_sqrt_marg = config.vio_sqrt_marg;
    c.vio_max_states = config.vio_max_states;
    c.vio_max_kfs = config.vio_max_kfs;
    c.vio_min_frames_after_kf = config.vio_min_frames_after_kf;
    c.vio_new_kf_keypoints_thresh = config.vio_new_kf_keypoints_thresh;
    c.vio_debug = config.vio_debug;
    c.vio_extended_logging = config.vio_extended_logging;
    c.vio_obs_std_dev = config.vio_obs_std_dev;
    c.vio_obs_huber_thresh = config.vio_obs_huber_thresh;
    c.vio_min_triangulation_dist = config.vio_min_triangulation_dist;
    c.vio_max_iterations = config.vio_max_iterations;
    c.vio_enforce_realtime = config.vio_enforce_realtime;
    c.vio_use_lm = config.vio_use_lm;
    c.vio_lm_lambda_initial = config.vio_lm_lambda_initial;
    c.vio_lm_lambda_min = config.vio_lm_lambda_min;
    c.vio_lm_lambda_max = config.vio_lm_lambda_max;
    c.vio_scale_jacobian = config.vio_scale_jacobian;
    c.vio_init_pose_weight = config.vio_init_pose_weight;
    c.vio_init_ba_weight = config.vio_init_ba_weight;
    c.vio_init_bg_weight = config.vio_init_bg_weight;
    c.vio_marg_lost_landmarks = config.vio_marg_lost_landmarks;
    c.vio_fix_long_term_keyframes = config.vio_fix_long_term_keyframes;
    c.vio_kf_marg_feature_ratio = config.vio_kf_marg_feature_ratio;
    c.vio_kf_marg_criteria = static_cast<basalt::KeyframeMargCriteria>(config.vio_kf_marg_criteria);
    c.vio_zupt_enable = config.vio_zupt_enable;
    c.vio_zupt_window_s = config.vio_zupt_window_s;
    c.vio_zupt_noise_mult = config.vio_zupt_noise_mult;
    c.vio_zupt_max_flow_px = config.vio_zupt_max_flow_px;
    c.mapper_obs_std_dev = config.mapper_obs_std_dev;
    c.mapper_obs_huber_thresh = config.mapper_obs_huber_thresh;
    c.mapper_detection_num_points = config.mapper_detection_num_points;
    c.mapper_num_frames_to_match = config.mapper_num_frames_to_match;
    c.mapper_frames_to_match_threshold = config.mapper_frames_to_match_threshold;
    c.mapper_min_matches = config.mapper_min_matches;
    c.mapper_ransac_threshold = config.mapper_ransac_threshold;
    c.mapper_min_track_length = config.mapper_min_track_length;
    c.mapper_max_hamming_distance = config.mapper_max_hamming_distance;
    c.mapper_second_best_test_ratio = config.mapper_second_best_test_ratio;
    c.mapper_bow_num_bits = config.mapper_bow_num_bits;
    c.mapper_min_triangulation_dist = config.mapper_min_triangulation_dist;
    c.mapper_no_factor_weights = config.mapper_no_factor_weights;
    c.mapper_use_factors = config.mapper_use_factors;
    c.mapper_use_lm = config.mapper_use_lm;
    c.mapper_lm_lambda_min = config.mapper_lm_lambda_min;
    c.mapper_lm_lambda_max = config.mapper_lm_lambda_max;
    properties.config = toJson(c);
}
void BasaltVIO::setDefaultVIOConfig() {
    basalt::VioConfig c;
    c.optical_flow_type = "frame_to_frame";
    c.optical_flow_detection_grid_size = 40;
    c.optical_flow_detection_retry_frames = -1;  // platform default, resolved in initialize()
    c.optical_flow_detection_num_points_cell = 1;
    c.optical_flow_detection_min_threshold = 5;
    c.optical_flow_detection_max_threshold = 40;
    c.optical_flow_detection_nonoverlap = true;
    c.optical_flow_max_recovered_dist2 = 0.04;
    c.optical_flow_pattern = 51;
    c.optical_flow_max_iterations = 5;
    c.optical_flow_epipolar_error = 0.005;
    c.optical_flow_levels = 3;
    c.optical_flow_skip_frames = 1;
    c.optical_flow_matching_guess_type = basalt::MatchingGuessType::REPROJ_AVG_DEPTH;
    c.optical_flow_matching_default_depth = 2.0;
    c.optical_flow_image_safe_radius = 320.0;
    c.optical_flow_recall_enable = false;
    c.optical_flow_recall_all_cams = false;
    c.optical_flow_recall_num_points_cell = true;
    c.optical_flow_recall_over_tracking = false;
    c.optical_flow_recall_update_patch_viewpoint = false;
    c.optical_flow_recall_max_patch_dist = 3;
    c.optical_flow_recall_max_patch_norms = {1.74, 0.96, 0.99, 0.44};
    c.vio_linearization_type = basalt::LinearizationType::ABS_QR;
    c.vio_sqrt_marg = true;
    c.vio_max_states = 3;
    c.vio_max_kfs = 7;
    c.vio_min_frames_after_kf = 5;
    c.vio_new_kf_keypoints_thresh = 0.7;
    c.vio_debug = false;
    c.vio_extended_logging = false;
    c.vio_obs_std_dev = 0.5;
    c.vio_obs_huber_thresh = 1.0;
    c.vio_min_triangulation_dist = 0.05;
    c.vio_max_iterations = 7;
    c.vio_enforce_realtime = false;
    c.vio_use_lm = false;
    c.vio_lm_lambda_initial = 1e-7;
    c.vio_lm_lambda_min = 1e-6;
    c.vio_lm_lambda_max = 1e2;
    c.vio_scale_jacobian = false;
    c.vio_init_pose_weight = 1e8;
    c.vio_init_ba_weight = 1e1;
    c.vio_init_bg_weight = 1e2;
    c.vio_marg_lost_landmarks = true;
    c.vio_fix_long_term_keyframes = false;
    c.vio_kf_marg_feature_ratio = 0.1;
    c.vio_kf_marg_criteria = basalt::KeyframeMargCriteria::KF_MARG_DEFAULT;
    c.mapper_obs_std_dev = 0.25;
    c.mapper_obs_huber_thresh = 1.5;
    c.mapper_detection_num_points = 800;
    c.mapper_num_frames_to_match = 30;
    c.mapper_frames_to_match_threshold = 0.04;
    c.mapper_min_matches = 20;
    c.mapper_ransac_threshold = 5e-5;
    c.mapper_min_track_length = 5;
    c.mapper_max_hamming_distance = 70;
    c.mapper_second_best_test_ratio = 1.2;
    c.mapper_bow_num_bits = 16;
    c.mapper_min_triangulation_dist = 0.07;
    c.mapper_no_factor_weights = false;
    c.mapper_use_factors = true;
    c.mapper_use_lm = false;
    c.mapper_lm_lambda_min = 1e-32;
    c.mapper_lm_lambda_max = 1e3;
    c.vio_zupt_enable = true;
    properties.config = toJson(c);
}
}  // namespace node
}  // namespace dai

// The inherited DeviceNodeCRTP constructors build the pimpl in user code.
template class dai::Pimpl<dai::node::BasaltVIO::Impl>;
