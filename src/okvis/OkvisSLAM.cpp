#include "depthai/okvis/OkvisSLAM.hpp"

#include <glog/logging.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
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
#ifdef __aarch64__
    #include <pthread.h>
    #include <sched.h>
#endif

#include "../utility/PimplImpl.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ImuResampler.hpp"

namespace dai {
namespace node {

namespace {

int64_t toNs(std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration> t) {
    return std::chrono::time_point_cast<std::chrono::nanoseconds>(t).time_since_epoch().count();
}

constexpr size_t MAX_FRAMES_IN_FLIGHT = 128;

// Optical RDF -> FLU: x_flu = z_opt, y_flu = -x_opt, z_flu = -y_opt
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
    const int w = static_cast<int>(frame->getWidth());
    const int h = static_cast<int>(frame->getHeight());
    const size_t stride = frame->getStride();
    const uint8_t* src = frame->getData().data();
    cv::Mat img(h, w, CV_8UC1);
    if(frame->getType() == ImgFrame::Type::RAW16) {
        for(int y = 0; y < h; y++) {
            const auto* row = reinterpret_cast<const uint16_t*>(src + y * stride);
            uint8_t* dst = img.ptr<uint8_t>(y);
            for(int x = 0; x < w; x++) dst[x] = static_cast<uint8_t>(row[x] >> 8);
        }
    } else if(stride == static_cast<size_t>(w)) {
        std::memcpy(img.data, src, static_cast<size_t>(w) * static_cast<size_t>(h));
    } else {
        for(int y = 0; y < h; y++) {
            std::memcpy(img.ptr<uint8_t>(y), src + y * stride, static_cast<size_t>(w));
        }
    }
    return img;
}

std::string findVocabularyDir(const std::string& explicitDir) {
    std::vector<std::string> candidates;
    if(!explicitDir.empty()) candidates.push_back(explicitDir);
    if(const char* envDir = std::getenv("OKVIS_VOCABULARY_DIR")) {
        if(*envDir) candidates.emplace_back(envDir);
    }
    candidates.emplace_back(".");
    candidates.emplace_back("/app");
    candidates.emplace_back("/app/libs");
    candidates.emplace_back("/usr/local/share/okvis");
    for(const auto& dir : candidates) {
        std::ifstream f(dir + "/small_voc.yml.gz");
        if(f.good()) return dir;
    }
    throw std::runtime_error("OkvisSLAM: DBoW2 vocabulary 'small_voc.yml.gz' not found. Call setVocabularyDir() or set OKVIS_VOCABULARY_DIR.");
}

std::optional<std::tuple<std::array<double, 4>, double, double>> tryRefitRationalToEquidistant(
    const std::vector<float>& rawDist, int width, int height, double fx, double fy, double cx, double cy) {
    constexpr std::array<double, 7> FIT_LIMITS_DEG = {75.0, 72.5, 70.0, 67.5, 65.0, 62.5, 60.0};
    constexpr double FIT_MAX_ERROR_PX = 0.2;
    constexpr int NUM_SAMPLES = 3000;
    constexpr double PI = 3.14159265358979323846;

    std::array<double, 8> d{};
    for(size_t i = 0; i < std::min<size_t>(rawDist.size(), 8); ++i) d[i] = static_cast<double>(rawDist[i]);
    if(std::max(std::abs(d[2]), std::abs(d[3])) > 1e-3) return std::nullopt;
    for(size_t i = 8; i < rawDist.size(); ++i) {
        if(std::abs(static_cast<double>(rawDist[i])) > 1e-9) return std::nullopt;
    }

    const double k1 = d[0], k2 = d[1], k3 = d[4], k4 = d[5], k5 = d[6], k6 = d[7];
    double rCorner = 0.0;
    for(double u : {0.0, static_cast<double>(width)}) {
        for(double v : {0.0, static_cast<double>(height)}) {
            rCorner = std::max(rCorner, std::hypot((u - cx) / fx, (v - cy) / fy));
        }
    }
    const double fMax = std::max(fx, fy);

    for(double limitDeg : FIT_LIMITS_DEG) {
        const double limitRad = limitDeg * PI / 180.0;
        std::vector<double> thetas;
        std::vector<double> rds;
        thetas.reserve(NUM_SAMPLES);
        rds.reserve(NUM_SAMPLES);
        double prevRd = 0.0;
        for(int i = 0; i < NUM_SAMPLES; ++i) {
            const double th = 1e-3 + (limitRad - 1e-3) * static_cast<double>(i) / static_cast<double>(NUM_SAMPLES - 1);
            const double t = std::tan(th);
            const double r2 = t * t;
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double den = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
            if(den <= 0.0) break;
            const double rd = t * (1.0 + k1 * r2 + k2 * r4 + k3 * r6) / den;
            if(rd <= prevRd || rd > rCorner) break;
            prevRd = rd;
            thetas.push_back(th);
            rds.push_back(rd);
        }
        const Eigen::Index n = static_cast<Eigen::Index>(thetas.size());
        if(n < 100) continue;

        Eigen::MatrixXd A(n, 4);
        Eigen::VectorXd b(n);
        for(Eigen::Index i = 0; i < n; ++i) {
            const double th = thetas[static_cast<size_t>(i)];
            const double th2 = th * th;
            const double th3 = th2 * th;
            A(i, 0) = th3;
            A(i, 1) = th3 * th2;
            A(i, 2) = th3 * th2 * th2;
            A(i, 3) = th3 * th2 * th2 * th2;
            b(i) = rds[static_cast<size_t>(i)] - th;
        }
        const Eigen::Vector4d k = A.colPivHouseholderQr().solve(b);
        const double errPx = (A * k - b).cwiseAbs().maxCoeff() * fMax;
        if(errPx <= FIT_MAX_ERROR_PX) {
            const double fovDeg = thetas.back() * 180.0 / PI;
            return std::make_tuple(std::array<double, 4>{k(0), k(1), k(2), k(3)}, errPx, fovDeg);
        }
    }
    return std::nullopt;
}

void ensureGlogInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() {
        if(!google::IsGoogleLoggingInitialized()) {
            google::InitGoogleLogging("depthai_okvis");
        }
        FLAGS_minloglevel = 2;  // ERROR only; suppress noisy INFO/WARNING from OKVIS2
        FLAGS_logtostderr = 1;
    });
}

#ifdef __aarch64__
class BigCoreAffinity {
    cpu_set_t callerSet;
    bool active = false;

   public:
    BigCoreAffinity() {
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
        if(pthread_getaffinity_np(pthread_self(), sizeof(callerSet), &callerSet) == 0 && pthread_setaffinity_np(pthread_self(), sizeof(big), &big) == 0) {
            active = true;
        }
    }
    ~BigCoreAffinity() {
        if(active) pthread_setaffinity_np(pthread_self(), sizeof(callerSet), &callerSet);
    }
};
#endif

}  // namespace

namespace okvis_slam {

struct ImuSample {
    int64_t tNs = 0;
    Eigen::Vector3d accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
};

class OkvisImuOdometry {
   public:
    static constexpr int64_t MAX_AGE_NS = 1'000'000'000;
    static constexpr size_t MAX_SAMPLES = 2000;

    explicit OkvisImuOdometry(double gravity = 9.81007) : g(gravity) {}

    void setGravity(double gravity) {
        g = gravity;
    }

    void restart(int64_t tNs, const Eigen::Isometry3d& T_ws, const Eigen::Vector3d& v_w, const Eigen::Vector3d& b_g, const Eigen::Vector3d& b_a, bool hold) {
        while(!samples.empty() && samples.front().tNs <= tNs) samples.pop_front();
        stateTNs = frameTNs = tNs;
        pW = T_ws.translation();
        qWS = Eigen::Quaterniond(T_ws.linear()).normalized();
        vW = v_w;
        bg = b_g;
        ba = b_a;
        held = hold;
        if(!held) {
            for(const auto& s : samples) integrate(s);
        }
    }

    bool add(const ImuSample& s) {
        samples.push_back(s);
        if(samples.size() > MAX_SAMPLES) samples.pop_front();
        if(frameTNs < 0) return false;
        if(!held && !stale() && s.tNs > stateTNs) integrate(s);
        return true;
    }

    bool stale() const {
        return !samples.empty() && samples.back().tNs - frameTNs > MAX_AGE_NS;
    }

    Eigen::Isometry3d pose() const {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = qWS.toRotationMatrix();
        T.translation() = pW;
        return T;
    }

    Eigen::Vector3d velocity() const {
        return vW;
    }

    Eigen::Vector3d angularVelocity() const {
        return samples.empty() ? Eigen::Vector3d::Zero() : Eigen::Vector3d(samples.back().gyro - bg);
    }

   private:
    void integrate(const ImuSample& s) {
        const double dt = static_cast<double>(s.tNs - stateTNs) * 1e-9;
        stateTNs = s.tNs;
        if(dt <= 0.0 || dt > 0.2) return;
        const Eigen::Vector3d omega = s.gyro - bg;
        const Eigen::Vector3d accBody = s.accel - ba;
        const double theta = omega.norm() * dt;
        Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
        Eigen::Quaterniond dqHalf = Eigen::Quaterniond::Identity();
        if(theta > 1e-12) {
            const Eigen::Vector3d axis = omega / omega.norm();
            dq = Eigen::Quaterniond(Eigen::AngleAxisd(theta, axis));
            dqHalf = Eigen::Quaterniond(Eigen::AngleAxisd(0.5 * theta, axis));
        }
        const Eigen::Matrix3d Rmid = (qWS * dqHalf).normalized().toRotationMatrix();
        const Eigen::Vector3d accW = Rmid * accBody + Eigen::Vector3d(0.0, 0.0, -g);
        pW += vW * dt + 0.5 * accW * dt * dt;
        vW += accW * dt;
        qWS = (qWS * dq).normalized();
    }

    double g = 9.81007;
    int64_t frameTNs = -1;
    int64_t stateTNs = -1;
    bool held = false;
    Eigen::Vector3d pW = Eigen::Vector3d::Zero();
    Eigen::Quaterniond qWS = Eigen::Quaterniond::Identity();
    Eigen::Vector3d vW = Eigen::Vector3d::Zero();
    Eigen::Vector3d bg = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba = Eigen::Vector3d::Zero();
    std::deque<ImuSample> samples;
};

class PoseKalman {
   public:
    explicit PoseKalman(double sigmaA = 2.0, double sigmaR = 0.05, double gateStd = 2.0) : sa2(sigmaA * sigmaA), r2(sigmaR * sigmaR), gate(gateStd) {}

    void reset() {
        initialized = false;
        lastTNs = 0;
        x.setZero();
        P.setZero();
    }

    Eigen::Vector3d update(int64_t tNs, const Eigen::Vector3d& p) {
        if(!initialized) {
            x.head<3>() = p;
            x.tail<3>().setZero();
            P.setZero();
            P.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * r2;
            P.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity();
            lastTNs = tNs;
            initialized = true;
            return p;
        }
        const double dt = std::max(static_cast<double>(tNs - lastTNs) * 1e-9, 1e-3);
        lastTNs = tNs;

        Eigen::Matrix<double, 6, 6> F = Eigen::Matrix<double, 6, 6>::Identity();
        F.topRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * dt;
        const double dt2 = dt * dt;
        const double dt3 = dt2 * dt;
        const double dt4 = dt2 * dt2;
        Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
        Q.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * (sa2 * dt4 * 0.25);
        Q.topRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * (sa2 * dt3 * 0.5);
        Q.bottomLeftCorner<3, 3>() = Q.topRightCorner<3, 3>();
        Q.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * (sa2 * dt2);

        x = F * x;
        P = F * P * F.transpose() + Q;

        const Eigen::Matrix3d S = P.topLeftCorner<3, 3>() + Eigen::Matrix3d::Identity() * r2;
        const Eigen::Matrix3d SInv = S.inverse();
        const Eigen::Vector3d y = p - x.head<3>();
        const double d = std::sqrt(std::max(0.0, y.dot(SInv * y)));
        const double w = (d > 0.0) ? std::min(1.0, gate / d) : 1.0;

        const Eigen::Matrix<double, 6, 3> K = P.leftCols<3>() * SInv;
        x += K * (w * y);
        Eigen::Matrix<double, 6, 6> I_KH = Eigen::Matrix<double, 6, 6>::Identity();
        I_KH.leftCols<3>() -= K;
        P = I_KH * P;
        return x.head<3>();
    }

   private:
    double sa2;
    double r2;
    double gate;
    bool initialized = false;
    int64_t lastTNs = 0;
    Eigen::Matrix<double, 6, 1> x = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> P = Eigen::Matrix<double, 6, 6>::Zero();
};

}  // namespace okvis_slam

class OkvisSLAM::Impl {
   public:
    std::unique_ptr<okvis::ThreadedSlam> estimator;
    okvis::ViParameters params;

    Eigen::Isometry3d localTransform = []() {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        return T;
    }();
    std::optional<Eigen::Isometry3d> imuExtrinsics;
    Eigen::Isometry3d T_i_body = Eigen::Isometry3d::Identity();

    utility::ImuResampler imuResampler;
    bool imuCalibLoaded = false;
    std::atomic<bool> imuStarted{false};
    int64_t lastImuTsNs = 0;
    std::atomic<int64_t> deviceMinusHostNs{0};

    std::mutex initMtx;
    std::condition_variable initCv;
    std::atomic<bool> ready{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> estimatorStopped{false};

    std::mutex framesMtx;
    std::map<int64_t, std::shared_ptr<ImgFrame>> frames;
    int64_t lastFrameTsNs = -1;

    std::mutex propMtx;
    okvis_slam::OkvisImuOdometry imuOdometry;
    okvis_slam::PoseKalman poseKalman;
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
        const Eigen::Vector3d vel = localTransform.linear() * v_w;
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
        std::shared_ptr<ImgFrame> f;
        auto it = frames.find(tNs);
        if(it != frames.end()) {
            f = it->second;
            frames.erase(frames.begin(), std::next(it));
        } else if(!frames.empty()) {
            // Find closest within 2 ms in case of image_delay rounding
            auto lb = frames.lower_bound(tNs);
            if(lb != frames.end() && std::abs(lb->first - tNs) < 2'000'000) {
                f = lb->second;
                frames.erase(frames.begin(), std::next(lb));
            } else if(lb != frames.begin()) {
                auto prev = std::prev(lb);
                if(std::abs(prev->first - tNs) < 2'000'000) {
                    f = prev->second;
                    frames.erase(frames.begin(), std::next(prev));
                }
            }
        }
        return f;
    }
};

OkvisSLAM::OkvisSLAM() = default;
OkvisSLAM::~OkvisSLAM() {
    auto& d = *pimpl;
    d.stopping = true;
    d.initCv.notify_all();
    if(d.estimator && !d.estimatorStopped.exchange(true)) {
        d.estimator->stopThreading();
    }
}

void OkvisSLAM::buildInternal() {
    sync->out.link(inSync);
    inSync.addCallback(std::bind(&OkvisSLAM::stereoCB, this, std::placeholders::_1));
    imu.addCallback(std::bind(&OkvisSLAM::imuCB, this, std::placeholders::_1));
}

void OkvisSLAM::setLocalTransform(const std::shared_ptr<TransformData>& transform) {
    pimpl->localTransform = toIsometry(transform->transform.matrix);
}

void OkvisSLAM::setImuExtrinsics(const std::shared_ptr<TransformData>& imuExtr) {
    pimpl->imuExtrinsics = toIsometry(imuExtr->transform.matrix);
}

void OkvisSLAM::runSyncOnHost(bool runOnHost) {
    sync->setRunOnHost(runOnHost);
}

void OkvisSLAM::initialize(const std::vector<std::shared_ptr<ImgFrame>>& frames) {
    ensureGlogInitialized();
    auto& d = *pimpl;

    if(!configPath.empty()) {
        okvis::ViParametersReader reader(configPath);
        reader.getParameters(d.params);
    } else {
        auto pipeline = getParentPipeline();
        CalibrationHandler calibHandler =
            pipeline.isCalibrationDataAvailable() ? pipeline.getCalibrationData() : pipeline.getDefaultDevice()->readCalibration();

        d.params = okvis::ViParameters();
        CameraBoardSocket firstCam = CameraBoardSocket::AUTO;
        Eigen::Isometry3d T_SC_0 = Eigen::Isometry3d::Identity();

        for(size_t idx = 0; idx < frames.size(); ++idx) {
            const auto& frame = frames[idx];
            const int w = static_cast<int>(frame->getWidth());
            const int h = static_cast<int>(frame->getHeight());
            const auto camID = static_cast<CameraBoardSocket>(frame->getInstanceNum());

            Eigen::Isometry3d T_SC = Eigen::Isometry3d::Identity();
            if(idx == 0) {
                if(d.imuExtrinsics) {
                    T_SC = *d.imuExtrinsics;
                } else {
                    const auto imuSocket = calibHandler.getEepromData().imuExtrinsics.toCameraSocket;
                    if(static_cast<int>(imuSocket) < 0) {
                        throw std::runtime_error("OkvisSLAM: no camera-to-IMU extrinsics in device calibration for " + toString(camID)
                                                 + ". Calibrate IMU extrinsics, pass setImuExtrinsics(), or provide a YAML via setConfigPath().");
                    }
                    T_SC = toIsometry(calibHandler.getCameraToImuExtrinsics(camID, useSpecTranslation, LengthUnit::METER));
                }
                T_SC_0 = T_SC;
                firstCam = camID;
            } else {
                const auto T_c0_ck = toIsometry(calibHandler.getCameraExtrinsics(camID, firstCam, false, LengthUnit::METER));
                T_SC = T_SC_0 * T_c0_ck;
            }

            const auto K = calibHandler.getCameraIntrinsics(camID, w, h);
            const auto model = calibHandler.getDistortionModel(camID);
            const auto dist = calibHandler.getDistortionCoefficients(camID);
            const double fx = double(K[0][0]);
            const double fy = double(K[1][1]);
            const double cx = double(K[0][2]);
            const double cy = double(K[1][2]);

            auto T_SC_ptr = std::make_shared<const okvis::kinematics::Transformation>(toOkvisTransform(T_SC));
            okvis::cameras::NCameraSystem::CameraType camType;
            camType.isColour = false;
            camType.depthType.isDepthCamera = false;
            camType.isUsed = true;

            if(model == CameraModel::Perspective) {
                if(const auto fit = tryRefitRationalToEquidistant(dist, w, h, fx, fy, cx, cy)) {
                    const auto& [k, errPx, fovDeg] = *fit;
                    LOG(INFO) << "OkvisSLAM: " << toString(camID) << " rational distortion refitted as equidistant within " << fovDeg << " deg (max error "
                              << errPx << " px)";
                    auto cam = std::make_shared<okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion>>(
                        w, h, fx, fy, cx, cy, okvis::cameras::EquidistantDistortion(k[0], k[1], k[2], k[3]));
                    cam->initialiseUndistortMaps();
                    cam->initialiseCameraAwarenessMaps();
                    d.params.nCameraSystem.addCamera(
                        T_SC_ptr, std::static_pointer_cast<const okvis::cameras::CameraBase>(cam), okvis::cameras::NCameraSystem::Equidistant, true, camType);
                } else {
                    std::array<double, 8> dc{};
                    for(size_t i = 0; i < std::min<size_t>(dist.size(), 8); ++i) dc[i] = double(dist[i]);
                    auto cam = std::make_shared<okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion8>>(
                        w, h, fx, fy, cx, cy, okvis::cameras::RadialTangentialDistortion8(dc[0], dc[1], dc[2], dc[3], dc[4], dc[5], dc[6], dc[7]));
                    cam->initialiseUndistortMaps();
                    cam->initialiseCameraAwarenessMaps();
                    d.params.nCameraSystem.addCamera(T_SC_ptr,
                                                     std::static_pointer_cast<const okvis::cameras::CameraBase>(cam),
                                                     okvis::cameras::NCameraSystem::RadialTangential8,
                                                     true,
                                                     camType);
                }
            } else if(model == CameraModel::Fisheye) {
                std::array<double, 4> dc{};
                for(size_t i = 0; i < std::min<size_t>(dist.size(), 4); ++i) dc[i] = double(dist[i]);
                auto cam = std::make_shared<okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion>>(
                    w, h, fx, fy, cx, cy, okvis::cameras::EquidistantDistortion(dc[0], dc[1], dc[2], dc[3]));
                cam->initialiseUndistortMaps();
                cam->initialiseCameraAwarenessMaps();
                d.params.nCameraSystem.addCamera(
                    T_SC_ptr, std::static_pointer_cast<const okvis::cameras::CameraBase>(cam), okvis::cameras::NCameraSystem::Equidistant, true, camType);
            } else {
                throw std::runtime_error("OkvisSLAM: unsupported camera distortion model for " + toString(camID));
            }
        }

        // Default camera parameters for OAK stereo
        d.params.camera.timestamp_tolerance = 0.005;
        d.params.camera.sync_cameras = {0, 1};
        d.params.camera.image_delay = 0.0;
        d.params.camera.online_calibration.do_extrinsics = false;
        d.params.camera.online_calibration.do_extrinsics_final_ba = false;
        d.params.camera.online_calibration.sigma_r = 0.01;
        d.params.camera.online_calibration.sigma_alpha = 0.1;
        d.params.camera.online_calibration.sigma_r_final_ba = 0.03;
        d.params.camera.online_calibration.sigma_alpha_final_ba = 0.3;

        // Default IMU parameters (tuned for MEMS IMUs: BMI270 / LSM6DSV / BNO086)
        d.params.imu.use = true;
        d.params.imu.T_BS = okvis::kinematics::Transformation::Identity();
        d.params.imu.a_max = 176.0;
        d.params.imu.g_max = 7.8;
        d.params.imu.sigma_g_c = 2.0e-3;
        d.params.imu.sigma_a_c = 2.0e-2;
        d.params.imu.sigma_bg = 0.03;
        d.params.imu.sigma_ba = 0.3;
        d.params.imu.sigma_gw_c = 2.0e-4;
        d.params.imu.sigma_aw_c = 2.0e-2;
        d.params.imu.g = 9.81007;
        d.params.imu.g0 = Eigen::Vector3d::Zero();
        d.params.imu.a0 = Eigen::Vector3d::Zero();

        // Frontend defaults (36.0 matches OKVIS2 EuRoC/TUM-VI configs; absolute_threshold=20.0 matches oak4-ffc-drone-kit and keeps dark/low-texture corners)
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

        // Estimator defaults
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

    // Always disable OpenCV GUI windows and CNN in node mode
    d.params.frontend.use_cnn = false;
    d.params.output.display_matches = false;
    d.params.output.display_overhead = false;

    // Apply explicit overrides
    if(doLoopClosures.has_value()) d.params.estimator.do_loop_closures = *doLoopClosures;
    if(doFinalBa.has_value()) d.params.estimator.do_final_ba = *doFinalBa;
    if(enforceRealtime.has_value()) d.params.estimator.enforce_realtime = *enforceRealtime;
    if(onlineExtrinsics.has_value()) d.params.camera.online_calibration.do_extrinsics = *onlineExtrinsics;
    if(numThreads > 0) {
        d.params.estimator.realtime_num_threads = numThreads;
        d.params.estimator.full_graph_num_threads = std::max(1, numThreads / 2);
        d.params.frontend.num_matching_threads = numThreads;
    }
    if(maxKeypoints > 0) d.params.frontend.max_num_keypoints = maxKeypoints;
    if(detectionThreshold > 0.0) d.params.frontend.detection_threshold = detectionThreshold;
    if(absoluteThreshold > 0.0) d.params.frontend.absolute_threshold = absoluteThreshold;
    if(numKeyframes > 0) d.params.estimator.num_keyframes = numKeyframes;

    // Compute T_i_body = T_SC[0] * OPTICAL_TO_FLU^-1 (matches BasaltVIO frame convention)
    const Eigen::Isometry3d T_SC0 = fromOkvisTransform(*d.params.nCameraSystem.T_SC(0));
    d.T_i_body = T_SC0 * opticalToFlu().inverse();
    {
        std::lock_guard<std::mutex> lck(d.propMtx);
        d.imuOdometry.setGravity(d.params.imu.g);
    }

    const std::string vocDir = findVocabularyDir(vocabularyDir);
#ifdef __aarch64__
    BigCoreAffinity bigCores;
#endif
    d.estimator = std::make_unique<okvis::ThreadedSlam>(d.params, vocDir);
    d.estimator->setBlocking(blocking);
    if(!finalTrajectoryPath.empty()) {
        d.estimator->setFinalTrajectoryCsvFile(finalTrajectoryPath, false);
    }

    d.estimator->setOptimisedGraphCallback([this](const okvis::State& state,
                                                  const okvis::TrackingState& trackingState,
                                                  std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>> /*updatedStates*/,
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
        Eigen::Isometry3d T_out = T_WS;
        {
            std::lock_guard<std::mutex> lck(impl.propMtx);
            impl.frameStatus = status;
            impl.imuOdometry.restart(tNs, T_WS, state.v_W, state.b_g, state.b_a, status == Odometry::TrackingStatus::LOST);
            if(poseSmoothing) {
                if(status == Odometry::TrackingStatus::LOST) {
                    impl.poseKalman.reset();
                } else {
                    T_out.translation() = impl.poseKalman.update(tNs, T_WS.translation());
                }
            }
        }
        auto out = impl.makeOdometry(T_out, state.v_W, state.omega_S, tNs, tNs + impl.deviceMinusHostNs.load(), status);
        if(frame) {
            out->setTimestampDevice(frame->getTimestampDevice(CameraExposureOffset::MIDDLE));
            out->setSequenceNum(frame->getSequenceNum());
        }

        try {
            if(impl.stopping) return;
            transform.send(out);
            if(frame) passthrough.send(frame);

            if(publishMapPoints && landmarks && !landmarks->empty()) {
                std::vector<Point3f> pts;
                pts.reserve(landmarks->size());
                for(const auto& lm : *landmarks) {
                    if(std::abs(lm.point[3]) < 1e-6) continue;
                    const Eigen::Vector3d pW = lm.point.head<3>() / lm.point[3];
                    const Eigen::Vector3d pMap = impl.localTransform * pW;
                    pts.emplace_back(static_cast<float>(pMap.x()), static_cast<float>(pMap.y()), static_cast<float>(pMap.z()));
                }
                if(!pts.empty()) {
                    auto pcl = std::make_shared<PointCloudData>();
                    pcl->setPoints(pts);
                    pcl->setTimestamp(out->getTimestamp());
                    pcl->setTimestampDevice(out->getTimestampDevice());
                    pcl->setSequenceNum(out->getSequenceNum());
                    mapPoints.send(pcl);
                }
            }
        } catch(const MessageQueue::QueueException&) {
            return;
        }
    });

    initialized = true;
    {
        std::lock_guard<std::mutex> lck(d.initMtx);
        d.ready = true;
    }
    d.initCv.notify_all();
}

void OkvisSLAM::stereoCB(std::shared_ptr<ADatatype> in) {
    auto group = std::dynamic_pointer_cast<MessageGroup>(in);
    if(!group) return;
    auto& d = *pimpl;
    if(d.stopping) return;

    if(!initialized) {
        if(!d.imuStarted) return;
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
        initialize(imgFrames);
    }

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

    {
        std::lock_guard<std::mutex> lck(d.framesMtx);
        d.frames[tNs] = leftFrame;
        if(d.frames.size() > MAX_FRAMES_IN_FLIGHT) d.frames.erase(d.frames.begin());
    }

    std::map<size_t, cv::Mat> images;
    images[0] = toGray8(leftFrame);
    images[1] = toGray8(rightFrame);
    okvis::Time stamp;
    stamp.fromNSec(static_cast<uint64_t>(tNs));
    d.estimator->addImages(stamp, images);
}

void OkvisSLAM::imuCB(std::shared_ptr<ADatatype> imuData) {
    auto imuPackets = std::dynamic_pointer_cast<IMUData>(imuData);
    if(!imuPackets) return;
    auto& d = *pimpl;
    if(d.stopping) return;

    if(!d.imuCalibLoaded) {
        d.imuCalibLoaded = true;
        if(useImuCalibration && configPath.empty()) {
            auto pipeline = getParentPipeline();
            CalibrationHandler ch = pipeline.isCalibrationDataAvailable() ? pipeline.getCalibrationData() : pipeline.getDefaultDevice()->readCalibration();
            d.imuResampler.setCalibration(ch.getEepromData());
        }
        d.imuResampler.setTimeOffset(imuTimeOffsetNs);
    }

    if(!imuPackets->packets.empty()) {
        const auto& g = imuPackets->packets.back().gyroscope;
        d.deviceMinusHostNs = toNs(g.tsDevice.get()) - toNs(g.timestamp.get());
    }
    d.imuStarted = true;

    for(const auto& s : d.imuResampler.add(*imuPackets)) {
        if(s.tNs <= 0 || s.tNs <= d.lastImuTsNs) continue;
        d.lastImuTsNs = s.tNs;
        if(!d.estimator) continue;
        okvis::Time stamp;
        stamp.fromNSec(static_cast<uint64_t>(s.tNs));
        d.estimator->addImuMeasurement(stamp, s.accel, s.gyro);

        std::shared_ptr<Odometry> odomOut;
        {
            std::lock_guard<std::mutex> lck(d.propMtx);
            if(d.imuOdometry.add(okvis_slam::ImuSample{s.tNs, s.accel, s.gyro})) {
                const bool stale = d.imuOdometry.stale();
                const auto status = stale ? Odometry::TrackingStatus::LOST : d.frameStatus;
                const bool lost = status == Odometry::TrackingStatus::LOST;
                odomOut = d.makeOdometry(d.imuOdometry.pose(),
                                         lost ? Eigen::Vector3d::Zero() : d.imuOdometry.velocity(),
                                         lost ? Eigen::Vector3d::Zero() : d.imuOdometry.angularVelocity(),
                                         s.tNs,
                                         s.tNs + d.deviceMinusHostNs.load(),
                                         status);
            }
        }
        if(odomOut) imuOdom.trySend(odomOut);
    }
}

void OkvisSLAM::run() {
    auto& d = *pimpl;
#ifdef __aarch64__
    BigCoreAffinity bigCores;
#endif
    {
        std::unique_lock<std::mutex> lck(d.initMtx);
        d.initCv.wait(lck, [&]() { return d.ready.load() || d.stopping.load() || !mainLoop(); });
    }
    while(mainLoop() && !d.stopping) {
        if(!d.estimator || !d.estimator->processFrame()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    if(d.estimator) {
        if(!d.estimatorStopped.exchange(true)) {
            d.estimator->stopThreading();
        }
        if(d.params.estimator.do_final_ba) {
            d.estimator->doFinalBa();
        }
        if(!finalTrajectoryPath.empty()) {
            d.estimator->writeFinalTrajectoryCsv();
        }
    }
}

void OkvisSLAM::stop() {
    auto& d = *pimpl;
    d.stopping = true;
    d.initCv.notify_all();
    ThreadedNode::stop();
}

}  // namespace node
}  // namespace dai
