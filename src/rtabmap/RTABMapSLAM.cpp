#include "depthai/rtabmap/RTABMapSLAM.hpp"

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <mutex>
#include <optional>
#include <thread>

#include "../utility/PimplImpl.hpp"
#include "RTABMapConversions.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/FrameViews.hpp"
#include "pcl/filters/filter.h"
#include "pcl/point_cloud.h"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/datatype/ImgFrame.hpp"
#include "pipeline/datatype/MapData.hpp"
#include "pipeline/datatype/Odometry.hpp"
#include "pipeline/datatype/TransformData.hpp"
#include "rtabmap/core/CameraModel.h"
#include "rtabmap/core/LocalGrid.h"
#include "rtabmap/core/Memory.h"
#include "rtabmap/core/Rtabmap.h"
#include "rtabmap/core/SensorData.h"
#include "rtabmap/core/Transform.h"
#include "rtabmap/core/global_map/CloudMap.h"
#include "rtabmap/core/global_map/OccupancyGrid.h"
#include "rtabmap/core/util3d.h"
#include "rtabmap/core/util3d_mapping.h"
#include "spdlog/spdlog.h"
#include "utility/CvMatViews.hpp"

namespace dai {
namespace node {
namespace {
bool movedSince(const rtabmap::Transform& last, const rtabmap::Transform& now) {
    const rtabmap::Transform motion = last.inverse() * now;
    return motion.getNorm() >= 0.01f || Eigen::AngleAxisf(motion.getQuaternionf()).angle() >= 0.0175f;  // 1 cm, 1 deg
}
}  // namespace

class RTABMapSLAM::Impl {
   public:
    Impl() = default;
    void setLocalTransform(std::shared_ptr<TransformData> transform) {
        localTransform = getRTABMapTransform(transform->transform);
    }
    std::shared_ptr<TransformData> getLocalTransform() {
        return rtabmapToTransformData(localTransform);
    }
    void setPublishObstacleCloud(bool publish) {
        publishObstacleCloud = publish;
    }
    void setPublishGroundCloud(bool publish) {
        publishGroundCloud = publish;
    }
    void setPublishGrid(bool publish) {
        publishGrid = publish;
    }
    void publishGridMap(const std::map<int, rtabmap::Transform>& optimizedPoses, dai::Node::Output& occupancyGridMap) {
        if(occupancyGrid->addedNodes().size() || localMaps->size() > 0) {
            occupancyGrid->update(optimizedPoses);
        }
        float xMin, yMin;
        cv::Mat map = occupancyGrid->getMap(xMin, yMin);
        if(!map.empty()) {
            const cv::Mat map8U = rtabmap::util3d::convertMap2Image8U(map);

            auto mapMsg = std::make_shared<dai::MapData>();
            dai::ImgFrame mapImg;
            mapImg.setTimestamp(std::chrono::steady_clock::now());
            imgproc::prepareOutput(mapImg, ImgFrame::Type::GRAY8, map8U.cols, map8U.rows);
            imgproc::flipVertical(utility::constView(map8U), imgproc::planeView(mapImg, 0));
            mapMsg->ts = mapImg.ts;
            mapMsg->minX = xMin;
            mapMsg->minY = yMin;
            mapMsg->map = mapImg;

            occupancyGridMap.send(mapMsg);
        }
    }

    void publishPointClouds(const std::map<int, rtabmap::Transform>& optimizedPoses, dai::Node::Output& obstaclePCL, dai::Node::Output& groundPCL) {
        if(cloudMap->addedNodes().size() || localMaps->size() > 0) {
            cloudMap->update(optimizedPoses);
        }

        if(publishObstacleCloud) {
            auto obstaclesMap = cloudMap->getMapObstacles();

            auto pclData = setPclDataRGB(obstaclesMap);
            obstaclePCL.send(pclData);
        }
        if(publishGroundCloud) {
            auto groundMap = cloudMap->getMapGround();
            auto pclData = setPclDataRGB(groundMap);
            groundPCL.send(pclData);
        }
    }
    std::shared_ptr<dai::PointCloudData> setPclDataRGB(const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& cloud) {
        if(!cloud) {
            throw std::invalid_argument("Input cloud is null");
        }
        auto pcl = std::make_shared<dai::PointCloudData>();

        auto size = cloud->points.size();
        std::vector<uint8_t> data(size * sizeof(Point3fRGBA));
        auto* dataPtr = reinterpret_cast<Point3fRGBA*>(data.data());
        pcl->setWidth(cloud->width);
        pcl->setHeight(cloud->height);

        std::for_each(cloud->points.begin(), cloud->points.end(), [dataPtr, &cloud](const pcl::PointXYZRGB& point) mutable {
            size_t i = &point - &cloud->points[0];
            dataPtr[i] = Point3fRGBA{point.x, point.y, point.z, point.r, point.g, point.b};
        });
        pcl->setColor(true);
        pcl->setData(data);
        return pcl;
    }
    rtabmap::Transform odomAt(double stamp) const {  // null if odomBuffer does not bracket stamp; caller holds mtx
        auto it = std::lower_bound(odomBuffer.begin(), odomBuffer.end(), stamp, [](const auto& e, double s) { return e.first < s; });
        if(it == odomBuffer.end()) return {};
        if(it->first == stamp) return it->second;
        if(it == odomBuffer.begin()) return {};
        auto prev = std::prev(it);
        return prev->second.interpolate(float((stamp - prev->first) / (it->first - prev->first)), it->second);
    }

    rtabmap::StereoCameraModel model;
    rtabmap::Rtabmap rtabmap;
    rtabmap::Transform odomCorr = rtabmap::Transform::getIdentity();  // a default Transform is null, not identity
    rtabmap::Transform lastKeyframePose;                              // odometry pose of the last processed frame; null before the first
    std::chrono::steady_clock::time_point lastProcessTime;
    std::chrono::steady_clock::time_point startTime;
    rtabmap::Transform imuLocalTransform;
    rtabmap::Transform localTransform;
    std::shared_ptr<rtabmap::LocalGridCache> localMaps;
    std::unique_ptr<rtabmap::OccupancyGrid> occupancyGrid;
    std::unique_ptr<rtabmap::CloudMap> cloudMap;
    void save(const std::map<std::string, std::string>& params, const std::string& path) {  // caller holds rtabmapMtx
        const bool savedInOpenSession = rtabmap.getMemory() && path == rtabmap.getMemory()->getDatabaseUrl() && rtabmap.saveDatabase();
        if(savedInOpenSession) return;
        rtabmap.close(true, path);
        rtabmap.init(params, path);
    }
    void resetReference() {  // caller holds rtabmapMtx
        referenceMaxId = rtabmap.getMemory()->getLastSignatureId();
        std::lock_guard<std::mutex> lock(mtx);
        mapStatus = Odometry::MapStatus::SEARCHING;
        odomCorr = rtabmap::Transform::getIdentity();
    }

    bool updateMapStatus(const rtabmap::Statistics& stats) {  // true when it becomes LOCALIZED; caller holds rtabmapMtx
        std::lock_guard<std::mutex> lock(mtx);
        auto linksReference = [&](int id) { return id > 0 && id <= referenceMaxId; };
        const bool localized = mapStatus == Odometry::MapStatus::SEARCHING
                               && (referenceMaxId == 0 || linksReference(stats.loopClosureId()) || linksReference(stats.proximityDetectionId()));
        if(localized) mapStatus = Odometry::MapStatus::LOCALIZED;
        if(mapStatus == Odometry::MapStatus::LOCALIZED && !stats.mapCorrection().isNull()) odomCorr = stats.mapCorrection();
        return localized;
    }

    std::mutex mtx;          // guards odomCorr, mapStatus, odomBuffer and pendingData
    std::mutex rtabmapMtx;   // guards rtabmap and referenceMaxId; locked before mtx
    int referenceMaxId = 0;  // nodes with id <= this are the reference map; 0 = none (new map)
    Odometry::MapStatus mapStatus = Odometry::MapStatus::SEARCHING;
    std::condition_variable dataReady;
    std::deque<std::pair<double, rtabmap::Transform>> odomBuffer;  // (host timestamp [s], odometry pose)
    std::deque<rtabmap::SensorData> pendingData;                   // newest images not yet processed (odometry may lag)
    bool publishObstacleCloud = true;
    bool publishGroundCloud = true;
    bool publishGrid = true;
};

void RTABMapSLAM::buildInternal() {
    sync->out.link(inSync);
    sync->setRunOnHost(true);
    alphaScaling = -1.0;
    pimplRtabmap->localTransform = rtabmap::Transform::getIdentity();
    rtabmap::Transform opticalTransform(0, 0, 1, 0, -1, 0, 0, 0, 0, -1, 0, 0);
    pimplRtabmap->localTransform = pimplRtabmap->localTransform * opticalTransform;
    rect.setBlocking(false);
    rect.setMaxSize(1);
    depth.setBlocking(false);
    depth.setMaxSize(1);
    inSync.setMaxSize(1);
    inSync.setBlocking(false);
    inSync.addCallback(std::bind(&RTABMapSLAM::syncCB, this, std::placeholders::_1));
    odom.setMaxSize(1);
    odom.setBlocking(false);
    odom.addCallback(std::bind(&RTABMapSLAM::odomPoseCB, this, std::placeholders::_1));
    pimplRtabmap->localMaps = std::make_shared<rtabmap::LocalGridCache>();
}
RTABMapSLAM::RTABMapSLAM()
    : rtabParams{{rtabmap::Parameters::kRGBDLinearUpdate(), "0"},
                 {rtabmap::Parameters::kRGBDAngularUpdate(), "0"},
                 {rtabmap::Parameters::kMemRehearsalSimilarity(), "1.0"},
                 {rtabmap::Parameters::kVisMinInliers(), "15"},
                 {rtabmap::Parameters::kRGBDOptimizeMaxError(), "2.0"},
                 {rtabmap::Parameters::kMemUseOdomGravity(), "true"},
                 {rtabmap::Parameters::kOptimizerGravitySigma(), "0.1"}} {}
RTABMapSLAM::~RTABMapSLAM() {
    auto& logger = pimpl->logger;

    if(localizationMode) {
        pimplRtabmap->rtabmap.close(false);  // leave the loaded map untouched (Rtabmap's destructor would save)
    } else if(saveDatabaseOnClose) {
        if(databasePath.empty()) {
            databasePath = "/tmp/rtabmap.db";
        }
        logger->info("Saving database at {}", databasePath);
        pimplRtabmap->rtabmap.close(true, databasePath);
    }
}
void RTABMapSLAM::setParams(const std::map<std::string, std::string>& params) {
    for(const auto& [key, value] : params) rtabParams[key] = value;
}

void RTABMapSLAM::triggerNewMap() {
    std::lock_guard<std::mutex> lock(pimplRtabmap->rtabmapMtx);
    pimplRtabmap->rtabmap.triggerNewMap();
    if(pimplRtabmap->rtabmap.getMemory()) pimplRtabmap->resetReference();
}

void RTABMapSLAM::saveDatabase() {
    if(localizationMode) return;
    std::lock_guard<std::mutex> lock(pimplRtabmap->rtabmapMtx);
    if(databasePath.empty()) databasePath = "/tmp/rtabmap.db";  // as save on close
    pimplRtabmap->save(rtabParams, databasePath);
}

void RTABMapSLAM::buildStage1() {
    if(localizationMode && !std::ifstream(databasePath).good())
        throw std::runtime_error("RTABMapSLAM: localization mode needs setDatabasePath to an existing map, got '" + databasePath + "'");
}

std::shared_ptr<TransformData> RTABMapSLAM::getLocalTransform() {
    return pimplRtabmap->getLocalTransform();
}
void RTABMapSLAM::setLocalTransform(std::shared_ptr<TransformData> transform) {
    pimplRtabmap->setLocalTransform(transform);
}
void RTABMapSLAM::setUseFeatures(bool use) {
    useFeatures = use;
    if(useFeatures) {
        features.setBlocking(false);
        features.setMaxSize(1);
        inputs[featuresInputName] = features;
    }
}

void RTABMapSLAM::setPublishGrid(bool publish) {
    pimplRtabmap->setPublishGrid(publish);
}

void RTABMapSLAM::setPublishGroundCloud(bool publish) {
    pimplRtabmap->setPublishGroundCloud(publish);
}

void RTABMapSLAM::setPublishObstacleCloud(bool publish) {
    pimplRtabmap->setPublishObstacleCloud(publish);
}

void RTABMapSLAM::syncCB(std::shared_ptr<dai::ADatatype> data) {
    auto group = std::dynamic_pointer_cast<dai::MessageGroup>(data);
    if(group == nullptr) return;
    std::shared_ptr<dai::ImgFrame> imgFrame = nullptr;
    std::shared_ptr<dai::ImgFrame> depthFrame = nullptr;
    std::shared_ptr<dai::TrackedFeatures> featuresFrame = nullptr;
    imgFrame = group->get<dai::ImgFrame>(rectInputName);
    depthFrame = group->get<dai::ImgFrame>(depthInputName);
    if(useFeatures) {
        featuresFrame = group->get<dai::TrackedFeatures>(featuresInputName);
    }
    if(imgFrame != nullptr && depthFrame != nullptr) {
        if(!initialized) {
            auto pipeline = getParentPipeline();
            initialize(pipeline, imgFrame->getInstanceNum(), imgFrame->getWidth(), imgFrame->getHeight());
        }
        double stamp = std::chrono::duration<double>(imgFrame->getTimestamp(dai::CameraExposureOffset::MIDDLE).time_since_epoch()).count();
        rtabmap::SensorData sensorData(imgFrame->getCvFrame(), depthFrame->getCvFrame(), pimplRtabmap->model.left(), imgFrame->getSequenceNum(), stamp);
        if(featuresFrame != nullptr) {
            std::vector<cv::KeyPoint> keypoints;
            for(auto& feature : featuresFrame->trackedFeatures) {
                keypoints.emplace_back(cv::KeyPoint(feature.position.x, feature.position.y, 3));
            }
            sensorData.setFeatures(keypoints, std::vector<cv::Point3f>(), cv::Mat());
        }
        {
            std::lock_guard<std::mutex> lock(pimplRtabmap->mtx);
            auto& pending = pimplRtabmap->pendingData;
            pending.push_back(std::move(sensorData));
            if(pending.size() > 5) pending.pop_front();
        }
        pimplRtabmap->dataReady.notify_one();
        passthroughRect.send(imgFrame);
        passthroughDepth.send(depthFrame);
        if(useFeatures) {
            passthroughFeatures.send(featuresFrame);
        }
    }
}

void RTABMapSLAM::odomPoseCB(std::shared_ptr<dai::ADatatype> data) {
    auto odomPose = std::dynamic_pointer_cast<dai::TransformData>(data);
    rtabmap::Transform p = getRTABMapTransform(odomPose->transform);
    double stamp = std::chrono::duration<double>(odomPose->getTimestamp().time_since_epoch()).count();
    rtabmap::Transform odomCorr;
    auto outTransform = std::make_shared<Odometry>();
    const auto in = std::dynamic_pointer_cast<Odometry>(odomPose);
    {
        std::lock_guard<std::mutex> lock(pimplRtabmap->mtx);
        auto& buffer = pimplRtabmap->odomBuffer;
        const bool lost = in && in->status == Odometry::TrackingStatus::LOST;
        const bool wentBack = !buffer.empty() && stamp < buffer.back().first;  // e.g. replay restart
        if(lost || wentBack) buffer.clear();
        if(!lost) buffer.emplace_back(stamp, p);
        while(!buffer.empty() && buffer.front().first < stamp - 2.0) buffer.pop_front();
        odomCorr = pimplRtabmap->odomCorr;
        outTransform->mapStatus = pimplRtabmap->mapStatus;
    }
    pimplRtabmap->dataReady.notify_one();

    outTransform->transform = rtabmapToTransformData(odomCorr * p)->transform;
    if(in) {
        const Eigen::Vector3f v = odomCorr.toEigen3f().linear() * Eigen::Vector3f(in->velocity.x, in->velocity.y, in->velocity.z);
        outTransform->velocity = {v.x(), v.y(), v.z()};
        outTransform->angularVelocity = in->angularVelocity;
        outTransform->status = in->status;
    }
    auto outCorrection = rtabmapToTransformData(odomCorr);
    for(TransformData* out : {static_cast<TransformData*>(outTransform.get()), outCorrection.get()}) {
        out->setTimestamp(odomPose->getTimestamp());
        out->setTimestampDevice(odomPose->getTimestampDevice());
        out->setSequenceNum(odomPose->getSequenceNum());
    }
    transform.send(outTransform);
    odomCorrection.send(outCorrection);
    passthroughOdom.send(odomPose);
}

void RTABMapSLAM::run() {
    auto& logger = pimpl->logger;
    auto& impl = *pimplRtabmap;
    if(localizationMode) {
        rtabParams["Mem/IncrementalMemory"] = "false";
        rtabParams["Mem/InitWMWithAllNodes"] = "true";
    }
    {
        std::lock_guard<std::mutex> lock(impl.rtabmapMtx);
        impl.rtabmap.init(rtabParams, databasePath);  // loads the map if the file exists, which can take seconds
        impl.resetReference();
    }
    impl.startTime = std::chrono::steady_clock::now();
    impl.occupancyGrid = std::make_unique<rtabmap::OccupancyGrid>(impl.localMaps.get(), rtabParams);
    impl.cloudMap = std::make_unique<rtabmap::CloudMap>(impl.localMaps.get(), rtabParams);
    std::map<int, rtabmap::Transform> optimizedPoses;
    std::optional<std::chrono::steady_clock::time_point> unmatchedSince;
    bool warnedUnmatched = false;
    auto checkUnmatched = [&] {
        const auto now = std::chrono::steady_clock::now();
        if(!unmatchedSince) unmatchedSince = now;
        if(warnedUnmatched || now - *unmatchedSince < std::chrono::seconds(5)) return;
        warnedUnmatched = true;
        logger->warn(
            "RTABMapSLAM gets images and odometry, but no odometry with the timestamp of an image: nothing is mapped. "
            "Stamp the odometry (setTimestamp) in the clock of the images.");
    };
    while(mainLoop()) {
        if(saveDatabasePeriodically && !localizationMode
           && std::chrono::duration<double>(std::chrono::steady_clock::now() - impl.startTime).count() > databaseSaveInterval) {
            saveDatabase();
            logger->info("Database saved at {}", databasePath);
            impl.startTime = std::chrono::steady_clock::now();
        }
        auto untilNext = impl.lastProcessTime + std::chrono::milliseconds(int(1000.0f / freq)) - std::chrono::steady_clock::now();
        if(untilNext > std::chrono::steady_clock::duration::zero()) {
            std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(untilNext, std::chrono::milliseconds(100)));
            continue;
        }
        rtabmap::SensorData sensorData;
        rtabmap::Transform pose;
        bool localized = false;
        {
            std::unique_lock<std::mutex> lock(impl.mtx);
            auto& pending = impl.pendingData;
            auto odometryReachedImage = [&] { return !pending.empty() && !impl.odomBuffer.empty() && impl.odomBuffer.back().first >= pending.front().stamp(); };
            if(!impl.dataReady.wait_for(lock, std::chrono::milliseconds(100), odometryReachedImage)) {
                if(!pending.empty() && !impl.odomBuffer.empty()) checkUnmatched();
                continue;
            }
            while(pending.size() > 1 && pending[1].stamp() <= impl.odomBuffer.back().first) pending.pop_front();
            sensorData = std::move(pending.front());
            pending.pop_front();
            pose = impl.odomAt(sensorData.stamp());
            localized = impl.mapStatus == Odometry::MapStatus::LOCALIZED;
        }
        if(pose.isNull()) {
            logger->debug("No odometry before image at {:.3f}s, dropping image", sensorData.stamp());
            checkUnmatched();
            continue;
        }
        unmatchedSince.reset();
        impl.lastProcessTime = std::chrono::steady_clock::now();
        const bool extendsMap = !localized || localizationMode || impl.lastKeyframePose.isNull() || movedSince(impl.lastKeyframePose, pose);
        if(extendsMap) {
            rtabmap::Statistics stats;
            {
                std::lock_guard<std::mutex> rtabmapLock(impl.rtabmapMtx);  // not held while publishing: a consumer may call saveDatabase()
                if(!impl.rtabmap.process(sensorData, pose, odomLinearVariance, odomAngularVariance)) continue;
                impl.lastKeyframePose = pose;
                stats = impl.rtabmap.getStatistics();
                optimizedPoses = impl.rtabmap.getLocalOptimizedPoses();
                if(impl.updateMapStatus(stats)) logger->info("Localized in the map at {:.3f}s", sensorData.stamp());
            }
            if(stats.loopClosureId() > 0) {
                logger->debug("Loop closure detected! last loop closure id = {}", stats.loopClosureId());
            }

            const rtabmap::Signature& node = stats.getLastSignatureData();
            const bool hasOccupancyGrid = node.sensorData().gridCellSize() > 0.0f;
            if(hasOccupancyGrid && optimizedPoses.find(node.id()) != optimizedPoses.end()) {
                impl.localMaps->add(node.id(),
                                    node.sensorData().gridGroundCellsRaw(),
                                    node.sensorData().gridObstacleCellsRaw(),
                                    node.sensorData().gridEmptyCellsRaw(),
                                    node.sensorData().gridCellSize(),
                                    node.sensorData().gridViewPoint());
            }
        }

        if(impl.publishGrid) {
            impl.publishGridMap(optimizedPoses, occupancyGridMap);
        }

        if(impl.publishObstacleCloud || impl.publishGroundCloud) {
            impl.publishPointClouds(optimizedPoses, obstaclePCL, groundPCL);
        }
    }
}

void RTABMapSLAM::initialize(dai::Pipeline& pipeline, int instanceNum, int width, int height) {
    auto calibHandler = pipeline.getCalibrationData();
    auto cameraId = static_cast<dai::CameraBoardSocket>(instanceNum);

    pimplRtabmap->model = getRTABMapCameraModel(cameraId, width, height, pimplRtabmap->localTransform, alphaScaling, calibHandler);
    initialized = true;
}
}  // namespace node
}  // namespace dai
