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

namespace dai {
namespace node {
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
            cv::Mat map8U = rtabmap::util3d::convertMap2Image8U(map);
            cv::flip(map8U, map8U, 0);

            auto mapMsg = std::make_shared<dai::MapData>();
            dai::ImgFrame mapImg;
            mapImg.setTimestamp(std::chrono::steady_clock::now());
            mapImg.setCvFrame(map8U, ImgFrame::Type::GRAY8);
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
    // Odometry pose interpolated at stamp; null if the buffer does not bracket stamp. Caller holds mtx.
    rtabmap::Transform odomAt(double stamp) const {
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
    // Writes the map to path; caller holds rtabmapMtx. The open database is saved in place, keeping the session
    // (cmake/ports/rtabmap/save-without-close.patch). Another path (e.g. a map started in memory) needs close + init,
    // which starts a new RTAB-Map session.
    void save(const std::map<std::string, std::string>& params, const std::string& path) {
        if(rtabmap.getMemory() && path == rtabmap.getMemory()->getDatabaseUrl() && rtabmap.saveDatabase()) return;
        rtabmap.close(true, path);
        rtabmap.init(params, path);
    }
    // Makes the nodes now in memory the reference map: SEARCHING until linked to it. Caller holds rtabmapMtx.
    void resetReference() {
        referenceMaxId = rtabmap.getMemory()->getLastSignatureId();
        std::lock_guard<std::mutex> lock(mtx);
        mapStatus = Odometry::MapStatus::SEARCHING;
        odomCorr = rtabmap::Transform::getIdentity();
    }

    // SEARCHING -> LOCALIZED on the first link to the reference map (at once without one); the correction is used from then on.
    // @returns true on the transition.
    bool updateMapStatus(const rtabmap::Statistics& stats) {
        std::lock_guard<std::mutex> lock(mtx);
        auto linksReference = [&](int id) { return id > 0 && id <= referenceMaxId; };
        const bool localized = mapStatus == Odometry::MapStatus::SEARCHING
                               && (referenceMaxId == 0 || linksReference(stats.loopClosureId()) || linksReference(stats.proximityDetectionId()));
        if(localized) mapStatus = Odometry::MapStatus::LOCALIZED;
        if(mapStatus == Odometry::MapStatus::LOCALIZED && !stats.mapCorrection().isNull()) odomCorr = stats.mapCorrection();
        return localized;
    }

    // Guards odomCorr, mapStatus, odomBuffer and pendingData, which the input callbacks and run() share.
    std::mutex mtx;
    std::mutex rtabmapMtx;   // serializes rtabmap between run() and saveDatabase()/triggerNewMap()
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
        // Host clock: the VIO nodes stamp odometry `ts` with it.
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
    {
        std::lock_guard<std::mutex> lock(pimplRtabmap->mtx);
        auto& buffer = pimplRtabmap->odomBuffer;
        if(!buffer.empty() && stamp < buffer.back().first) buffer.clear();  // time went backwards (e.g. replay restart)
        buffer.emplace_back(stamp, p);
        while(buffer.front().first < stamp - 2.0) buffer.pop_front();
        odomCorr = pimplRtabmap->odomCorr;
        outTransform->mapStatus = pimplRtabmap->mapStatus;
    }
    pimplRtabmap->dataReady.notify_one();

    outTransform->transform = rtabmapToTransformData(odomCorr * p)->transform;
    if(auto in = std::dynamic_pointer_cast<Odometry>(odomPose)) {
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
    // Load the map before data arrives (seconds for a large map), not in the first image callback.
    if(localizationMode) {
        rtabParams["Mem/IncrementalMemory"] = "false";
        rtabParams["Mem/InitWMWithAllNodes"] = "true";
    }
    {
        std::lock_guard<std::mutex> lock(impl.rtabmapMtx);
        impl.rtabmap.init(rtabParams, databasePath);  // loads the map if the file exists
        impl.resetReference();
    }
    impl.startTime = std::chrono::steady_clock::now();
    impl.occupancyGrid = std::make_unique<rtabmap::OccupancyGrid>(impl.localMaps.get(), rtabParams);
    impl.cloudMap = std::make_unique<rtabmap::CloudMap>(impl.localMaps.get(), rtabParams);
    while(mainLoop()) {
        // Sleep in short steps so a stop request is noticed quickly.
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
            // Wait until odometry reaches an image's timestamp, so the pose can be interpolated at it.
            // Take the newest image odometry has already reached, drop the older ones.
            auto& pending = impl.pendingData;
            auto ready = [&] { return !pending.empty() && !impl.odomBuffer.empty() && impl.odomBuffer.back().first >= pending.front().stamp(); };
            if(!impl.dataReady.wait_for(lock, std::chrono::milliseconds(100), ready)) continue;
            while(pending.size() > 1 && pending[1].stamp() <= impl.odomBuffer.back().first) pending.pop_front();
            sensorData = std::move(pending.front());
            pending.pop_front();
            pose = impl.odomAt(sensorData.stamp());
            localized = impl.mapStatus == Odometry::MapStatus::LOCALIZED;
        }
        if(pose.isNull()) {
            logger->debug("No odometry before image at {:.3f}s, dropping image", sensorData.stamp());
            continue;
        }
        impl.lastProcessTime = std::chrono::steady_clock::now();
        // With RGBD/LinearUpdate 0 every processed frame is a new node: skip frames that have not moved (< 1 cm, < 1 deg),
        // so a still camera does not grow the map. Not while searching for the reference map or in localization mode.
        if(localized && !localizationMode && !impl.lastKeyframePose.isNull()) {
            const rtabmap::Transform moved = impl.lastKeyframePose.inverse() * pose;
            if(moved.getNorm() < 0.01f && Eigen::AngleAxisf(moved.getQuaternionf()).angle() < 0.0175f) continue;
        }
        rtabmap::Statistics stats;
        std::map<int, rtabmap::Transform> optimizedPoses;
        {
            std::lock_guard<std::mutex> rtabmapLock(impl.rtabmapMtx);  // not held while publishing: a consumer may call saveDatabase()
            if(!impl.rtabmap.process(sensorData, pose, odomLinearVariance, odomAngularVariance)) continue;
            impl.lastKeyframePose = pose;
            stats = impl.rtabmap.getStatistics();
            optimizedPoses = impl.rtabmap.getLocalOptimizedPoses();
        }
        if(stats.loopClosureId() > 0) {
            logger->debug("Loop closure detected! last loop closure id = {}", stats.loopClosureId());
        }
        if(impl.updateMapStatus(stats)) logger->info("Localized in the map at {:.3f}s", sensorData.stamp());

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

        if(impl.publishGrid) {
            impl.publishGridMap(optimizedPoses, occupancyGridMap);
        }

        if(impl.publishObstacleCloud || impl.publishGroundCloud) {
            impl.publishPointClouds(optimizedPoses, obstaclePCL, groundPCL);
        }

        if(saveDatabasePeriodically && !localizationMode
           && std::chrono::duration<double>(std::chrono::steady_clock::now() - impl.startTime).count() > databaseSaveInterval) {
            {
                std::lock_guard<std::mutex> rtabmapLock(impl.rtabmapMtx);
                impl.save(rtabParams, databasePath);
            }
            logger->info("Database saved at {}", databasePath);
            impl.startTime = std::chrono::steady_clock::now();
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
