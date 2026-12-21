#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

// Track objects across devices: an object keeps one ID while it crosses from one camera view into the next.
// ImgDetectionsFilter merges the detections of all devices into the calibrated panorama of the Stitching node;
// ObjectTracker tracks them there without a tracker frame, so it runs on the host in the panorama coordinates.
// Only the labels given with --labels are tracked (default: person). Every window is recorded to an MP4 file.
// The merge ignores the distance between the cameras: in the overlap, the two cameras see the same object offset by
// roughly baseline / distance. --iou is the overlap above which the two boxes count as one object; lower it when an
// object gets two IDs at the seam, raise it when neighbours merge. The seam finder splits the overlap between the
// cameras, and the filter drops detections outside their camera's part, such as a person cut by a view edge: keep
// VORONOI or a graph cut, NONE hands the whole overlap to the last camera.

namespace {
const std::array<cv::Scalar, 8> PALETTE = {cv::Scalar(0, 255, 0),
                                           cv::Scalar(255, 128, 0),
                                           cv::Scalar(0, 200, 255),
                                           cv::Scalar(255, 0, 255),
                                           cv::Scalar(255, 255, 0),
                                           cv::Scalar(0, 128, 255),
                                           cv::Scalar(128, 255, 128),
                                           cv::Scalar(255, 128, 255)};

// Draw the tracklets whose roi, normalized to this frame, lies mostly inside it; a tracklet outside the view lies beyond its edges.
void drawTracklets(cv::Mat& frame, const dai::Tracklets& tracklets) {
    for(const auto& tracklet : tracklets.tracklets) {
        if(tracklet.status == dai::Tracklet::TrackingStatus::REMOVED) continue;
        const auto roi = tracklet.roi.denormalize(frame.cols, frame.rows);
        const float visibleWidth = std::min(roi.x + roi.width, static_cast<float>(frame.cols)) - std::max(roi.x, 0.f);
        const float visibleHeight = std::min(roi.y + roi.height, static_cast<float>(frame.rows)) - std::max(roi.y, 0.f);
        if(roi.width <= 1 || roi.height <= 1 || visibleWidth <= 0 || visibleHeight <= 0) continue;
        if(visibleWidth * visibleHeight < .25f * roi.width * roi.height) continue;
        const bool lost = tracklet.status == dai::Tracklet::TrackingStatus::LOST;
        const auto color = lost ? cv::Scalar(128, 128, 128) : PALETTE[static_cast<std::size_t>(tracklet.id) % PALETTE.size()];
        const cv::Rect box(static_cast<int>(roi.x), static_cast<int>(roi.y), static_cast<int>(roi.width), static_cast<int>(roi.height));
        cv::rectangle(frame, box, color, lost ? 1 : 2);
        const auto label = tracklet.srcImgDetection.labelName.empty() ? std::to_string(tracklet.label) : tracklet.srcImgDetection.labelName;
        cv::putText(frame,
                    "ID " + std::to_string(tracklet.id) + " " + label + (lost ? " lost" : ""),
                    cv::Point(box.x + 4, box.y + 18),
                    cv::FONT_HERSHEY_SIMPLEX,
                    .55,
                    color,
                    2);
    }
}
}  // namespace

int main(int argc, char** argv) {
    if(argc < 5) {
        std::cout << "Usage: multi_device_tracking calibration.json model device1 device2 [device3 ...] [--seam-finder "
                     "VORONOI|GRAPHCUT_COLOR|GRAPHCUT_COLOR_GRAD|DP_COLOR|DP_COLOR_GRAD|NONE] [--projection "
                     "Perspective|Equirectangular|Cylindrical] [--sync-threshold-ms 33] [--panorama-scale 1 (1-4)] [--iou 0.25] [--lifespan 60] "
                     "[--labels person ...] [--output-dir recordings] [--no-record]\n"
                     "Every window is recorded to an MP4 file under --output-dir unless --no-record is given.\n"
                     "Keys: Q=quit\n";
        return argc > 1 && std::string(argv[1]) == "--help" ? 0 : 1;
    }
    constexpr int FPS = 30;
    constexpr int PREVIEW_WIDTH = 640, PREVIEW_HEIGHT = 400, PANORAMA_WIDTH = 1280, PANORAMA_HEIGHT = 800;
    std::vector<std::string> identifiers;
    auto seamFinder = dai::node::Stitching::SeamFinder::VORONOI;
    auto projection = dai::CameraModel::Cylindrical;
    auto syncThreshold = std::chrono::milliseconds(1000 / FPS);
    int panoramaScale = 1;
    float iou = .25f;
    int lifespan = 60;
    std::vector<std::string> labels;
    std::filesystem::path outputDir = "recordings";
    bool record = true;
    for(int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        if(arg == "--seam-finder") {
            if(++i == argc) throw std::invalid_argument("--seam-finder needs a method");
            const std::string value = argv[i];
            using SeamFinder = dai::node::Stitching::SeamFinder;
            if(value == "VORONOI")
                seamFinder = SeamFinder::VORONOI;
            else if(value == "GRAPHCUT_COLOR")
                seamFinder = SeamFinder::GRAPHCUT_COLOR;
            else if(value == "GRAPHCUT_COLOR_GRAD")
                seamFinder = SeamFinder::GRAPHCUT_COLOR_GRAD;
            else if(value == "DP_COLOR")
                seamFinder = SeamFinder::DP_COLOR;
            else if(value == "DP_COLOR_GRAD")
                seamFinder = SeamFinder::DP_COLOR_GRAD;
            else if(value == "NONE")
                seamFinder = SeamFinder::NONE;
            else
                throw std::invalid_argument("Unknown seam finder: " + value);
            continue;
        }
        if(arg == "--no-record") {
            record = false;
            continue;
        }
        if(arg == "--output-dir") {
            if(++i == argc) throw std::invalid_argument("--output-dir needs a folder");
            outputDir = argv[i];
            continue;
        }
        if(arg == "--labels") {
            while(i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) labels.emplace_back(argv[++i]);
            if(labels.empty()) throw std::invalid_argument("--labels needs at least one class name");
            continue;
        }
        if(arg == "--panorama-scale") {
            if(++i == argc) throw std::invalid_argument("--panorama-scale needs a value");
            panoramaScale = std::stoi(argv[i]);
            if(panoramaScale < 1 || panoramaScale > 4) throw std::invalid_argument("Panorama scale must be between 1 and 4");
            continue;
        }
        if(arg == "--sync-threshold-ms") {
            if(++i == argc) throw std::invalid_argument("--sync-threshold-ms needs a value");
            const auto value = std::stoll(argv[i]);
            if(value <= 0 || value > 1000 / FPS)
                throw std::invalid_argument("Sync threshold must be positive and at most one frame period (33.3 ms at 30 FPS)");
            syncThreshold = std::chrono::milliseconds(value);
            continue;
        }
        if(arg == "--iou") {
            if(++i == argc) throw std::invalid_argument("--iou needs a value");
            iou = std::stof(argv[i]);
            continue;
        }
        if(arg == "--lifespan") {
            if(++i == argc) throw std::invalid_argument("--lifespan needs a value");
            lifespan = std::stoi(argv[i]);
            if(lifespan < 1) throw std::invalid_argument("Lifespan must be at least one frame");
            continue;
        }
        if(arg == "--projection") {
            if(++i == argc) throw std::invalid_argument("--projection needs a camera model");
            const std::string value = argv[i];
            if(value == "Perspective")
                projection = dai::CameraModel::Perspective;
            else if(value == "Equirectangular")
                projection = dai::CameraModel::Equirectangular;
            else if(value == "Cylindrical")
                projection = dai::CameraModel::Cylindrical;
            else
                throw std::invalid_argument("Unknown panorama projection: " + value);
            continue;
        }
        identifiers.push_back(arg);
    }
    if(identifiers.size() < 2) throw std::invalid_argument("At least two devices are required");
    if(labels.empty()) labels = {"person"};
    dai::Pipeline pipeline(false);
    pipeline.setMultiDeviceCalibration(dai::beta::MultiDeviceCalibrationHandler(std::filesystem::path(argv[1])).getGraph());
    auto sync = pipeline.create<dai::node::Sync>();
    sync->setRunOnHost(true);
    sync->setSyncThreshold(syncThreshold);
    auto demux = pipeline.create<dai::node::MessageDemux>();
    demux->setRunOnHost(true);
    sync->out.link(demux->input);
    auto filter = pipeline.create<dai::node::ImgDetectionsFilter>();
    filter->initialConfig->setConfidenceRange(.5f);
    filter->initialConfig->overlapMode = dai::ImgDetectionsFilterConfig::OverlapMode::NMS;
    filter->initialConfig->overlapIouThreshold = iou;
    bool labelsResolved = false;
    // No tracker frame: the tracker runs on the host in the panorama, the frame of the merged detections.
    auto tracker = pipeline.create<dai::node::ObjectTracker>();
    tracker->setTrackerIdAssignmentPolicy(dai::TrackerIdAssignmentPolicy::UNIQUE_ID);
    tracker->setTrackletMaxLifespan(static_cast<uint32_t>(lifespan));
    filter->out.link(tracker->inputDetections);
    std::vector<dai::Node::Output*> views;
    std::vector<std::pair<std::string, std::shared_ptr<dai::MessageQueue>>> displayQueues;
    displayQueues.reserve(identifiers.size() + 1);
    for(const auto& identifier : identifiers) {
        auto device = pipeline.addDevice(dai::DeviceInfo(identifier));
        auto camera = pipeline.createForDevice<dai::node::Camera>(device)->build(dai::CameraBoardSocket::CAM_A, std::nullopt, FPS);
        dai::NNModelDescription model;
        model.model = argv[2];
        model.platform = device->getPlatformAsString();
        auto network = pipeline.createForDevice<dai::node::DetectionNetwork>(device)->build(camera, model, FPS);
        if(!labelsResolved) {
            // All cameras share label IDs: resolve the class names once and merge only those labels.
            const auto classes = network->getClasses().value_or(std::vector<std::string>{});
            std::vector<std::uint32_t> labelIds;
            for(const auto& name : labels) {
                const auto found = std::find(classes.begin(), classes.end(), name);
                if(found == classes.end()) throw std::invalid_argument("Label " + name + " is not a class of " + argv[2]);
                labelIds.push_back(static_cast<std::uint32_t>(std::distance(classes.begin(), found)));
            }
            filter->initialConfig->labelsToKeep = labelIds;
            labelsResolved = true;
        }
        const auto key = "cam" + std::to_string(views.size());
        network->out.link(sync->inputs[key]);
        demux->outputs[key].setPossibleDatatypes({{dai::DatatypeEnum::ImgDetections, false}});
        demux->outputs[key].link(filter->inputs[key]);
        // Share one NV12 transfer between stitching and preview.
        auto view = camera->requestOutput({640 * panoramaScale, 400 * panoramaScale}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, FPS, true);
        // Pair the camera view with the tracklets of the same capture by host timestamp.
        auto cameraDisplay = pipeline.create<dai::node::Sync>();
        cameraDisplay->setRunOnHost(true);
        cameraDisplay->setSyncThreshold(syncThreshold);
        view->link(cameraDisplay->inputs["image"]);
        tracker->out.link(cameraDisplay->inputs["tracklets"]);
        displayQueues.emplace_back("Camera " + std::to_string(views.size()) + ": " + identifier, cameraDisplay->out.createOutputQueue(1, false));
        views.push_back(view);
    }
    auto stitching = pipeline.create<dai::node::Stitching>()->build(views);
    stitching->setMode(dai::node::Stitching::Mode::PANORAMA);
    stitching->setUseInputCalibration(true);
    stitching->setSeamFinder(seamFinder);
    stitching->setCameraModel(projection);
    stitching->setMaxPanoramaSize(1600 * panoramaScale, 800 * panoramaScale);
    stitching->setSyncThreshold(syncThreshold);
    // The panorama is the common reference of the merged detections; its masks reject boxes outside their camera's part of it.
    stitching->out.link(filter->inputReference);
    for(size_t i = 0; i < views.size(); ++i) {
        stitching->outSourceMasks["input" + std::to_string(i)].link(filter->inputSourceMasks["cam" + std::to_string(i)]);
    }
    auto display = pipeline.create<dai::node::Sync>();
    display->setRunOnHost(true);
    display->setSyncThreshold(syncThreshold);
    stitching->out.link(display->inputs["image"]);
    tracker->out.link(display->inputs["tracklets"]);
    const std::string windowName = "Multi-device tracking";
    displayQueues.emplace_back(windowName, display->out.createOutputQueue(1, false));
    for(const auto& [viewName, queue] : displayQueues) {
        const bool isPanorama = viewName == windowName;
        cv::namedWindow(viewName, cv::WINDOW_NORMAL);
        cv::resizeWindow(viewName, isPanorama ? PANORAMA_WIDTH : PREVIEW_WIDTH, isPanorama ? PANORAMA_HEIGHT : PREVIEW_HEIGHT);
    }
    std::map<std::string, cv::VideoWriter> recordings;
    std::string recordingPrefix;
    if(record) {
        std::filesystem::create_directories(outputDir);
        const auto now = std::time(nullptr);
        char stamp[32];
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
        recordingPrefix = (outputDir / ("multi_device_tracking_" + std::string(stamp))).string();
    }
    pipeline.start();
    while(pipeline.isRunning()) {
        for(const auto& [viewName, queue] : displayQueues) {
            auto group = queue->tryGet<dai::MessageGroup>();
            if(!group) continue;
            const auto image = group->get<dai::ImgFrame>("image");
            auto frame = image->getCvFrame();
            auto tracklets = group->get<dai::Tracklets>("tracklets");
            if(viewName == windowName) {
                const double scale = std::min(static_cast<double>(PANORAMA_WIDTH) / frame.cols, static_cast<double>(PANORAMA_HEIGHT) / frame.rows);
                cv::resize(frame, frame, cv::Size(cvRound(frame.cols * scale), cvRound(frame.rows * scale)), 0, 0, cv::INTER_AREA);
            } else {
                // Tracklets live in the panorama; remap them into this camera view.
                tracklets = std::make_shared<dai::Tracklets>(tracklets->transformTo(image->getTransformation()));
                cv::resize(frame, frame, cv::Size(PREVIEW_WIDTH, PREVIEW_HEIGHT), 0, 0, cv::INTER_AREA);
            }
            drawTracklets(frame, *tracklets);
            if(record) {
                auto& writer = recordings[viewName];
                if(!writer.isOpened()) {
                    // The file takes the size of the first frame of its window.
                    std::string window = viewName.substr(0, viewName.find(':'));
                    window.erase(std::remove(window.begin(), window.end(), ' '), window.end());
                    std::transform(window.begin(), window.end(), window.begin(), [](unsigned char c) { return std::tolower(c); });
                    const auto path = recordingPrefix + "_" + window + ".mp4";
                    if(!writer.open(path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), FPS, frame.size()))
                        throw std::runtime_error("Cannot create the recording " + path);
                    std::cout << "Recording " << viewName << " to " << path << "\n";
                }
                writer.write(frame);
            }
            cv::imshow(viewName, frame);
        }
        const int key = cv::waitKey(1) & 0xFF;
        if(key == 'q' || key == 'Q') break;
    }
    pipeline.stop();
    for(auto& [viewName, writer] : recordings) writer.release();
    cv::destroyAllWindows();
}
