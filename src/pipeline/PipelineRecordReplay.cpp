#include <algorithm>
#include <cctype>
#include <chrono>
#include <ctime>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "depthai/pipeline/node/host/Record.hpp"
#include "pipeline/PipelineImpl.hpp"
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "depthai/pipeline/node/host/Replay.hpp"
#endif
#include "pipeline/node/host/ReplayPrepare.hpp"
#include "utility/Compression.hpp"
#include "utility/Environment.hpp"
#include "utility/HolisticRecordReplay.hpp"
#include "utility/Logging.hpp"
#include "utility/Platform.hpp"
#include "utility/RecordReplayImpl.hpp"
#include "utility/RecordingStoreInternal.hpp"
#include "utility/Serialization.hpp"

namespace dai {

namespace {

std::optional<HolisticReplayOnEnd> requestedHolisticOnEnd(bool fromApi, const std::optional<HolisticReplayOnEnd>& apiOnEnd) {
    if(fromApi) return apiOnEnd;
    const auto text = utility::getEnvAs<std::string>("DEPTHAI_REPLAY_ON_END", "", false);
    if(text.empty()) return std::nullopt;
    try {
        return holisticReplayOnEndFromString(text);
    } catch(const std::invalid_argument& error) {
        throw std::runtime_error(std::string("DEPTHAI_REPLAY_ON_END ") + error.what());
    }
}

}  // namespace

void PipelineImpl::enableHolisticRecord(const RecordConfig& config) {
    if(isRunning()) {
        throw std::runtime_error("Cannot enable record while pipeline is running");
    }
    if(enableHolisticRecordReplay && recordConfig.state == RecordConfig::RecordReplayState::REPLAY) {
        throw std::runtime_error("Cannot enable record while replay is enabled");
    }
    std::string directoryFailure;
    if(!utility::ensureRecordDirectory(config.outputDir, directoryFailure)) {
        throw std::runtime_error("Record output directory does not exist or is invalid: " + directoryFailure);
    }
    recordConfig = config;
    recordConfig.state = RecordConfig::RecordReplayState::RECORD;
    enableHolisticRecordReplay = true;
}

void PipelineImpl::enableHolisticReplay(const std::string& pathToRecording, std::optional<HolisticReplayOnEnd> onEnd) {
    if(isRunning()) {
        throw std::runtime_error("Cannot enable replay while pipeline is running");
    }
    if(enableHolisticRecordReplay && recordConfig.state == RecordConfig::RecordReplayState::RECORD) {
        throw std::runtime_error("Cannot enable replay while record is enabled");
    }
    if(!platform::checkPathExists(pathToRecording, false)) {
        throw std::runtime_error("Replay file does not exist or is invalid");
    }
    recordConfig.outputDir = pathToRecording;
    recordConfig.state = RecordConfig::RecordReplayState::REPLAY;
    holisticReplayOnEnd = onEnd;
    enableHolisticRecordReplay = true;
    mockDefaultDeviceCameraFeatures(pathToRecording);
}

bool PipelineImpl::isHolisticRecordEnabled() const {
    auto envPath = utility::getEnvAs<std::string>("DEPTHAI_RECORD", "");
    return recordConfig.state == RecordConfig::RecordReplayState::RECORD || (!isBuilt() && !envPath.empty() && platform::checkPathExists(envPath, true));
}

bool PipelineImpl::isHolisticReplayEnabled() const {
    auto envPath = utility::getEnvAs<std::string>("DEPTHAI_REPLAY", "");
    return recordConfig.state == RecordConfig::RecordReplayState::REPLAY || (!isBuilt() && !envPath.empty() && platform::checkPathExists(envPath, false));
}

void PipelineImpl::mockDefaultDeviceCameraFeatures(const std::filesystem::path& replayPath) {
    if(defaultDevice != nullptr) defaultDevice->mockCameraFeatures(replayPath);
}

void PipelineImpl::setupHolisticRecordAndReplay() {
    if(!buildingOnHost || !defaultDevice) return;

    constexpr bool kBypassEnvCacheForEnvGuard = false;
    auto recordPath = std::filesystem::path(utility::getEnvAs<std::string>("DEPTHAI_RECORD", "", kBypassEnvCacheForEnvGuard));
    auto replayPath = std::filesystem::path(utility::getEnvAs<std::string>("DEPTHAI_REPLAY", "", kBypassEnvCacheForEnvGuard));

    if((enableHolisticRecordReplay || !recordPath.empty() || !replayPath.empty()) && getAllAssignedDevices().size() > 1) {
        throw std::runtime_error("Holistic record/replay is not supported with multiple devices yet");
    }

    const auto devicePlatform = defaultDevice->getDeviceInfo().platform;
    if(devicePlatform == XLinkPlatform_t::X_LINK_MYRIAD_2 || devicePlatform == XLinkPlatform_t::X_LINK_MYRIAD_X
       || devicePlatform == XLinkPlatform_t::X_LINK_RVC4) {
        const bool replayRequestedByApi = enableHolisticRecordReplay && recordConfig.state == RecordConfig::RecordReplayState::REPLAY;
        try {
#ifdef DEPTHAI_MERGED_TARGET
            const auto replayFailed = [&](const char* warning) {
                if(replayRequestedByApi) throw std::runtime_error(warning);
                Logging::getInstance().logger.warn(warning);
            };
            if(enableHolisticRecordReplay) {
                switch(recordConfig.state) {
                    case RecordConfig::RecordReplayState::RECORD:
                        recordPath = recordConfig.outputDir;
                        replayPath = "";
                        break;
                    case RecordConfig::RecordReplayState::REPLAY:
                        recordPath = "";
                        replayPath = recordConfig.outputDir;
                        break;
                    case RecordConfig::RecordReplayState::NONE:
                        enableHolisticRecordReplay = false;
                        break;
                }
            }

            defaultDeviceId = defaultDevice->getDeviceInfo().getDeviceId();
            const bool isRvc2 = devicePlatform == XLinkPlatform_t::X_LINK_MYRIAD_2 || devicePlatform == XLinkPlatform_t::X_LINK_MYRIAD_X;

            if(!recordPath.empty() && !replayPath.empty()) {
                Logging::getInstance().logger.warn("Both DEPTHAI_RECORD and DEPTHAI_REPLAY are set. Record and replay disabled.");
            } else if(!recordPath.empty()) {
                if(enableHolisticRecordReplay || utility::checkRecordConfig(recordPath, recordConfig)) {
                    if(platform::checkWritePermissions(recordPath)) {
                        if(utility::setupHolisticRecord(Pipeline(shared_from_this()), defaultDeviceId, recordConfig, recordReplayFilenames, isRvc2)) {
                            recordConfig.state = RecordConfig::RecordReplayState::RECORD;
                            Logging::getInstance().logger.info("Record enabled.");
                        } else {
                            Logging::getInstance().logger.warn("Could not set up holistic record. Record and replay disabled.");
                        }
                    } else {
                        Logging::getInstance().logger.warn("DEPTHAI_RECORD path does not have write permissions. Record disabled.");
                    }
                } else {
                    Logging::getInstance().logger.warn("Could not successfully parse DEPTHAI_RECORD. Record disabled.");
                }
            } else if(!replayPath.empty()) {
                if(platform::checkPathExists(replayPath)) {
                    const auto onEnd = requestedHolisticOnEnd(enableHolisticRecordReplay, holisticReplayOnEnd);
                    mockDefaultDeviceCameraFeatures(replayPath);
                    if(utility::setupHolisticReplay(Pipeline(shared_from_this()), replayPath, defaultDeviceId, recordConfig, replayScratch, isRvc2, onEnd)) {
                        recordConfig.state = RecordConfig::RecordReplayState::REPLAY;
                        Logging::getInstance().logger.info("Replay enabled.");
                    } else {
                        replayFailed("Could not set up holistic replay. Record and replay disabled.");
                    }
                } else {
                    replayFailed(replayRequestedByApi ? "Replay path does not exist or is invalid."
                                                      : "DEPTHAI_REPLAY path does not exist or is invalid. Replay disabled.");
                }
            }
#else
            recordConfig.state = RecordConfig::RecordReplayState::NONE;
            if(!recordPath.empty() || !replayPath.empty()) {
                Logging::getInstance().logger.warn("Merged target is required to use holistic record/replay.");
            }
#endif
        } catch(std::runtime_error& e) {
            if(replayRequestedByApi) {
                throw std::runtime_error("Holistic replay of " + recordConfig.outputDir.string() + " cannot start: " + e.what());
            }
            Logging::getInstance().logger.warn("Could not set up record / replay: {}", e.what());
        }
    } else if(enableHolisticRecordReplay || !recordPath.empty() || !replayPath.empty()) {
        throw std::runtime_error("Holistic record/replay is only supported on RVC2 and RVC4 devices.");
    }
}

bool PipelineImpl::packHolisticRecording() {
    if(!buildingOnHost) return false;
    if(holisticRecordPacked) return true;
    if(recordConfig.state != RecordConfig::RecordReplayState::RECORD) return false;
    if(recordTransferFailed) {
        std::string recordingName = "recording";
        const auto found = recordReplayFilenames.find("holistic_recording");
        if(found != recordReplayFilenames.end()) recordingName = found->second.filename().string();
        Logging::getInstance().logger.error("Record download of {} failed: archive was not created", recordingName);
        return false;
    }

    std::vector<std::filesystem::path> filenames;
    std::vector<std::string> outFiles;
    const auto addIfExists = [&](const std::filesystem::path& path, const std::string& nameInArchive) {
        std::error_code error;
        if(!std::filesystem::is_regular_file(path, error)) return;
        filenames.push_back(path);
        outFiles.push_back(nameInArchive);
    };
    const auto addNamed = [&](const std::string& key, const std::string& nameInArchive) {
        const auto found = recordReplayFilenames.find(key);
        if(found != recordReplayFilenames.end()) addIfExists(found->second, nameInArchive);
    };

    const auto holistic = recordReplayFilenames.find("holistic_recording");
    if(holistic != recordReplayFilenames.end() && std::filesystem::is_directory(holistic->second)) {
        for(const auto& entry : std::filesystem::recursive_directory_iterator(holistic->second)) {
            if(!entry.is_regular_file()) continue;
            const auto filename = entry.path().filename().string();
            if(!filename.empty() && filename.front() == '.') continue;
            const auto relative = std::filesystem::relative(entry.path(), holistic->second).generic_string();
            addIfExists(entry.path(), relative);
        }
        addNamed("record_config", "record_config.json");
        addNamed("camera_info", "camera_info.json");
        for(const auto& entry : recordReplayFilenames) {
            if(entry.first == "record_config" || entry.first == "camera_info" || entry.first == "holistic_recording") continue;
            if(entry.first.empty() || entry.first[0] != 'b') continue;
            const auto nodeName = entry.first.size() > 2 ? entry.first.substr(2) : entry.first;
            addIfExists(std::filesystem::path(entry.second).concat(".mcap"), nodeName + ".mcap");
        }
    } else {
        addNamed("record_config", "record_config.json");
        addNamed("camera_info", "camera_info.json");
        for(const auto& entry : recordReplayFilenames) {
            if(entry.first == "record_config" || entry.first == "camera_info" || entry.first == "holistic_recording") continue;
            if(entry.first.size() < 2) continue;
            const auto nodeName = entry.first.substr(2);
            addIfExists(std::filesystem::path(entry.second).concat(".mcap"), nodeName + ".mcap");
            if(entry.first[0] == 'v') {
                const auto extension = recordConfig.videoEncoding.enabled ? ".mp4" : ".avi";
                addIfExists(std::filesystem::path(entry.second).concat(extension), nodeName + extension);
            }
        }
    }

    Logging::getInstance().logger.info("Record: Creating tar.gz file with {} files", filenames.size());
    try {
        const auto now = std::chrono::system_clock::now();
        const std::time_t time = std::chrono::system_clock::to_time_t(now);
        std::tm local{};
#if defined(_WIN32)
        localtime_s(&local, &time);
#else
        localtime_r(&time, &local);
#endif
        std::ostringstream stamp;
        stamp << std::put_time(&local, "%Y-%m-%d_%H-%M-%S");
        utility::archiveFilesCompressed(platform::joinPaths(recordConfig.outputDir, "recording_" + stamp.str() + ".tar.gz"), filenames, outFiles);
    } catch(const std::exception& ex) {
        Logging::getInstance().logger.error("Record: Failed to create tar file: {}", ex.what());
        return false;
    }

    holisticRecordPacked = true;
    Logging::getInstance().logger.info("Record and Replay: Removing temporary files");
    for(const auto& entry : recordReplayFilenames) {
        std::error_code error;
        if(entry.first == "holistic_recording") {
            std::filesystem::remove_all(entry.second, error);
        } else if(entry.first == "record_config" || entry.first == "camera_info") {
            std::filesystem::remove(entry.second, error);
        } else {
            std::filesystem::remove(std::filesystem::path(entry.second).concat(".mcap"), error);
            std::filesystem::remove(std::filesystem::path(entry.second).concat(recordConfig.videoEncoding.enabled ? ".mp4" : ".avi"), error);
        }
    }
    return true;
}

void PipelineImpl::finishHolisticRecordAndReplay() {
    if(!buildingOnHost) return;
    if(recordConfig.state == RecordConfig::RecordReplayState::RECORD) {
        packHolisticRecording();
    }
    if(!replayScratch.empty()) {
        releaseHostReplayNodes();
        Logging::getInstance().logger.info("Record and Replay: Removing temporary files");
        std::error_code error;
        std::filesystem::remove_all(replayScratch, error);
        if(error) Logging::getInstance().logger.warn("Could not remove {}: {}", replayScratch, error.message());
    }
    recordConfig.state = RecordConfig::RecordReplayState::NONE;
}

void PipelineImpl::mirrorDeviceReplayRunning(bool active) {
    if(!buildingOnHost) return;
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) continue;
        const bool replay =
            std::dynamic_pointer_cast<node::ReplayVideo>(node) != nullptr || std::dynamic_pointer_cast<node::ReplayMetadataOnly>(node) != nullptr;
        if(!replay) continue;
        auto threaded = std::dynamic_pointer_cast<ThreadedNode>(node);
        if(threaded == nullptr) continue;
        threaded->running = active;
    }
#else
    (void)active;
#endif
}

void PipelineImpl::releaseDeviceReplayNodes() {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) continue;
        if(auto video = std::dynamic_pointer_cast<node::ReplayVideo>(node)) video->releaseAfterStop();
        if(auto metadata = std::dynamic_pointer_cast<node::ReplayMetadataOnly>(node)) metadata->releaseAfterStop();
    }
#endif
}

void PipelineImpl::releaseHostReplayNodes() {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    for(const auto& node : getAllNodes()) {
        if(!node->runOnHost()) continue;
        if(auto video = std::dynamic_pointer_cast<node::ReplayVideo>(node)) video->releaseAfterStop();
        if(auto metadata = std::dynamic_pointer_cast<node::ReplayMetadataOnly>(node)) metadata->releaseAfterStop();
    }
#endif
}

void PipelineImpl::transferRecordings(Device* onlyDevice) {
    std::lock_guard<std::mutex> transferLock(recordTransferMtx);
#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT) || defined(DEPTHAI_CORE_RECORD_SUPPORT)
    struct Group {
        std::shared_ptr<Device> device;
        std::string name;
        fs::path outputDirectory;
        bool transfer = false;
        bool keep = false;
        bool anyLegacy = false;
        bool anyNew = false;
        std::vector<std::shared_ptr<node::RecordVideo>> nodes;
    };
    std::vector<Group> groups;
    std::string holisticName;
    if(const auto found = recordReplayFilenames.find("holistic_recording"); found != recordReplayFilenames.end()) {
        holisticName = found->second.filename().string();
    }
    const auto markHolistic = [&](const std::string& name) {
        if(!holisticName.empty() && name == holisticName) recordTransferFailed = true;
    };
    for(const auto& node : getAllNodes()) {
        const auto record = std::dynamic_pointer_cast<node::RecordVideo>(node);
        if(record == nullptr || record->runOnHost()) continue;
        auto device = record->getDevice();
        if(device == nullptr) continue;
        Group* group = nullptr;
        for(auto& candidate : groups) {
            if(candidate.device == device && candidate.name == record->getRecordingName()) {
                group = &candidate;
                break;
            }
        }
        if(group == nullptr) {
            groups.push_back(Group{});
            group = &groups.back();
            group->device = std::move(device);
            group->name = record->getRecordingName();
            group->outputDirectory = record->getOutputDirectory();
        }
        group->nodes.push_back(record);
        group->transfer = group->transfer || record->getTransferToHost();
        group->keep = group->keep || record->getKeepOnDevice();
        if(record->isLegacyLayout()) {
            group->anyLegacy = true;
        } else {
            group->anyNew = true;
        }
    }

    std::unordered_set<Device*> prepared;
    std::unordered_set<Device*> prepareFailed;
    std::unordered_map<Device*, std::vector<std::tuple<std::int64_t, std::vector<std::uint8_t>>>> finalStatuses;
    for(auto& group : groups) {
        if(onlyDevice != nullptr && group.device.get() != onlyDevice) continue;
        if(group.name.empty()) continue;
        bool copied = false;
        bool removed = false;
        if(const auto devicePulls = pulledRecordings.find(group.device.get()); devicePulls != pulledRecordings.end()) {
            if(const auto pull = devicePulls->second.find(group.name); pull != devicePulls->second.end()) {
                copied = pull->second.copied;
                removed = pull->second.removed;
            }
        }
        if(copied && (group.keep || removed)) continue;
        DeviceState state = DeviceState::RUNNING;
        try {
            state = group.device->getDeviceState();
        } catch(const std::exception&) {
            state = DeviceState::RUNNING;
        }
        if(state == DeviceState::DISCONNECTED || state == DeviceState::FAILED) {
            Logging::getInstance().logger.error("Record download of {} skipped: device disconnected", group.name);
            markHolistic(group.name);
            continue;
        }
        if(prepared.insert(group.device.get()).second) {
            try {
                finalStatuses[group.device.get()] = group.device->prepareRecordingDownloadWithStatus();
            } catch(const std::exception& ex) {
                prepareFailed.insert(group.device.get());
                Logging::getInstance().logger.error("Record download of {} failed: {}", group.name, ex.what());
                markHolistic(group.name);
                continue;
            }
        } else if(prepareFailed.count(group.device.get()) != 0) {
            Logging::getInstance().logger.error("Record download of {} failed: prepare failed", group.name);
            markHolistic(group.name);
            continue;
        }
        for(const auto& snapshot : finalStatuses[group.device.get()]) {
            if(std::get<1>(snapshot).empty()) continue;
            for(const auto& record : group.nodes) {
                if(record->id != std::get<0>(snapshot)) continue;
                RecordStatus finalStatus;
                utility::deserialize(std::get<1>(snapshot), finalStatus);
                std::lock_guard<std::mutex> lock(record->statusMutex);
                if(!record->lastStatus || finalStatus.getSequenceNum() > record->lastStatus->getSequenceNum()) record->lastStatus = std::move(finalStatus);
            }
        }
        if(!group.transfer) continue;
        try {
            if(!copied) {
                if(group.anyLegacy && !group.anyNew) {
                    const auto tempRoot =
                        fs::temp_directory_path() / ("dai-record-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
                    std::filesystem::create_directories(tempRoot);
                    bool videoMissing = false;
                    try {
                        group.device->downloadRecording(group.name, tempRoot);
                        const auto downloaded = tempRoot / group.name;
                        std::unordered_set<std::string> placedVideos;
                        for(const auto& record : group.nodes) {
                            const auto video = record->getRecordVideoFile();
                            const auto metadata = record->getRecordMetadataFile();
                            const auto stem = video.empty() ? metadata.stem().string() : video.stem().string();
                            if(!std::filesystem::exists(downloaded)) continue;
                            for(const auto& entry : std::filesystem::recursive_directory_iterator(downloaded)) {
                                if(!entry.is_regular_file()) continue;
                                const auto filename = entry.path().filename().string();
                                if(!filename.empty() && filename.front() == '.') continue;
                                const auto fileStem = entry.path().stem().string();
                                int segment = -1;
                                if(fileStem == stem) {
                                    segment = 0;
                                } else {
                                    const auto prefix = stem + "_s";
                                    if(fileStem.rfind(prefix, 0) == 0) {
                                        const auto suffix = fileStem.substr(prefix.size());
                                        const bool digits = !suffix.empty() && std::all_of(suffix.begin(), suffix.end(), [](unsigned char character) {
                                            return std::isdigit(character) != 0;
                                        });
                                        if(digits) segment = std::stoi(suffix);
                                    }
                                }
                                if(segment < 0) continue;
                                fs::path destination;
                                if(!video.empty() && entry.path().extension() == video.extension()) {
                                    destination = pathWithSegment(video, segment);
                                } else if(!metadata.empty() && entry.path().extension() == metadata.extension()) {
                                    destination = pathWithSegment(metadata, segment);
                                }
                                if(destination.empty()) continue;
                                std::filesystem::create_directories(destination.parent_path());
                                std::filesystem::copy_file(entry.path(), destination, std::filesystem::copy_options::overwrite_existing);
                                if(!video.empty() && destination == pathWithSegment(video, segment)) placedVideos.insert(video.generic_string());
                            }
                        }
                        for(const auto& record : group.nodes) {
                            const auto video = record->getRecordVideoFile();
                            if(video.empty() || placedVideos.count(video.generic_string()) != 0) continue;
                            videoMissing = true;
                            Logging::getInstance().logger.error("Record download of {} failed: requested video {} was not copied", group.name, video.string());
                        }
                    } catch(...) {
                        std::error_code removeError;
                        std::filesystem::remove_all(tempRoot, removeError);
                        throw;
                    }
                    std::error_code removeError;
                    std::filesystem::remove_all(tempRoot, removeError);
                    const bool keepDeviceCopyForLaterRetry = videoMissing;
                    if(keepDeviceCopyForLaterRetry) continue;
                } else {
                    group.device->downloadRecording(group.name, group.outputDirectory);
                }
                pulledRecordings[group.device.get()][group.name].copied = true;
            }
            if(!group.keep) {
                try {
                    group.device->deleteRecording(group.name);
                } catch(const std::exception& ex) {
                    if(std::string_view(ex.what()).find("Record recording does not exist") == std::string_view::npos) throw;
                }
                pulledRecordings[group.device.get()][group.name].removed = true;
            }
        } catch(const std::exception& ex) {
            Logging::getInstance().logger.error("Record download of {} failed: {}", group.name, ex.what());
            markHolistic(group.name);
        }
    }
#else
    (void)onlyDevice;
#endif
}

bool PipelineImpl::deviceRecordingsTransferred(const Device* device) {
    std::lock_guard<std::mutex> transferLock(recordTransferMtx);
#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT) || defined(DEPTHAI_CORE_RECORD_SUPPORT)
    struct PullNeed {
        bool transfer = false;
        bool keep = false;
    };
    std::unordered_map<std::string, PullNeed> needs;
    for(const auto& node : getAllNodes()) {
        const auto record = std::dynamic_pointer_cast<node::RecordVideo>(node);
        if(record == nullptr || record->runOnHost()) continue;
        const auto recordDevice = record->getDevice();
        if(recordDevice == nullptr || recordDevice.get() != device) continue;
        const auto name = record->getRecordingName();
        if(name.empty()) continue;
        auto& need = needs[name];
        need.transfer = need.transfer || record->getTransferToHost();
        need.keep = need.keep || record->getKeepOnDevice();
    }
    const auto devicePulls = pulledRecordings.find(device);
    for(const auto& entry : needs) {
        if(!entry.second.transfer) continue;
        bool copied = false;
        bool removed = false;
        if(devicePulls != pulledRecordings.end()) {
            if(const auto pull = devicePulls->second.find(entry.first); pull != devicePulls->second.end()) {
                copied = pull->second.copied;
                removed = pull->second.removed;
            }
        }
        if(!copied || !(entry.second.keep || removed)) return false;
    }
    return true;
#else
    (void)device;
    return true;
#endif
}

namespace node {
namespace {
thread_local std::function<void()> currentInterruptCheck;
}  // namespace

ScopedInterruptCheck::ScopedInterruptCheck(std::function<void()> check) : previous(std::exchange(currentInterruptCheck, std::move(check))) {}

ScopedInterruptCheck::~ScopedInterruptCheck() {
    currentInterruptCheck = std::move(previous);
}

void checkInterrupt() {
    if(currentInterruptCheck) currentInterruptCheck();
}

}  // namespace node

}  // namespace dai
