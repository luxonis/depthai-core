#include "depthai/utility/EventsManager.hpp"

#include <openssl/sha.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "utility/ImgFrameView.hpp"

namespace {
std::string generateLocalID(int64_t timestamp) {
    static std::atomic<uint64_t> counter{0};
    std::ostringstream oss;
    oss << timestamp << "_" << std::setw(6) << std::setfill('0') << counter++;
    return oss.str();
}

const std::unordered_map<std::string, std::string> extensionToMimeTypeMap = {
    {".html", "text/html"},
    {".css", "text/css"},
    {".js", "application/javascript"},
    {".png", "image/png"},
    {".jpg", "image/jpeg"},
    {".jpeg", "image/jpeg"},
    {".gif", "image/gif"},
    {".webp", "image/webp"},
    {".bmp", "image/bmp"},
    {".tiff", "image/tiff"},
    {".svg", "image/svg+xml"},
    {".json", "application/json"},
    {".txt", "text/plain"},
    {".annotation", "application/x-protobuf; proto=SnapAnnotation"},
    {"", "application/octet-stream"},
};

const std::unordered_map<std::string, std::string> mimeTypeToExtensionMap = {
    {"text/html", ".html"},
    {"text/css", ".css"},
    {"application/javascript", ".js"},
    {"image/png", ".png"},
    {"image/jpeg", ".jpg"},
    {"image/gif", ".gif"},
    {"image/webp", ".webp"},
    {"image/bmp", ".bmp"},
    {"image/tiff", ".tiff"},
    {"image/svg+xml", ".svg"},
    {"application/json", ".json"},
    {"text/plain", ".txt"},
    {"application/x-protobuf; proto=SnapAnnotation", ".annotation"},
    {"application/octet-stream", ""},
};
}  // namespace

#include "Environment.hpp"
#include "Logging.hpp"
#include "cpr/cpr.h"
#include "depthai/device/DeviceBase.hpp"
#include "depthai/schemas/Event.pb.h"
namespace dai {

namespace utility {

namespace {

bool isCacheEntry(const std::filesystem::directory_entry& entry, const std::string& prefix, const std::string& eventFile) {
    std::error_code ec;
    return entry.is_directory(ec) && entry.path().filename().string().rfind(prefix, 0) == 0 && std::filesystem::is_regular_file(entry.path() / eventFile, ec);
}

std::string toPathComponent(const std::string& text) {
    std::string component;
    for(const unsigned char c : text) {
        if((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {  // %XX for the rest: valid on every OS
            component += static_cast<char>(c);
        } else {
            component += fmt::format("%{:02X}", c);
        }
    }
    return component;
}

std::string fromPathComponent(const std::string& component) {
    std::string text;
    for(std::size_t i = 0; i < component.size(); ++i) {
        if(component[i] == '%' && i + 2 < component.size() && std::isxdigit(static_cast<unsigned char>(component[i + 1])) != 0
           && std::isxdigit(static_cast<unsigned char>(component[i + 2])) != 0) {
            text += static_cast<char>(std::stoi(component.substr(i + 1, 2), nullptr, 16));
            i += 2;
        } else {
            text += component[i];
        }
    }
    return text;
}

std::optional<std::filesystem::path> createCacheEntry(const std::filesystem::path& directory, const std::string& name) {
    std::error_code ec;
    std::filesystem::path path = directory / name;
    for(int i = 1; !std::filesystem::create_directory(path, ec); ++i) {
        if(ec) {
            logger::error("Failed to create cache entry {}: {}", path.string(), ec.message());
            return std::nullopt;
        }
        path = directory / fmt::format("{}_{}", name, i);
    }
    return path;
}

bool createCacheDir(const std::filesystem::path& directory) {
    std::error_code ec;
    std::filesystem::create_directories(directory, ec);
    if(ec) {
        logger::error("Failed to create cache directory {}: {}. Dropping the data that is not cached", directory.string(), ec.message());
    }
    return !ec;
}

std::string makeCacheEntryId() {
    std::random_device device;
    return fmt::format("{:08x}{:08x}", device(), device());
}

void removeCacheEntry(const std::filesystem::path& entry) {
    std::error_code ec;
    std::filesystem::remove_all(entry, ec);
    if(ec) {
        logger::error("Failed to remove cached data {}: {}", entry.string(), ec.message());
    }
}

}  // namespace

template <typename T, typename... Args>
void addToFileData(std::vector<std::shared_ptr<FileData>>& container, Args&&... args) {
    try {
        container.emplace_back(std::make_shared<T>(std::forward<Args>(args)...));
    } catch(const std::exception& e) {
        logger::error("Failed to create FileData: {}", e.what());
    }
}

void FileGroup::addFile(std::string fileTag, std::string data, std::string mimeType) {
    addToFileData<dai::utility::FileData>(fileData, std::move(data), std::move(fileTag), std::move(mimeType));
}

void FileGroup::addFile(std::string fileTag, std::filesystem::path filePath) {
    addToFileData<dai::utility::FileData>(fileData, std::move(filePath), std::move(fileTag));
}

void FileGroup::addFile(const std::optional<std::string>& fileTag, const std::shared_ptr<ImgFrame>& imgFrame) {
    if(!imgFrame) {
        throw std::invalid_argument("FileGroup::addFile called with null ImgFrame");
    }
    std::string dataFileName = fileTag.value_or("Image");
    addToFileData<dai::utility::FileData>(fileData, imgFrame, std::move(dataFileName));
}

void FileGroup::addFile(const std::optional<std::string>& fileTag, const std::shared_ptr<EncodedFrame>& encodedFrame) {
    if(!encodedFrame) {
        throw std::invalid_argument("FileGroup::addFile called with null EncodedFrame");
    }
    std::string dataFileName = fileTag.value_or("Image");
    addToFileData<dai::utility::FileData>(fileData, encodedFrame, std::move(dataFileName));
}

void FileGroup::addFile(const std::optional<std::string>& fileTag, const std::shared_ptr<ImgDetections>& imgDetections) {
    if(!imgDetections) {
        throw std::invalid_argument("FileGroup::addFile called with null ImgDetections");
    }
    std::string dataFileName = fileTag.value_or("Detections");
    addToFileData<dai::utility::FileData>(fileData, imgDetections, std::move(dataFileName));
}

void FileGroup::addImageDetectionsPair(const std::optional<std::string>& fileTag,
                                       const std::shared_ptr<ImgFrame>& imgFrame,
                                       const std::shared_ptr<ImgDetections>& imgDetections) {
    if(!imgFrame) {
        throw std::invalid_argument("FileGroup::addImageDetectionsPair called with null ImgFrame");
    }
    if(!imgDetections) {
        throw std::invalid_argument("FileGroup::addImageDetectionsPair called with null ImgDetections");
    }
    std::string dataFileName = fileTag.value_or("ImageDetection");
    addToFileData<dai::utility::FileData>(fileData, imgFrame, dataFileName);
    addToFileData<dai::utility::FileData>(fileData, imgDetections, std::move(dataFileName));
}

void FileGroup::addImageDetectionsPair(const std::optional<std::string>& fileTag,
                                       const std::shared_ptr<EncodedFrame>& encodedFrame,
                                       const std::shared_ptr<ImgDetections>& imgDetections) {
    if(!encodedFrame) {
        throw std::invalid_argument("FileGroup::addImageDetectionsPair called with null EncodedFrame");
    }
    if(!imgDetections) {
        throw std::invalid_argument("FileGroup::addImageDetectionsPair called with null ImgDetections");
    }
    std::string dataFileName = fileTag.value_or("ImageDetection");
    addToFileData<dai::utility::FileData>(fileData, encodedFrame, dataFileName);
    addToFileData<dai::utility::FileData>(fileData, imgDetections, std::move(dataFileName));
}

std::string calculateSHA256Checksum(const std::string& data) {
    unsigned char digest[SHA256_DIGEST_LENGTH];
    SHA256(reinterpret_cast<const unsigned char*>(data.data()), data.size(), digest);

    std::ostringstream oss;
    for(int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
        oss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(digest[i]);
    }
    return oss.str();
}

FileData::FileData(std::string data, std::string fileTag, std::string mimeType)
    : mimeType(std::move(mimeType)),
      fileTag(std::move(fileTag)),
      data(std::move(data)),
      size(this->data.size()),
      checksum(calculateSHA256Checksum(this->data)),
      classification(proto::event::PrepareFileUploadClass::UNKNOWN_FILE) {}

FileData::FileData(std::filesystem::path filePath, std::string fileTag) : fileTag(std::move(fileTag)) {
    std::ifstream fileStream(filePath, std::ios::binary | std::ios::ate);
    if(!fileStream) {
        throw std::runtime_error("File: " + filePath.string() + " doesn't exist");
    }
    std::streamsize fileSize = fileStream.tellg();
    data.resize(static_cast<size_t>(fileSize));
    fileStream.seekg(0, std::ios::beg);
    fileStream.read(data.data(), fileSize);
    size = data.size();
    checksum = calculateSHA256Checksum(data);
    auto it = extensionToMimeTypeMap.find(filePath.extension().string());
    if(it != extensionToMimeTypeMap.end()) {
        mimeType = it->second;
    } else {
        mimeType = "application/octet-stream";
    }
    static const std::unordered_set<std::string> imageMimeTypes = {"image/jpeg", "image/png", "image/webp", "image/bmp", "image/tiff"};
    if(imageMimeTypes.find(mimeType) != imageMimeTypes.end()) {
        classification = proto::event::PrepareFileUploadClass::IMAGE_COLOR;
    } else if(mimeType == "application/x-protobuf; proto=SnapAnnotation") {
        classification = proto::event::PrepareFileUploadClass::ANNOTATION;
    } else {
        classification = proto::event::PrepareFileUploadClass::UNKNOWN_FILE;
    }
}

FileData::FileData(const std::shared_ptr<ImgFrame>& imgFrame, std::string fileTag)
    : mimeType("image/jpeg"), fileTag(std::move(fileTag)), classification(proto::event::PrepareFileUploadClass::IMAGE_COLOR) {
    std::vector<uchar> buffer;
    try {
        const cv::Mat cvFrame = utility::getCvFrameView(*imgFrame);
        if(!cv::imencode(".jpg", cvFrame, buffer)) {
            throw std::runtime_error("ImgFrame encoding failed");
        }
    } catch(const cv::Exception& e) {
        throw std::runtime_error(std::string("ImgFrame encoding failed due to OpenCV error: ") + e.what());
    }

    data.assign(reinterpret_cast<const char*>(buffer.data()), buffer.size());
    size = data.size();
    checksum = calculateSHA256Checksum(data);
}

FileData::FileData(const std::shared_ptr<EncodedFrame>& encodedFrame, std::string fileTag)
    : mimeType("image/jpeg"), fileTag(std::move(fileTag)), classification(proto::event::PrepareFileUploadClass::IMAGE_COLOR) {
    if(encodedFrame->getProfile() != EncodedFrame::Profile::JPEG) {
        throw std::runtime_error("Only JPEG encoded frames are supported");
    }
    const auto bytes = encodedFrame->getData();
    data.assign(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    size = data.size();
    checksum = calculateSHA256Checksum(data);
}

FileData::FileData(const std::shared_ptr<ImgDetections>& imgDetections, std::string fileTag)
    : mimeType("application/x-protobuf; proto=SnapAnnotation"), fileTag(std::move(fileTag)), classification(proto::event::PrepareFileUploadClass::ANNOTATION) {
    proto::event::SnapAnnotations snapAnnotation;
    proto::img_detections::ImgDetections imgDetectionsProto;

    if(imgDetections) {
        std::vector<uint8_t> imgDetectionsSerialized = imgDetections->serializeProto();
        if(imgDetectionsProto.ParseFromArray(imgDetectionsSerialized.data(), imgDetectionsSerialized.size())) {
            *snapAnnotation.mutable_detections() = imgDetectionsProto;
        } else {
            throw std::runtime_error("Failed to parse ImgDetections proto from serialized bytes");
        }
    }
    if(!snapAnnotation.SerializeToString(&data)) {
        throw std::runtime_error("Failed to serialize SnapAnnotations proto object to string");
    }
    size = data.size();
    checksum = calculateSHA256Checksum(data);
}

bool FileData::toFile(const std::filesystem::path& inputPath) {
    if(fileTag.empty()) {
        logger::error("FileTag is empty");
        return false;
    }
    std::string extension;
    auto mimeIt = mimeTypeToExtensionMap.find(mimeType);
    if(mimeIt != mimeTypeToExtensionMap.end()) {
        extension = mimeIt->second;
    }
    const auto fileName = toPathComponent(fileTag);
    std::filesystem::path target = inputPath / (fileName + extension);
    for(int i = 1; std::filesystem::exists(target); ++i) {
        logger::warn("File {} exists, trying a new name", target.string());
        target = inputPath / (fileName + "." + std::to_string(i) + extension);
    }
    std::ofstream fileStream(target, std::ios::binary);
    if(!fileStream) {
        logger::error("Failed to open file for writing: {}", target.string());
        return false;
    }
    fileStream.write(data.data(), static_cast<std::streamsize>(data.size()));
    if(!fileStream) {
        logger::error("Failed to write all data to: {}", target.string());
        return false;
    }
    return true;
}

EventsManager::EventsManager(std::string apiKey, bool uploadCachedOnStart)
    : publishInterval(30.0f),
      logResponse(false),
      verifySsl(true),
      cacheDir("/internal/private"),
      cacheIfCannotSend(false),
      uploadCachedOnStart(uploadCachedOnStart),
      cacheEntryId(makeCacheEntryId()),
      clearCacheBeforeNextUse(!uploadCachedOnStart),
      stopUploadThread(false),
      configurationLimitsFetched(false),
      connectionEstablished(false),
      waitingForPendingUploads(false),
      pendingUploadsFinished(false),
      warningStorageBytes(52428800) {
    auto appId = utility::getEnvAs<std::string>("OAKAGENT_APP_ID", "");
    auto containerId = utility::getEnvAs<std::string>("OAKAGENT_CONTAINER_ID", "");
    sourceAppId = appId == "" ? containerId : appId;
    sourceAppIdentifier = utility::getEnvAs<std::string>("OAKAGENT_APP_IDENTIFIER", "");
    sourceSerialNumber = "";
    url = utility::getEnvAs<std::string>("DEPTHAI_HUB_EVENTS_BASE_URL", "https://events.cloud.luxonis.com");
    token = !apiKey.empty() ? apiKey : utility::getEnvAs<std::string>("DEPTHAI_HUB_API_KEY", "");
    uploadThread = std::make_unique<std::thread>([this]() {
        const bool limitsFetched = fetchConfigurationLimits(true);
        connectionEstablished.store(limitsFetched);
        configurationLimitsFetched.store(limitsFetched);
        while(!stopUploadThread.load() && configurationLimitsFetched.load()) {
            prepareCacheDir();  // runs a pending start-up clear here, not in cacheEvents() under eventBufferMutex
            connectionEstablished.store(fetchConfigurationLimits(false));
            if(remainingStorageBytes <= warningStorageBytes) {
                logger::warn("Current remaining storage is running low: {} MB", remainingStorageBytes / (1024 * 1024));
            }
            if(connectionEstablished.load()) {
                uploadCachedSnaps();
            }
            std::deque<std::shared_ptr<SnapData>> snapBatch;
            {
                std::scoped_lock lock(snapBufferMutex, uploadFileBatchFuturesMutex);
                const std::size_t size = std::min<std::size_t>(snapBuffer.size(), maxGroupsPerBatch);
                snapBatch.insert(snapBatch.end(), std::make_move_iterator(snapBuffer.begin()), std::make_move_iterator(snapBuffer.begin() + size));
                snapBuffer.erase(snapBuffer.begin(), snapBuffer.begin() + size);

                if(!snapBatch.empty()) {
                    uploadFileBatchFutures.emplace_back(
                        std::async(std::launch::async, [&, inputSnapBatch = std::move(snapBatch)]() mutable { uploadFileBatch(std::move(inputSnapBatch)); }));
                }
            }

            {
                std::lock_guard<std::mutex> lock(uploadFileBatchFuturesMutex);
                for(auto iterator = uploadFileBatchFutures.begin(); iterator != uploadFileBatchFutures.end();) {
                    if(iterator->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
                        try {
                            iterator->get();
                        } catch(const std::exception& e) {
                            logger::error("Failed to upload a batch of snaps: {}", e.what());
                        }
                        iterator = uploadFileBatchFutures.erase(iterator);
                    } else {
                        ++iterator;
                    }
                }
            }

            uploadEventBatch();
            if(waitingForPendingUploads.load()) {
                const bool uploadFinished = checkPendingUploadsFinished();
                {
                    std::lock_guard<std::mutex> pendingLock(pendingUploadsMutex);
                    pendingUploadsFinished.store(uploadFinished);
                }
                if(uploadFinished || !connectionEstablished.load()) {
                    pendingUploadsCondition.notify_all();
                }
            }

            std::unique_lock<std::mutex> lock(stopThreadConditionMutex);
            eventBufferCondition.wait_for(lock, std::chrono::seconds(static_cast<int>(this->publishInterval)), [this]() { return stopUploadThread.load(); });
        }
    });
}

EventsManager::~EventsManager() {
    stopUploadThread.store(true);
    eventBufferCondition.notify_all();
    pendingUploadsCondition.notify_all();
    if(uploadThread && uploadThread->joinable()) {
        uploadThread->join();
    }
    if(!checkPendingUploadsFinished()) {
        logger::warn(
            "EventsManager stopped. Pending snaps were discarded. To avoid data loss, use waitForPendingUploads() before destructing the EventsManager");
    }
}

bool EventsManager::fetchConfigurationLimits(const bool retryOnFail) {
    logger::info("Fetching configuration limits");
    if(token.empty()) {
        logger::warn("Missing API Key, please set DEPTHAI_HUB_API_KEY environment variable or set the key when creating the EventsManager");
        return false;
    }
    auto header = cpr::Header();
    header["Authorization"] = "Bearer " + token;
    cpr::Url requestUrl = static_cast<cpr::Url>(this->url + "/v2/api-usage");
    int retryAttempt = 0;
    while(!stopUploadThread.load()) {
        cpr::Response response = cpr::Get(
            cpr::Url{requestUrl},
            cpr::Header{header},
            cpr::VerifySsl(verifySsl),
            cpr::DebugCallback{[](cpr::DebugCallback::InfoType type, std::string data, intptr_t) {
                if(type == cpr::DebugCallback::InfoType::TEXT) {
                    logger::debug("libcurl debug: TEXT: {}", data);
                } else if(type == cpr::DebugCallback::InfoType::HEADER_IN) {
                    logger::debug("libcurl debug: HEADER_IN: {}", data);
                } else if(type == cpr::DebugCallback::InfoType::HEADER_OUT) {
                    logger::debug("libcurl debug: HEADER_OUT: {}", data);
                }
            }},
            cpr::ProgressCallback(
                [&](cpr::cpr_off_t downloadTotal, cpr::cpr_off_t downloadNow, cpr::cpr_off_t uploadTotal, cpr::cpr_off_t uploadNow, intptr_t userdata) -> bool {
                    (void)userdata;
                    (void)downloadTotal;
                    (void)downloadNow;
                    (void)uploadTotal;
                    (void)uploadNow;
                    return !stopUploadThread.load();
                }));
        if(response.error) {
            logger::error("cpr response error - {}: {}", static_cast<int>(response.error.code), response.error.message);
        }
        if(response.status_code != cpr::status::HTTP_OK) {
            logger::error("Failed to fetch configuration limits, status code: {}", response.status_code);
            if(!retryOnFail) {
                return false;
            }

            auto factor = std::pow(uploadRetryPolicy.factor, ++retryAttempt);
            std::chrono::milliseconds duration = std::chrono::milliseconds(uploadRetryPolicy.baseDelay.count() * static_cast<int>(factor));
            logger::info("Retrying to fetch configuration limits, (attempt {} in {} ms)", retryAttempt, duration.count());

            std::unique_lock<std::mutex> lock(stopThreadConditionMutex);
            eventBufferCondition.wait_for(lock, duration, [this]() { return stopUploadThread.load(); });
        } else {
            logger::info("Configuration limits fetched successfully");
            auto apiUsage = std::make_unique<proto::event::ApiUsage>();
            apiUsage->ParseFromString(response.text);
            if(logResponse) {
                logger::info("ApiUsage response: \n{}", apiUsage->DebugString());
            }
            maxFileSizeBytes = apiUsage->files().max_file_size_bytes();           //
            remainingStorageBytes = apiUsage->files().remaining_storage_bytes();  //
            bytesPerHour = apiUsage->files().bytes_per_hour_rate();
            uploadsPerHour = apiUsage->files().uploads_per_hour_rate();
            maxGroupsPerBatch = apiUsage->files().groups_per_allocation();         //
            maxFilesPerGroup = apiUsage->files().files_per_group_in_allocation();  //
            eventsPerHour = apiUsage->events().events_per_hour_rate();
            snapsPerHour = apiUsage->events().snaps_per_hour_rate();
            eventsPerRequest = apiUsage->events().events_per_request();  //

            return true;
        }
    }
    return false;
}

void EventsManager::uploadFileBatch(std::deque<std::shared_ptr<SnapData>> inputSnapBatch) {
    auto fileGroupBatchPrepare = std::make_unique<proto::event::BatchPrepareFileUpload>();
    if(inputSnapBatch.empty()) {
        return;
    }
    if(token.empty()) {
        logger::warn("Missing API Key, please set DEPTHAI_HUB_API_KEY environment variable or set the key when creating the EventsManager");
        return;
    }
    for(size_t i = 0; i < inputSnapBatch.size(); ++i) {
        auto fileGroup = std::make_unique<proto::event::PrepareFileUploadGroup>();
        for(auto& file : inputSnapBatch.at(i)->fileGroup->fileData) {
            auto addedFile = fileGroup->add_files();
            addedFile->set_checksum(file->checksum);
            addedFile->set_mime_type(file->mimeType);
            addedFile->set_size(file->size);
            addedFile->set_filename(file->fileTag);
            addedFile->set_classification(file->classification);
        }
        fileGroupBatchPrepare->add_groups()->Swap(fileGroup.get());
    }

    int retryAttempt = 0;
    while(!stopUploadThread.load()) {
        std::string serializedBatch;
        fileGroupBatchPrepare->SerializeToString(&serializedBatch);
        cpr::Url requestUrl = static_cast<cpr::Url>(this->url + "/v2/files/prepare-batch");
        cpr::Response response = cpr::Post(
            cpr::Url{requestUrl},
            cpr::Body{serializedBatch},
            cpr::Header{{"Authorization", "Bearer " + token}},
            cpr::VerifySsl(verifySsl),
            cpr::ProgressCallback(
                [&](cpr::cpr_off_t downloadTotal, cpr::cpr_off_t downloadNow, cpr::cpr_off_t uploadTotal, cpr::cpr_off_t uploadNow, intptr_t userdata) -> bool {
                    (void)userdata;
                    (void)downloadTotal;
                    (void)downloadNow;
                    (void)uploadTotal;
                    (void)uploadNow;
                    return !stopUploadThread.load();
                }));
        if(response.status_code != cpr::status::HTTP_OK && response.status_code != cpr::status::HTTP_CREATED) {
            logger::error("Failed to prepare a batch of file groups, status code: {}", response.status_code);
            auto factor = std::pow(uploadRetryPolicy.factor, ++retryAttempt);
            std::chrono::milliseconds duration = std::chrono::milliseconds(uploadRetryPolicy.baseDelay.count() * static_cast<int>(factor));
            logger::info("Retrying to prepare a batch of file groups (attempt {} in {} ms)", retryAttempt, duration.count());

            std::unique_lock<std::mutex> lock(stopThreadConditionMutex);
            eventBufferCondition.wait_for(lock, duration, [this]() { return stopUploadThread.load(); });
            if(retryAttempt >= uploadRetryPolicy.maxAttempts) {
                for(size_t index = 0; index < inputSnapBatch.size(); ++index) {
                    if(inputSnapBatch.at(index)->eventData->onFailure.has_value() && inputSnapBatch.at(index)->eventData->onFailure.value() != nullptr) {
                        auto event = inputSnapBatch.at(index)->eventData->event;
                        std::string serializedPayload;
                        event->SerializeToString(&serializedPayload);
                        inputSnapBatch.at(index)->eventData->onFailure.value()(SendSnapCallbackResult{event->name(),
                                                                                                      event->created_at(),
                                                                                                      inputSnapBatch.at(index)->eventData->localID,
                                                                                                      std::nullopt,
                                                                                                      serializedPayload,
                                                                                                      SendSnapCallbackStatus::FILE_BATCH_PREPARATION_FAILED});
                    }
                }
                if(cacheIfCannotSend) {
                    cacheSnapData(inputSnapBatch);
                } else {
                    logger::warn("Caching is not enabled, dropping snapBatch");
                }
                return;
            }
        } else {
            logger::info("Batch of file groups has been successfully prepared");
            auto prepareBatchResults = std::make_unique<proto::event::BatchFileUploadResult>();
            prepareBatchResults->ParseFromString(response.text);
            if(logResponse) {
                logger::info("BatchFileUploadResult response: \n{}", prepareBatchResults->DebugString());
            }

            std::vector<std::future<bool>> groupUploadResults;
            for(int i = 0; i < prepareBatchResults->groups_size(); i++) {
                auto snapData = inputSnapBatch.at(i);
                auto prepareGroupResult = prepareBatchResults->groups(i);
                if(prepareGroupResult.has_rejected()) {
                    std::string rejectionReason = dai::proto::event::RejectedFileGroupReason_descriptor()
                                                      ->FindValueByNumber(static_cast<int>(prepareGroupResult.rejected().reason()))
                                                      ->name();
                    logger::error("A group has been rejected because of {}", rejectionReason);
                    if(snapData->eventData->onFailure.has_value() && snapData->eventData->onFailure.value() != nullptr) {
                        auto event = snapData->eventData->event;
                        std::string serializedPayload;
                        event->SerializeToString(&serializedPayload);
                        snapData->eventData->onFailure.value()(SendSnapCallbackResult{event->name(),
                                                                                      event->created_at(),
                                                                                      snapData->eventData->localID,
                                                                                      std::nullopt,
                                                                                      serializedPayload,
                                                                                      SendSnapCallbackStatus::GROUP_CONTAINS_REJECTED_FILES});
                    }
                    continue;
                }
                groupUploadResults.emplace_back(
                    std::async(std::launch::async, [&, snap = std::move(snapData), group = std::move(prepareGroupResult)]() mutable {
                        return uploadGroup(std::move(snap), std::move(group));
                    }));
            }
            for(auto& uploadResult : groupUploadResults) {
                if(!uploadResult.valid() || !uploadResult.get()) {
                    logger::info("Failed to upload all of the groups in the given batch");
                    if(cacheIfCannotSend) {
                        cacheSnapData(inputSnapBatch);
                    } else {
                        logger::warn("Caching is not enabled, dropping snapBatch");
                    }
                    return;
                }
            }
            return;
        }
    }
}

bool EventsManager::uploadGroup(std::shared_ptr<SnapData> snapData, dai::proto::event::FileUploadGroupResult prepareGroupResult) {
    std::vector<std::future<bool>> fileUploadResults;
    for(int i = 0; i < prepareGroupResult.files_size(); i++) {
        auto prepareFileResult = prepareGroupResult.files(i);
        if(prepareFileResult.result_case() == proto::event::FileUploadResult::kAccepted) {
            auto associateFile = snapData->eventData->event->add_associate_files();
            associateFile->set_id(prepareFileResult.accepted().id());
            fileUploadResults.emplace_back(std::async(
                std::launch::async,
                [&, fileData = std::move(snapData->fileGroup->fileData.at(i)), uploadUrl = std::move(prepareFileResult.accepted().upload_url())]() mutable {
                    return uploadFile(std::move(fileData), std::move(uploadUrl));
                }));
        } else {
            if(snapData->eventData->onFailure.has_value() && snapData->eventData->onFailure.value() != nullptr) {
                auto event = snapData->eventData->event;
                std::string serializedPayload;
                event->SerializeToString(&serializedPayload);
                snapData->eventData->onFailure.value()(SendSnapCallbackResult{event->name(),
                                                                              event->created_at(),
                                                                              snapData->eventData->localID,
                                                                              std::nullopt,
                                                                              serializedPayload,
                                                                              SendSnapCallbackStatus::GROUP_CONTAINS_REJECTED_FILES});
            }
            return false;
        }
    }
    for(auto& uploadResult : fileUploadResults) {
        if(!uploadResult.valid() || !uploadResult.get()) {
            logger::info("Failed to upload all of the files in the given group");
            if(snapData->eventData->onFailure.has_value() && snapData->eventData->onFailure.value() != nullptr) {
                auto event = snapData->eventData->event;
                std::string serializedPayload;
                event->SerializeToString(&serializedPayload);
                snapData->eventData->onFailure.value()(SendSnapCallbackResult{event->name(),
                                                                              event->created_at(),
                                                                              snapData->eventData->localID,
                                                                              std::nullopt,
                                                                              serializedPayload,
                                                                              SendSnapCallbackStatus::FILE_UPLOAD_FAILED});
            }
            return false;
        }
    }
    std::lock_guard<std::mutex> lock(eventBufferMutex);
    eventBuffer.push_back(std::move(snapData->eventData));
    return true;
}

bool EventsManager::uploadFile(std::shared_ptr<FileData> fileData, std::string uploadUrl) {
    logger::info("Uploading file {} to: {}", fileData->fileTag, uploadUrl);
    auto header = cpr::Header();
    header["Content-Type"] = fileData->mimeType;
    for(int i = 0; i < uploadRetryPolicy.maxAttempts && !stopUploadThread.load(); ++i) {
        cpr::Response response = cpr::Put(
            cpr::Url{uploadUrl},
            cpr::Body{fileData->data},
            cpr::Header{header},
            cpr::VerifySsl(verifySsl),
            cpr::ProgressCallback(
                [&](cpr::cpr_off_t downloadTotal, cpr::cpr_off_t downloadNow, cpr::cpr_off_t uploadTotal, cpr::cpr_off_t uploadNow, intptr_t userdata) -> bool {
                    (void)userdata;
                    (void)downloadTotal;
                    (void)downloadNow;
                    (void)uploadTotal;
                    (void)uploadNow;
                    return !stopUploadThread.load();
                }));
        if(response.status_code != cpr::status::HTTP_OK && response.status_code != cpr::status::HTTP_CREATED) {
            logger::error("Failed to upload file {}, status code: {}", fileData->fileTag, response.status_code);
            if(logResponse) {
                logger::info("Response {}", response.text);
            }
            auto factor = std::pow(uploadRetryPolicy.factor, i + 1);
            std::chrono::milliseconds duration = std::chrono::milliseconds(uploadRetryPolicy.baseDelay.count() * static_cast<int>(factor));
            logger::info("Retrying upload of file {}, (attempt {}/{}) in {} ms", fileData->fileTag, i + 1, uploadRetryPolicy.maxAttempts, duration.count());

            std::unique_lock<std::mutex> lock(stopThreadConditionMutex);
            eventBufferCondition.wait_for(lock, duration, [this]() { return stopUploadThread.load(); });
        } else {
            return true;
        }
    }
    return false;
}

void EventsManager::uploadEventBatch() {
    if(connectionEstablished.load()) {
        uploadCachedEvents();
    }

    auto eventBatch = std::make_unique<proto::event::BatchUploadEvents>();
    {
        std::lock_guard<std::mutex> lock(eventBufferMutex);
        if(eventBuffer.empty()) {
            return;
        }
        if(token.empty()) {
            logger::warn("Missing API Key, please set DEPTHAI_HUB_API_KEY environment variable or set the key when creating the EventsManager");
            return;
        }
        for(size_t i = 0; i < eventBuffer.size() && i < eventsPerRequest; ++i) {
            eventBatch->add_events()->CopyFrom(*eventBuffer.at(i)->event.get());
        }
    }
    std::string serializedBatch;
    eventBatch->SerializeToString(&serializedBatch);
    cpr::Url requestUrl = static_cast<cpr::Url>(this->url + "/v2/events");
    cpr::Response response = cpr::Post(
        cpr::Url{requestUrl},
        cpr::Body{serializedBatch},
        cpr::Header{{"Authorization", "Bearer " + token}},
        cpr::VerifySsl(verifySsl),
        cpr::ProgressCallback(
            [&](cpr::cpr_off_t downloadTotal, cpr::cpr_off_t downloadNow, cpr::cpr_off_t uploadTotal, cpr::cpr_off_t uploadNow, intptr_t userdata) -> bool {
                (void)userdata;
                (void)downloadTotal;
                (void)downloadNow;
                (void)uploadTotal;
                (void)uploadNow;
                return !stopUploadThread.load();
            }));
    if(response.status_code != cpr::status::HTTP_OK) {
        logger::error("Failed to send event, status code: {}", response.status_code);
        std::lock_guard<std::mutex> lock(eventBufferMutex);
        if(eventBuffer.size() >= EVENT_BUFFER_MAX_SIZE) {
            for(size_t index = 0; index < eventBuffer.size(); ++index) {
                if(!eventBuffer.at(index)->onFailure.has_value() || eventBuffer.at(index)->onFailure.value() == nullptr) {
                    continue;
                }
                auto event = eventBuffer.at(index)->event;
                std::string serializedPayload;
                event->SerializeToString(&serializedPayload);
                eventBuffer.at(index)->onFailure.value()(SendSnapCallbackResult{event->name(),
                                                                                event->created_at(),
                                                                                eventBuffer.at(index)->localID,
                                                                                std::nullopt,
                                                                                serializedPayload,
                                                                                SendSnapCallbackStatus::SEND_EVENT_FAILED});
            }
            if(cacheIfCannotSend) {
                cacheEvents();
            } else {
                logger::warn("EventBuffer is full and caching is not enabled, dropping events");
                eventBuffer.clear();
            }
        }
    } else {
        logger::info("Event sent successfully");
        auto eventBatchUploadResults = std::make_unique<proto::event::BatchUploadEventsResult>();
        eventBatchUploadResults->ParseFromString(response.text);
        if(logResponse) {
            logger::info("BatchUploadEvents response: \n{}", eventBatchUploadResults->DebugString());
        }
        std::lock_guard<std::mutex> lock(eventBufferMutex);
        for(int index = 0; index < eventBatch->events_size(); ++index) {
            bool hasSuccessCallback = eventBuffer.at(index)->onSuccess.has_value() && eventBuffer.at(index)->onSuccess.value() != nullptr;
            bool hasFailureCallback = eventBuffer.at(index)->onFailure.has_value() && eventBuffer.at(index)->onFailure.value() != nullptr;
            auto event = eventBuffer.at(index)->event;
            std::string serializedPayload;
            event->SerializeToString(&serializedPayload);
            if(eventBatchUploadResults->events(index).result_case() == proto::event::EventResult::kAccepted && hasSuccessCallback) {
                eventBuffer.at(index)->onSuccess.value()(SendSnapCallbackResult{event->name(),
                                                                                event->created_at(),
                                                                                eventBuffer.at(index)->localID,
                                                                                eventBatchUploadResults->events(index).accepted().id(),
                                                                                serializedPayload,
                                                                                SendSnapCallbackStatus::SUCCESS});
            } else if(eventBatchUploadResults->events(index).result_case() == proto::event::EventResult::kRejected && hasFailureCallback) {
                eventBuffer.at(index)->onFailure.value()(SendSnapCallbackResult{event->name(),
                                                                                event->created_at(),
                                                                                eventBuffer.at(index)->localID,
                                                                                std::nullopt,
                                                                                serializedPayload,
                                                                                SendSnapCallbackStatus::EVENT_REJECTED});
            }
        }
        eventBuffer.erase(eventBuffer.begin(), eventBuffer.begin() + eventBatch->events_size());
    }
}

std::optional<std::string> EventsManager::sendEvent(const std::string& name,
                                                    const std::vector<std::string>& tags,
                                                    const std::unordered_map<std::string, std::string>& extras,
                                                    const std::vector<std::string>& associateFiles) {
    if(!configurationLimitsFetched.load()) {
        logger::error("The configuration and limits have not been successfully fetched, event not sent");
        return std::nullopt;
    }

    auto event = std::make_unique<proto::event::Event>();
    event->set_created_at(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count());
    event->set_name(name);
    for(const auto& tag : tags) {
        event->add_tags(tag);
    }
    auto* extrasData = event->mutable_extras();
    for(const auto& entry : extras) {
        extrasData->insert({entry.first, entry.second});
    }
    event->set_source_serial_number(sourceSerialNumber);
    event->set_source_app_id(sourceAppId);
    event->set_source_app_identifier(sourceAppIdentifier);
    for(const auto& file : associateFiles) {
        auto addedFile = event->add_associate_files();
        addedFile->set_id(file);
    }
    if(!validateEvent(*event)) {
        logger::error("Failed to send event, validation failed");
        return std::nullopt;
    }

    std::lock_guard<std::mutex> lock(eventBufferMutex);
    auto eventData = std::make_unique<EventData>();
    std::string localID = generateLocalID(event->created_at());
    eventData->localID = localID;
    eventData->event = std::move(event);
    eventBuffer.push_back(std::move(eventData));
    return localID;
}

std::optional<std::string> EventsManager::sendSnap(const std::string& name,
                                                   const std::shared_ptr<FileGroup> fileGroup,
                                                   const std::vector<std::string>& tags,
                                                   const std::unordered_map<std::string, std::string>& extras,
                                                   const std::function<void(SendSnapCallbackResult)> successCallback,
                                                   const std::function<void(SendSnapCallbackResult)> failureCallback) {
    if(!configurationLimitsFetched.load()) {
        logger::error("The configuration and limits have not been successfully fetched, snap not sent");
        return std::nullopt;
    }

    auto snapData = std::make_unique<SnapData>();
    snapData->fileGroup = fileGroup;
    snapData->eventData = std::make_unique<EventData>();
    snapData->eventData->onSuccess = successCallback;
    snapData->eventData->onFailure = failureCallback;
    snapData->eventData->event = std::make_unique<proto::event::Event>();
    snapData->eventData->event->set_created_at(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count());
    std::string localID = generateLocalID(snapData->eventData->event->created_at());
    snapData->eventData->localID = localID;
    snapData->eventData->event->set_name(name);
    snapData->eventData->event->add_tags("snap");
    for(const auto& tag : tags) {
        snapData->eventData->event->add_tags(tag);
    }
    auto* extrasData = snapData->eventData->event->mutable_extras();
    for(const auto& entry : extras) {
        extrasData->insert({entry.first, entry.second});
    }
    snapData->eventData->event->set_source_serial_number(sourceSerialNumber);
    snapData->eventData->event->set_source_app_id(sourceAppId);
    snapData->eventData->event->set_source_app_identifier(sourceAppIdentifier);
    if(!validateEvent(*snapData->eventData->event)) {
        logger::error("Failed to send snap, validation failed");
        return std::nullopt;
    }
    if(fileGroup->fileData.size() > maxFilesPerGroup) {
        logger::error("Failed to send snap, the number of files in a file group {} exceeds {}", fileGroup->fileData.size(), maxFilesPerGroup);
        return std::nullopt;
    } else if(fileGroup->fileData.empty()) {
        logger::error("Failed to send snap, the file group is empty");
        return std::nullopt;
    }
    for(const auto& file : fileGroup->fileData) {
        if(file->size >= maxFileSizeBytes) {
            logger::error(
                "Failed to send snap, file: {} is bigger than the current maximum file size limit: {} kB. To increase your maximum file size, contact support.",
                file->fileTag,
                maxFileSizeBytes / 1024);
            return std::nullopt;
        }
    }
    std::lock_guard<std::mutex> lock(snapBufferMutex);
    snapBuffer.push_back(std::move(snapData));
    return localID;
}

std::optional<std::string> EventsManager::sendSnap(const std::string& name,
                                                   const std::optional<std::string>& fileTag,
                                                   const std::shared_ptr<ImgFrame> imgFrame,
                                                   const std::optional<std::shared_ptr<ImgDetections>>& imgDetections,
                                                   const std::vector<std::string>& tags,
                                                   const std::unordered_map<std::string, std::string>& extras,
                                                   const std::function<void(SendSnapCallbackResult)> successCallback,
                                                   const std::function<void(SendSnapCallbackResult)> failureCallback) {
    auto fileGroup = std::make_shared<dai::utility::FileGroup>();
    if(imgDetections.has_value()) {
        fileGroup->addImageDetectionsPair(fileTag, imgFrame, imgDetections.value());
    } else {
        fileGroup->addFile(fileTag, imgFrame);
    }

    return sendSnap(name, fileGroup, tags, extras, successCallback, failureCallback);
}

bool EventsManager::validateEvent(const proto::event::Event& inputEvent) {
    const auto& name = inputEvent.name();
    if(name.empty()) {
        logger::error("Invalid event name: empty string");
        return false;
    }
    if(name.length() > EVENT_VALIDATION_NAME_LENGTH) {
        logger::error("Invalid event name: length {} exceeds {}", name.length(), EVENT_VALIDATION_NAME_LENGTH);
        return false;
    }

    if(inputEvent.tags_size() > EVENT_VALIDATION_MAX_TAGS) {
        logger::error("Invalid event tags: number of tags {} exceeds {}", inputEvent.tags_size(), EVENT_VALIDATION_MAX_TAGS);
        return false;
    }
    for(int i = 0; i < inputEvent.tags_size(); ++i) {
        const auto& tag = inputEvent.tags(i);
        if(tag.empty()) {
            logger::error("Invalid event tags: tag[{}] empty string", i);
            return false;
        }
        if(tag.length() > EVENT_VALIDATION_TAG_LENGTH) {
            logger::error("Invalid event tags: tag[{}] length {} exceeds {}", i, tag.length(), EVENT_VALIDATION_TAG_LENGTH);
            return false;
        }
    }

    if(inputEvent.extras_size() > EVENT_VALIDATION_MAX_EXTRAS) {
        logger::error("Invalid event extras: number of extras {} exceeds {}", inputEvent.extras_size(), EVENT_VALIDATION_MAX_EXTRAS);
        return false;
    }
    int index = 0;
    for(const auto& extra : inputEvent.extras()) {
        const auto& key = extra.first;
        const auto& value = extra.second;
        if(key.empty()) {
            logger::error("Invalid event extras: extra[{}] key empty string", index);
            return false;
        }
        if(key.length() > EVENT_VALIDATION_EXTRA_KEY_LENGTH) {
            logger::error("Invalid event extras: extra[{}] key length {} exceeds {}", index, key.length(), EVENT_VALIDATION_EXTRA_KEY_LENGTH);
            return false;
        }
        if(value.length() > EVENT_VALIDATION_EXTRA_VALUE_LENGTH) {
            logger::error("Invalid event extras: extra[{}] value length {} exceeds {}", index, value.length(), EVENT_VALIDATION_EXTRA_VALUE_LENGTH);
            return false;
        }
        index++;
    }

    if(inputEvent.associate_files_size() > EVENT_VALIDATION_MAX_ASSOCIATE_FILES) {
        logger::error(
            "Invalid associate files: number of associate files {} exceeds {}", inputEvent.associate_files_size(), EVENT_VALIDATION_MAX_ASSOCIATE_FILES);
        return false;
    }

    return true;
}

bool EventsManager::waitForPendingUploads(uint64_t timeoutMs) {
    if(timeoutMs == 0) {
        return waitForPendingUploads();
    }
    return waitForPendingUploads(std::chrono::milliseconds(timeoutMs));
}

bool EventsManager::waitForPendingUploads() {
    return waitForPendingUploadsFor(std::nullopt);
}

bool EventsManager::waitForPendingUploads(std::chrono::milliseconds timeout) {
    return waitForPendingUploadsFor(timeout);
}

bool EventsManager::waitForPendingUploadsFor(std::optional<std::chrono::milliseconds> timeout) {
    const bool uploadFinished = checkPendingUploadsFinished();
    {
        std::unique_lock<std::mutex> lock(pendingUploadsMutex);
        pendingUploadsFinished.store(uploadFinished);
        if(uploadFinished) {
            return true;
        }
        waitingForPendingUploads.store(true);
        if(timeout.has_value()) {
            pendingUploadsCondition.wait_for(
                lock, *timeout, [this]() { return pendingUploadsFinished.load() || !connectionEstablished.load() || stopUploadThread.load(); });
        } else {
            pendingUploadsCondition.wait(lock, [this]() { return pendingUploadsFinished.load() || !connectionEstablished.load() || stopUploadThread.load(); });
        }

        if(!pendingUploadsFinished.load() && !connectionEstablished.load()) {
            logger::warn("waitForPendingUploads() exited because connection was lost before pending uploads were finished");
        }

        waitingForPendingUploads.store(false);
    }
    return checkPendingUploadsFinished();
}

bool EventsManager::checkPendingUploadsFinished() {
    std::scoped_lock lock(snapBufferMutex, uploadFileBatchFuturesMutex, eventBufferMutex);
    if(!snapBuffer.empty()) {
        return false;
    }
    for(const auto& future : uploadFileBatchFutures) {
        if(future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            return false;
        }
    }
    return eventBuffer.empty();
}

void EventsManager::cacheEvents() {
    logger::info("Caching events");
    const auto inputPath = prepareCacheDir();
    if(!createCacheDir(inputPath)) {
        eventBuffer.clear();
        return;
    }
    for(const auto& eventData : eventBuffer) {
        const auto entry =
            createCacheEntry(inputPath, fmt::format("event_{}_{}_{}", cacheEntryId, toPathComponent(eventData->event->name()), eventData->event->created_at()));
        if(!entry) {
            continue;
        }
        const auto& path = *entry;
        logger::info("Caching event to {}", path.string());
        std::ofstream eventFile(path / "event.pb", std::ios::binary);
        eventData->event->SerializeToOstream(&eventFile);
    }
    eventBuffer.clear();
}

void EventsManager::cacheSnapData(std::deque<std::shared_ptr<SnapData>>& inputSnapBatch) {
    logger::info("Caching snapData");
    const auto inputPath = prepareCacheDir();
    if(!createCacheDir(inputPath)) {
        return;
    }
    for(const auto& snap : inputSnapBatch) {
        const auto entry = createCacheEntry(
            inputPath, fmt::format("snap_{}_{}_{}", cacheEntryId, toPathComponent(snap->eventData->event->name()), snap->eventData->event->created_at()));
        if(!entry) {
            continue;
        }
        const auto& path = *entry;
        logger::info("Caching snap to {}", path.string());
        for(auto& file : snap->fileGroup->fileData) {
            file->toFile(path);
        }
        std::ofstream eventFile(path / "snap.pb", std::ios::binary);  // written last: uploadCachedSnaps takes only entries with snap.pb
        snap->eventData->event->SerializeToOstream(&eventFile);
    }
}

void EventsManager::uploadCachedEvents() {
    const auto cachePath = prepareCacheDir();
    if(!checkForCachedData(cachePath)) {
        return;
    }
    logger::info("Uploading cached events");

    std::error_code ec;
    for(std::filesystem::directory_iterator it(cachePath, ec), end; !ec && it != end; it.increment(ec)) {
        const auto& entry = *it;
        if(isCacheEntry(entry, "event_", "event.pb")) {
            std::ifstream eventFile(entry.path() / "event.pb", std::ios::binary);
            auto eventData = std::make_unique<EventData>();
            auto event = std::make_shared<proto::event::Event>();
            event->ParseFromIstream(&eventFile);

            std::lock_guard<std::mutex> lock(eventBufferMutex);
            if(eventBuffer.size() >= eventsPerRequest) {
                return;
            }

            eventData->event = event;
            eventBuffer.push_back(std::move(eventData));
            removeCacheEntry(entry.path());
        }
    }
}

void EventsManager::uploadCachedSnaps() {
    const auto cachePath = prepareCacheDir();
    if(!checkForCachedData(cachePath)) {
        return;
    }
    logger::info("Uploading cached snaps");

    std::error_code ec;
    for(std::filesystem::directory_iterator it(cachePath, ec), end; !ec && it != end; it.increment(ec)) {
        const auto& entry = *it;
        if(isCacheEntry(entry, "snap_", "snap.pb")) {
            std::ifstream snapFile(entry.path() / "snap.pb", std::ios::binary);
            auto snapData = std::make_unique<SnapData>();
            auto eventData = std::make_shared<EventData>();
            auto event = std::make_shared<proto::event::Event>();
            auto fileGroup = std::make_shared<dai::utility::FileGroup>();
            event->ParseFromIstream(&snapFile);
            std::error_code fileEc;
            for(std::filesystem::directory_iterator fileIt(entry.path(), fileEc), fileEnd; !fileEc && fileIt != fileEnd; fileIt.increment(fileEc)) {
                const auto& fileEntry = *fileIt;
                if(fileEntry.is_regular_file(fileEc) && fileEntry.path() != entry.path() / "snap.pb") {
                    const auto fileName = fileEntry.path().filename().string();
                    try {
                        fileGroup->fileData.push_back(std::make_shared<FileData>(fileEntry.path(), fromPathComponent(fileName.substr(0, fileName.find('.')))));
                    } catch(const std::exception& e) {
                        logger::error("Skipping cached file {}: {}", fileEntry.path().string(), e.what());
                    }
                }
            }
            snapData->eventData = eventData;
            snapData->eventData->event = event;
            snapData->fileGroup = fileGroup;

            std::lock_guard<std::mutex> lock(snapBufferMutex);
            if(snapBuffer.size() >= maxGroupsPerBatch) {
                return;
            }

            snapBuffer.push_back(std::move(snapData));
            removeCacheEntry(entry.path());
        }
    }
}

bool EventsManager::checkForCachedData(const std::filesystem::path& directory) {
    std::error_code ec;
    for(std::filesystem::directory_iterator it(directory, ec), end; !ec && it != end; it.increment(ec)) {
        if(isCacheEntry(*it, "snap_", "snap.pb") || isCacheEntry(*it, "event_", "event.pb")) {
            return true;
        }
    }
    return false;
}

void EventsManager::clearCachedData() {
    std::vector<std::filesystem::path> entries;
    std::error_code ec;
    for(std::filesystem::directory_iterator it(cacheDir, ec), end; !ec && it != end; it.increment(ec)) {
        const auto name = it->path().filename().string();
        const bool own = name.compare(name.find('_') + 1, cacheEntryId.size() + 1, cacheEntryId + "_") == 0;
        if(!own && (isCacheEntry(*it, "snap_", "snap.pb") || isCacheEntry(*it, "event_", "event.pb"))) {
            entries.push_back(it->path());
        }
    }
    for(const auto& entry : entries) {
        removeCacheEntry(entry);
    }
    if(!entries.empty()) {
        logger::info("Removed {} cached snaps and events from {}", entries.size(), cacheDir);
    }
}

std::filesystem::path EventsManager::prepareCacheDir() {
    std::lock_guard<std::mutex> lock(cacheDirMutex);
    if(clearCacheBeforeNextUse) {
        clearCacheBeforeNextUse = false;
        clearCachedData();
    }
    return cacheDir;
}

void EventsManager::setCacheDir(const std::string& cacheDir) {
    std::lock_guard<std::mutex> lock(cacheDirMutex);
    this->cacheDir = cacheDir;
    clearCacheBeforeNextUse = !uploadCachedOnStart;
}

void EventsManager::setLogResponse(bool logResponse) {
    this->logResponse = logResponse;
}

void EventsManager::setVerifySsl(bool verifySsl) {
    this->verifySsl = verifySsl;
}

void EventsManager::setCacheIfCannotSend(bool cacheIfCannotSend) {
    this->cacheIfCannotSend = cacheIfCannotSend;
}

}  // namespace utility
}  // namespace dai
