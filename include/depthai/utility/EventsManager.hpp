#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "depthai/pipeline/datatype/ADatatype.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"

namespace dai {
namespace proto {
namespace event {
class Event;
class FileUploadGroupResult;
enum PrepareFileUploadClass : int;
}  // namespace event
}  // namespace proto

namespace utility {

class FileData {
   public:
    FileData(std::string data, std::string fileTag, std::string mimeType);
    explicit FileData(std::filesystem::path filePath, std::string fileTag);
    explicit FileData(const std::shared_ptr<ImgFrame>& imgFrame, std::string fileTag);
    explicit FileData(const std::shared_ptr<EncodedFrame>& encodedFrame, std::string fileTag);
    explicit FileData(const std::shared_ptr<ImgDetections>& imgDetections, std::string fileTag);
    bool toFile(const std::filesystem::path& inputPath);

   private:
    std::string mimeType;
    std::string fileTag;
    std::string data;
    uint64_t size;
    std::string checksum;
    proto::event::PrepareFileUploadClass classification;
    friend class EventsManager;
};

class FileGroup {
   public:
    void addFile(std::string fileTag, std::string data, std::string mimeType);
    void addFile(std::string fileTag, std::filesystem::path filePath);
    void addFile(const std::optional<std::string>& fileTag, const std::shared_ptr<ImgFrame>& imgFrame);
    void addFile(const std::optional<std::string>& fileTag, const std::shared_ptr<EncodedFrame>& encodedFrame);
    void addFile(const std::optional<std::string>& fileTag, const std::shared_ptr<ImgDetections>& imgDetections);
    void addImageDetectionsPair(const std::optional<std::string>& fileTag,
                                const std::shared_ptr<ImgFrame>& imgFrame,
                                const std::shared_ptr<ImgDetections>& imgDetections);
    void addImageDetectionsPair(const std::optional<std::string>& fileTag,
                                const std::shared_ptr<EncodedFrame>& encodedFrame,
                                const std::shared_ptr<ImgDetections>& imgDetections);

   private:
    std::vector<std::shared_ptr<FileData>> fileData;
    friend class EventsManager;
};

enum class SendSnapCallbackStatus {
    SUCCESS,
    FILE_BATCH_PREPARATION_FAILED,
    GROUP_CONTAINS_REJECTED_FILES,
    FILE_UPLOAD_FAILED,
    SEND_EVENT_FAILED,
    EVENT_REJECTED
};

struct SendSnapCallbackResult {
   public:
    std::string snapName;
    int64_t snapTimestamp;
    std::string snapLocalID;
    std::optional<std::string> snapHubID;
    std::string snapPayload;
    SendSnapCallbackStatus uploadStatus;
};

class EventsManager {
   public:
    /**
     * @param apiKey API key of the events service. When empty, the DEPTHAI_HUB_API_KEY environment variable is used
     * @param uploadCachedOnStart When true, the snaps and events cached in the cache directory are uploaded. When false, the
     * snaps and events in the cache directory that this EventsManager did not cache (for example the data of an earlier run)
     * are deleted before the first use of the directory, and again after each setCacheDir(). The data that this EventsManager
     * caches is kept, and other files in the directory are not changed.
     */
    explicit EventsManager(std::string apiKey = "", bool uploadCachedOnStart = false);
    explicit EventsManager(bool uploadCachedOnStart) : EventsManager("", uploadCachedOnStart) {}
    /**
     * Same as the constructor with a std::string. Without it, EventsManager("key") would select the constructor with a bool.
     * A null pointer is an empty key.
     */
    explicit EventsManager(const char* apiKey, bool uploadCachedOnStart = false)
        : EventsManager(std::string(apiKey == nullptr ? "" : apiKey), uploadCachedOnStart) {}
    ~EventsManager();

    /**
     * Send an event to the events service
     * @param name Name of the event
     * @param tags List of tags to send
     * @param extras Extra data to send
     * @param associateFiles List of associate files with ids
     * @return LocalID of the sent Event
     */
    std::optional<std::string> sendEvent(const std::string& name,
                                         const std::vector<std::string>& tags = {},
                                         const std::unordered_map<std::string, std::string>& extras = {},
                                         const std::vector<std::string>& associateFiles = {});
    /**
     * Send a snap to the events service. Snaps should be used for sending images and other files.
     * @param name Name of the snap
     * @param fileGroup FileGroup containing FileData objects to send
     * @param tags List of tags to send
     * @param extras Extra data to send
     * @param successCallback Callback to be called when the snap is successfully uploaded to the hub
     * @param failureCallback Callback to be called if the snap upload is unsuccessful
     * @return LocalID of the sent Snap
     */
    std::optional<std::string> sendSnap(const std::string& name,
                                        const std::shared_ptr<FileGroup> fileGroup,
                                        const std::vector<std::string>& tags = {},
                                        const std::unordered_map<std::string, std::string>& extras = {},
                                        const std::function<void(SendSnapCallbackResult)> successCallback = nullptr,
                                        const std::function<void(SendSnapCallbackResult)> failureCallback = nullptr);
    /**
     * Send a snap to the events service, with an ImgFrame and ImgDetections pair as files
     * @param name Name of the snap
     * @param fileTag File tag used to create FileData
     * @param imgFrame ImgFrame to send
     * @param imgDetections ImgDetections to sent
     * @param tags List of tags to send
     * @param extras Extra data to send
     * @param successCallback Callback to be called when the snap is successfully uploaded to the hub
     * @param failureCallback Callback to be called if the snap upload is unsuccessful
     * @return LocalID of the sent Snap
     */
    std::optional<std::string> sendSnap(const std::string& name,
                                        const std::optional<std::string>& fileTag,
                                        const std::shared_ptr<ImgFrame> imgFrame,
                                        const std::optional<std::shared_ptr<ImgDetections>>& imgDetections = std::nullopt,
                                        const std::vector<std::string>& tags = {},
                                        const std::unordered_map<std::string, std::string>& extras = {},
                                        const std::function<void(SendSnapCallbackResult)> successCallback = nullptr,
                                        const std::function<void(SendSnapCallbackResult)> failureCallback = nullptr);
    /**
     * Wait for pending snaps/events to be processed by the background upload thread
     * @param timeoutMs Timeout in milliseconds. 0 means wait until uploads are finished, connection is dropped, or manager is stopped
     * @return true if the pending data was uploaded before timeout, false if not - either because of timeout, dropped connection, or shutdown
     */
    [[deprecated("Use waitForPendingUploads() to wait without a time limit (the old 0), or waitForPendingUploads(std::chrono::milliseconds)")]] bool
    waitForPendingUploads(uint64_t timeoutMs);
    /**
     * Wait for pending snaps/events to be processed by the background upload thread, without a time limit
     * @return true if the pending data was uploaded, false if not - either because of dropped connection, or shutdown
     */
    bool waitForPendingUploads();
    /**
     * Wait for pending snaps/events to be processed by the background upload thread
     * @param timeout Maximum time to wait. Zero or less does not wait. To wait without a time limit, call the overload without a timeout
     * @return true if the pending data was uploaded before timeout, false if not - either because of timeout, dropped connection, or shutdown
     */
    bool waitForPendingUploads(std::chrono::milliseconds timeout);
    /**
     * Set whether to log the responses from the server. By default, logResponse is set to false
     * @param logResponse bool
     * @return void
     */
    void setLogResponse(bool logResponse);
    /**
     * Set whether to verify the SSL certificate. By default, verifySsl is set to false
     * @param verifySsl bool
     * @return void
     */
    void setVerifySsl(bool verifySsl);
    /**
     * Set the cache directory for storing cached data. By default, the cache directory is set to /internal/private.
     * When uploadCachedOnStart is false, the cached data of earlier runs in this directory is deleted before its next use.
     * Give each EventsManager its own directory: two that share one can delete the cached data of each other.
     * @param cacheDir Cache directory
     * @return void
     */
    void setCacheDir(const std::string& cacheDir);
    /**
     * Set whether to cache data if it cannot be sent. By default, cacheIfCannotSend is set to false
     * @param cacheIfCannotSend bool
     * @return void
     */
    void setCacheIfCannotSend(bool cacheIfCannotSend);

   private:
    struct EventData {
        std::string localID;
        std::shared_ptr<proto::event::Event> event;
        std::optional<std::function<void(SendSnapCallbackResult)>> onSuccess;
        std::optional<std::function<void(SendSnapCallbackResult)>> onFailure;
    };

    struct SnapData {
        std::shared_ptr<EventData> eventData;
        std::shared_ptr<FileGroup> fileGroup;
    };

    struct UploadRetryPolicy {
        int maxAttempts = 10;
        float factor = 2.0f;
        std::chrono::milliseconds baseDelay{100};
    };

    bool fetchConfigurationLimits(const bool retryOnFail);  // retryOnFail: retry until success, unless the apiKey is empty
    void uploadFileBatch(std::deque<std::shared_ptr<SnapData>> inputSnapBatch);
    bool uploadGroup(std::shared_ptr<SnapData> snapData, dai::proto::event::FileUploadGroupResult prepareGroupResult);
    bool uploadFile(std::shared_ptr<FileData> fileData, std::string uploadUrl);
    void uploadEventBatch();
    bool checkPendingUploadsFinished();
    bool waitForPendingUploadsFor(std::optional<std::chrono::milliseconds> timeout);
    bool validateEvent(const proto::event::Event& inputEvent);
    void cacheEvents();
    void cacheSnapData(std::deque<std::shared_ptr<SnapData>>& inputSnapBatch);
    void uploadCachedEvents();
    void uploadCachedSnaps();
    bool checkForCachedData(const std::filesystem::path& directory);
    void clearCachedData();
    std::filesystem::path prepareCacheDir();  // runs a pending start-up clear, then returns the cache directory

    std::string token;
    std::string url;
    std::string sourceAppId;
    std::string sourceAppIdentifier;
    std::string sourceSerialNumber;
    float publishInterval;
    bool logResponse;
    bool verifySsl;
    std::string cacheDir;
    bool cacheIfCannotSend;
    bool uploadCachedOnStart;
    std::string cacheEntryId;
    bool clearCacheBeforeNextUse;
    std::unique_ptr<std::thread> uploadThread;
    std::mutex eventBufferMutex;
    std::mutex snapBufferMutex;
    std::mutex uploadFileBatchFuturesMutex;
    std::mutex stopThreadConditionMutex;
    std::mutex pendingUploadsMutex;
    std::mutex cacheDirMutex;
    std::atomic<bool> stopUploadThread;
    std::atomic<bool> configurationLimitsFetched;
    std::atomic<bool> connectionEstablished;
    std::atomic<bool> waitingForPendingUploads;
    std::atomic<bool> pendingUploadsFinished;
    std::condition_variable eventBufferCondition;
    std::condition_variable pendingUploadsCondition;
    std::deque<std::shared_ptr<EventData>> eventBuffer;
    std::deque<std::shared_ptr<SnapData>> snapBuffer;
    std::deque<std::future<void>> uploadFileBatchFutures;

    uint64_t maxFileSizeBytes;
    uint64_t remainingStorageBytes;
    uint64_t warningStorageBytes;
    uint64_t bytesPerHour;
    uint32_t uploadsPerHour;
    uint32_t maxGroupsPerBatch;
    uint32_t maxFilesPerGroup;
    uint32_t eventsPerHour;
    uint32_t snapsPerHour;
    uint32_t eventsPerRequest;

    UploadRetryPolicy uploadRetryPolicy;

    static constexpr int EVENT_BUFFER_MAX_SIZE = 300;

    static constexpr int EVENT_VALIDATION_NAME_LENGTH = 56;
    static constexpr int EVENT_VALIDATION_MAX_TAGS = 20;
    static constexpr int EVENT_VALIDATION_TAG_LENGTH = 56;
    static constexpr int EVENT_VALIDATION_MAX_EXTRAS = 25;
    static constexpr int EVENT_VALIDATION_EXTRA_KEY_LENGTH = 40;
    static constexpr int EVENT_VALIDATION_EXTRA_VALUE_LENGTH = 100;
    static constexpr int EVENT_VALIDATION_MAX_ASSOCIATE_FILES = 20;
};
}  // namespace utility
}  // namespace dai
