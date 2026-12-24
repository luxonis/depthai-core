#pragma once

#include <hardware/camera3.h>

#include <condition_variable>
#include <mutex>
#include <optional>
#include <vector>

#define GRALLOC_USAGE_SW_READ_OFTEN 0x00000003  // From qmmf-sdk common/memory/qmmf_memory_interface.h
#define GRALLOC_USAGE_SW_WRITE_OFTEN 0x00000030
#define GRALLOC_USAGE_HW_FB 0x00001000
#define GRALLOC_USAGE_HW_VIDEO_ENCODER 0x00010000

class CameraPool {
   public:
    static constexpr int kDefaultMaxFrames = 32;
    static constexpr size_t kDefaultMaxSize = 10ul * 1024 * 1024 * 1024;  // 10GB per stream

    struct private_handle_t : public native_handle {  // Must match the camera HAL of the device OS
        enum { PRIV_FLAGS_FRAMEBUFFER = 0x00000001, PRIV_FLAGS_VIDEO_ENCODER = 0x00010000 };

        int fd;
        int flags;
        unsigned int size;
        unsigned int offset;
        int bufferType;
        int format;
        int width;             // holds aligned width of the actual buffer allocated
        int height;            // holds aligned height of the  actual buffer allocated
        int unaligned_width;   // holds width client asked to allocate
        int unaligned_height;  // holds height client asked to allocate

        static const int sNumFds = 2;
        static inline int sNumInts() {
            return (((sizeof(private_handle_t) - sizeof(native_handle_t)) / sizeof(int)) - sNumFds);
        }

        private_handle_t(int fd, unsigned int size, int flags, int bufferType, int format, int width, int height)
            : fd(fd),
              flags(flags),
              size(size),
              offset(0),
              bufferType(bufferType),
              format(format),
              width(width),
              height(height),
              unaligned_width(width),
              unaligned_height(height){};

        ~private_handle_t(){};
    };

    CameraPool(std::optional<int> numFramesPoolOutputs, std::optional<int> maxSizePoolOutputs);

    static bool isRawHalFormat(int format) {
        return format == HAL_PIXEL_FORMAT_RAW16 || format == HAL_PIXEL_FORMAT_RAW10 || format == HAL_PIXEL_FORMAT_RAW_OPAQUE;
    }

    static int camxRawOpaqueStride(int width) {
        return (width * 5 / 4 + 79) / 80 * 80;
    }

    camera3_stream_buffer_t getFreeBuffer(camera3_stream_t* stream);
    std::vector<camera3_stream_buffer_t> getFreeBuffersAny(std::vector<camera3_stream_t>& streams);  // One per stream that has one; waits while none has
    void returnBuffer(const camera3_stream_buffer_t* buffer);
    void stop();  // Ends the waits in getFreeBuffersAny(), which then returns no buffers: the request loop is ending
    bool isScratch(const camera3_stream_buffer_t* buffer);
    struct gbm_bo* getBo(const camera3_stream_buffer_t* buffer);
    size_t getCurrentReservedBuffers();
    void printBufferStats();

   private:
    struct BufferWrap {
        camera3_stream_buffer_t buffer;
        struct gbm_bo* bo;
        std::chrono::time_point<std::chrono::steady_clock> lastUsed;
        bool scratch{false};  // keeps requests going while every output is held downstream, never sent downstream
        bool inHal{false};    // probably better to do this without the wrap with the fences in camera3_stream_buffer_t
    };

    std::mutex bufferPoolLock;
    std::vector<BufferWrap> bufferPool;
    size_t maxSize{kDefaultMaxSize};
    int maxFrames{kDefaultMaxFrames};
    std::condition_variable freeBufferWait;
    bool stopped{false};  // guarded by bufferPoolLock

    static buffer_handle_t* allocateBuffer(int32_t buf_width, int32_t buf_height, int format, BufferWrap& buf);
    void getUsedResources(camera3_stream_t* stream, int& curFrames, size_t& curSize, size_t& oneSize, bool scratch = false);  // Caller must hold bufferPoolLock
    std::optional<camera3_stream_buffer_t> takeFreeBuffer(camera3_stream_t* stream, bool scratch = false);                    // Caller must hold bufferPoolLock
};
