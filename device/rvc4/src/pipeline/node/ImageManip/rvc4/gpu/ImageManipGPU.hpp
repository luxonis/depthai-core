#pragma once

#include <CL/cl.h>
#include <CL/cl_ext.h>
#if defined(__has_include)
    #if __has_include(<CL/cl_ext_qcom.h>)
        #include <CL/cl_ext_qcom.h>
        #define DEPTHAI_HAVE_CL_EXT_QCOM 1
    #endif
#endif

#if defined(CL_MEM_EXT_HOST_PTR_QCOM) && !defined(CL_MEM_DMABUF_HOST_PTR_QCOM)  // cl_qcom_dmabuf_host_ptr is missing in the Khronos headers
    #define CL_MEM_DMABUF_HOST_PTR_QCOM 0x411D
typedef struct _cl_mem_dmabuf_host_ptr {
    cl_mem_ext_host_ptr ext_host_ptr;
    int dmabuf_filedesc;
    void* dmabuf_hostptr;
} cl_mem_dmabuf_host_ptr;
#endif

#include <algorithm>
#include <cstddef>
#include <exception>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "depthai/utility/OffsetMemory.hpp"
#include "imgproc/Gpu.hpp"

namespace dai::gate::utility {

class CachedBuffer {
   public:
    cl_mem buffer = nullptr;
    std::size_t sizeBytes = 0;
    cl_mem_flags flags = 0;
    void* hostPtr = nullptr;
    int dmaBufFd = -1;
    bool usesExternalImport = false;
    std::weak_ptr<void> externalMemory;

    CachedBuffer() = default;
    CachedBuffer(CachedBuffer&&) = default;
    CachedBuffer& operator=(CachedBuffer&&) = default;
    CachedBuffer(const CachedBuffer&) = delete;
    CachedBuffer& operator=(const CachedBuffer&) = delete;

    bool matches(std::size_t requestedBytes,
                 cl_mem_flags requestedFlags,
                 bool externalImport,
                 const void* requestedHostPtr,
                 int requestedDmaBufFd,
                 const std::shared_ptr<void>& requestedAllocation) const {
        if(buffer == nullptr) return false;                                       // nothing cached
        if(sizeBytes != requestedBytes || flags != requestedFlags) return false;  // different shape
        if(usesExternalImport != externalImport) return false;                    // different kind of buffer
        if(!externalImport) return true;                                          // staged copy: any host memory fits
        if(requestedAllocation == nullptr) return false;  // Compare owners, not address and fd: those can be reused, a live control block cannot
        if(externalMemory.owner_before(requestedAllocation) || requestedAllocation.owner_before(externalMemory)) return false;
        return hostPtr == requestedHostPtr && dmaBufFd == requestedDmaBufFd;      // zero-copy: must be the same DMA buffer
    }

    void release() {
        if(buffer != nullptr) {
            clReleaseMemObject(buffer);
            buffer = nullptr;
        }
        externalMemory.reset();
        sizeBytes = 0;
        flags = 0;
        hostPtr = nullptr;
        dmaBufFd = -1;
        usesExternalImport = false;
    }
    ~CachedBuffer() {
        release();
    }
};

using ImportedBuffers = std::vector<std::unique_ptr<CachedBuffer>>;

inline CachedBuffer& findImport(
    ImportedBuffers& imports, std::size_t bytes, cl_mem_flags flags, const void* hostPtr, int fd, const std::shared_ptr<void>& owner) {
    imports.erase(std::remove_if(imports.begin(), imports.end(), [](const auto& cached) { return cached->externalMemory.expired(); }), imports.end());
    const auto found =
        std::find_if(imports.begin(), imports.end(), [&](const auto& cached) { return cached->matches(bytes, flags, true, hostPtr, fd, owner); });
    if(found != imports.end()) {
        std::rotate(found, std::next(found), imports.end());  // Keep the last used at the end: a buffer bound for the current frame is never evicted
        return *imports.back();
    }
    if(imports.size() >= 64) imports.erase(imports.begin());  // More than the 48 buffers of the largest camera pool
    return *imports.emplace_back(std::make_unique<CachedBuffer>());
}

class ClExecutionError : public std::runtime_error {
    using std::runtime_error::runtime_error;
};

#if defined(CL_MEM_EXT_HOST_PTR_QCOM) && (defined(CL_MEM_ION_HOST_PTR_QCOM) || defined(CL_MEM_DMABUF_HOST_PTR_QCOM))
struct ExternalMemoryInfo {
    int dmaBufFd = -1;
    void* hostPtr = nullptr;
    cl_uint hostCachePolicy = CL_MEM_HOST_WRITEBACK_QCOM;
    std::shared_ptr<void> allocationOwner;
};

std::optional<ExternalMemoryInfo> getExternalMemoryInfo(const std::shared_ptr<OffsetMemory>& memory);
#endif

std::size_t getMaxBufferSize(cl_device_id device);

void validateBufferSize(cl_device_id device, std::size_t sizeBytes, const char* what);

void checkStatus(cl_int status, const char* what);

std::string getDeviceExtensions(cl_device_id device);

bool hasExtensionToken(const std::string& extensionList, const char* extension);

std::string getBuildLog(cl_program builtProgram, cl_device_id builtDevice);

}  // namespace dai::gate::utility

namespace dai::gate::gpu {

bool ready();

std::shared_ptr<const imgproc::gpu::Buffer> importOf(imgproc::gpu::ImportCache& cache, const std::shared_ptr<OffsetMemory>& memory);

}  // namespace dai::gate::gpu
