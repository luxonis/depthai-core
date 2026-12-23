#pragma once

#include <CL/cl.h>
#include <CL/cl_ext.h>
#if defined(__has_include)
    #if __has_include(<CL/cl_ext_qcom.h>)
        #include <CL/cl_ext_qcom.h>
        #define DEPTHAI_HAVE_CL_EXT_QCOM 1
    #endif
#endif

#include <cstddef>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "depthai/utility/OffsetMemory.hpp"
#include "imgproc/Gpu.hpp"

namespace dai::gate::utility {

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
