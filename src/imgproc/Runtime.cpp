#include "imgproc/Runtime.hpp"

#include <dai_imgproc.h>

#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>

namespace dai {
namespace imgproc {

namespace {

const char* reason(std::int32_t status) {
    switch(status) {
        case DAI_ERROR_NULL:
            return "null pointer";
        case DAI_ERROR_SIZE:
            return "the image sizes do not fit together, a size or count is out of range, or the work memory could not be allocated";
        case DAI_ERROR_TYPE:
            return "wrong element type or channel count";
        case DAI_ERROR_STRIDE:
            return "the stride is smaller than a row, or the data is not aligned";
        case DAI_ERROR_OVERLAP:
            return "an output overlaps an input";
        case DAI_ERROR_ARG:
            return "invalid argument";
        case DAI_ERROR_PANIC:
            return "internal error in the kernel";
        default:
            return "unknown status";
    }
}

}  // namespace

void check(std::int32_t status, const char* function) {
    if(status != 0) {
        throw std::runtime_error(std::string("dai::imgproc::") + function + ": " + reason(status) + " (status " + std::to_string(status) + ")");
    }
}

SimdLevel setSimdCap(SimdLevel cap) {
    std::int32_t level = 0;
    check(dai_imgproc_set_simd_cap(static_cast<std::int32_t>(cap), &level), "setSimdCap");
    return static_cast<SimdLevel>(level);
}

namespace {

struct TaskContext {
    const std::function<void(int)>& task;
    std::mutex mutex;
    std::exception_ptr error;
};

extern "C" void runTask(void* context, std::int32_t index) {
    auto& c = *static_cast<TaskContext*>(context);
    try {
        c.task(index);
    } catch(...) {
        const std::lock_guard<std::mutex> lock(c.mutex);
        if(!c.error) c.error = std::current_exception();
    }
}

}  // namespace

void parallelFor(int count, double workNs, int maxThreads, const std::function<void(int)>& task) {
    TaskContext context{task, {}, nullptr};
    check(dai_imgproc_parallel_for(count, workNs, maxThreads, &runTask, &context), "parallelFor");
    if(context.error) std::rethrow_exception(context.error);
}

void parallelFor(int count, double workNs, const std::function<void(int)>& task) {
    parallelFor(count, workNs, 0, task);
}

}  // namespace imgproc
}  // namespace dai
