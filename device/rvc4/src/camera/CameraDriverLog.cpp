#include "CameraDriverLog.hpp"

#include <android/log.h>
#include <dlfcn.h>
#include <log/log.h>

#include <atomic>
#include <string_view>

namespace {

std::atomic<bool> cameraDriverLogVerbose{true};  // Until the host sets the log level, so logcat keeps the start of the driver

bool isCameraDriverChatter(int priority, std::string_view tag, std::string_view text) {
    if(tag != "CamX" && tag != "CHIUSECASE") return false;
    return priority < ANDROID_LOG_ERROR || text.substr(0, 7) == "[REQMAP";  // CamX logs its per-frame request mapping as an error
}

}  // namespace

namespace dai {
namespace gate {

void setCameraDriverLogVerbose(bool verbose) {
    cameraDriverLogVerbose = verbose;
}

}  // namespace gate
}  // namespace dai

extern "C" __attribute__((visibility("default"))) int __android_log_buf_write(int bufID, int prio, const char* tag, const char* text) {
    static const auto next = reinterpret_cast<decltype(&__android_log_buf_write)>(dlsym(RTLD_NEXT, "__android_log_buf_write"));
    if(!cameraDriverLogVerbose && tag != nullptr && text != nullptr && isCameraDriverChatter(prio, tag, text)) return 1;
    return next(bufID, prio, tag, text);
}
