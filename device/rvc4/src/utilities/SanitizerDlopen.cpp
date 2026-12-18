#include <dlfcn.h>

extern "C" void* dlopen(const char* filename, int flags) noexcept {
    using DlopenFunction = void* (*)(const char*, int);
    static const auto nextDlopen = reinterpret_cast<DlopenFunction>(dlsym(RTLD_NEXT, "dlopen"));
    return nextDlopen(filename, flags & ~RTLD_DEEPBIND);
}
