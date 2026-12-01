#pragma once

#if !defined(DEPTHAI_DEVICE_MANAGER_ONLY) && defined(__has_include)
    #if __has_include("depthai/build/definitions.hpp")
        #include "depthai/build/definitions.hpp"
    #endif
#endif

#ifdef DEPTHAI_TARGET_CORE
    #ifndef DEPTHAI_TARGET_OPENCV
        #undef DEPTHAI_HAVE_OPENCV_SUPPORT
    #endif
#endif

namespace dai {
namespace build {

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
constexpr static bool HAVE_OPENCV_SUPPORT = true;
#else
constexpr static bool HAVE_OPENCV_SUPPORT = false;
#endif

#ifdef DEPTHAI_HAVE_LIBUSB_SUPPORT
constexpr static bool HAVE_LIBUSB_SUPPORT = true;
#else
constexpr static bool HAVE_LIBUSB_SUPPORT = false;
#endif

}  // namespace build
}  // namespace dai