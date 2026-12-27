# Injected after project(basalt) for RVC4 triplets (see portfile): basalt reads CMAKE_CXX_FLAGS right after project().
# The RVC4 toolchain's -finline-limit=64, plus PLT calls under -fPIC, keep Eigen's small fixed-size kernels out of
# line: ~7 % of VIO CPU on device.
# -mcpu=cortex-a78: tuning for the big cores (A710/A715/X3) without SVE (the kernel exposes none); runs on the A510s too.
string(APPEND CMAKE_CXX_FLAGS " -finline-limit=600 -fno-semantic-interposition -mcpu=cortex-a78")
# Firmware build: OpenCV comes from the sysroot, whose CMake export needs the same fix as the firmware's own.
if(BASALT_SYSROOT_OPENCV)
    include("${CMAKE_CURRENT_LIST_DIR}/../../../device/rvc4/cmake/SysrootOpenCV.cmake")
    depthai_device_fix_sysroot_opencv("${CMAKE_SYSROOT}" "${CMAKE_BINARY_DIR}/sysroot-fixes")
endif()
