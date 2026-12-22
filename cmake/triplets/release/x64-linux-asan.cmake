# x64-linux for the asan-ubsan toolchain (cmake/toolchain/asan-ubsan.cmake). CMakeLists.txt selects it with
# that toolchain. The ports of the protobuf stack get AddressSanitizer: with ASan, protobuf's RepeatedField
# marks [size, capacity) of its buffer as container-overflow in every object that instantiates its templates
# (ABSL_ANNOTATE_CONTIGUOUS_CONTAINER in repeated_field.h). A libprotobuf built without ASan writes into
# that region without unpoisoning it, and ASan reports a false container-overflow in the instrumented
# library. The same instrumentation on both sides keeps the annotations consistent. The other ports have
# no such annotations and stay as in x64-linux.cmake.
set(VCPKG_TARGET_ARCHITECTURE x64)
set(VCPKG_CRT_LINKAGE dynamic)
set(VCPKG_LIBRARY_LINKAGE static)
set(VCPKG_BUILD_TYPE release)

if(PORT MATCHES "libusb|ffmpeg")
    set(VCPKG_LIBRARY_LINKAGE dynamic)
    set(VCPKG_FIXUP_ELF_RPATH ON)
endif()

if(PORT MATCHES "^(abseil|protobuf|utf8-range)$")
    set(VCPKG_C_FLAGS "-fsanitize=address -fno-omit-frame-pointer")
    set(VCPKG_CXX_FLAGS "-fsanitize=address -fno-omit-frame-pointer")
    set(VCPKG_LINKER_FLAGS "-fsanitize=address")
endif()

set(VCPKG_CMAKE_SYSTEM_NAME Linux)
