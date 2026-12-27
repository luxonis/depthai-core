vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO luxonis/basalt
    REF dd641c123ce87547234541a243daf15286f9d29b
    SHA512 4311913b06a7a2fdc81d0e9b599bad2539f348c382e8bae3bc9684d455b5aed9c632cc901b271f419ed4c871ab725da77fd7d0ec3ae346975cb18811d14f2ace
    HEAD_REF depthai
)
set(BASALT_RVC4_OPTIONS "")
if(NOT "opencv-tbb" IN_LIST FEATURES AND NOT TARGET_TRIPLET MATCHES "rvc4")
    message(FATAL_ERROR "basalt without the opencv-tbb feature uses the RVC4 sysroot's OpenCV and TBB: RVC4 triplets only")
endif()
if(TARGET_TRIPLET MATCHES "rvc4")
    set(BASALT_RVC4_OPTIONS "-DCMAKE_PROJECT_INCLUDE=${CMAKE_CURRENT_LIST_DIR}/rvc4.cmake")
    if(NOT "opencv-tbb" IN_LIST FEATURES)
        list(APPEND BASALT_RVC4_OPTIONS -DBASALT_SYSROOT_OPENCV=ON)
    endif()
endif()
vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
		-DBASALT_SDK_ONLY=ON
		${BASALT_RVC4_OPTIONS}
)

vcpkg_cmake_install()

vcpkg_cmake_config_fixup(PACKAGE_NAME basalt_sdk CONFIG_PATH "lib/cmake/basalt_sdk")
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
