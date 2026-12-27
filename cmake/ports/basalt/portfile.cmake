vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO luxonis/basalt
    REF a148a7736ff32bde3f9fde55365f1bc4a89412c9
    SHA512 2446722a7cff7ea081bdc33d70538517ca98122c91257e5ca2788a3f7ce844e61cc8db7b812c19857023538e0bf8eb789be1fed108ef39a91bcc407de6ddef27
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
