cmake_minimum_required(VERSION 3.20)

include(cmake/depthaiOptions.cmake)
if(DEPTHAI_OKVIS_SUPPORT AND NOT DEPTHAI_OPENCV_SUPPORT)
    message(FATAL_ERROR "DEPTHAI_OKVIS_SUPPORT requires DEPTHAI_OPENCV_SUPPORT=ON.")
endif()
if(CMAKE_TOOLCHAIN_FILE)
    message(STATUS "Toolchain file specified: ${CMAKE_TOOLCHAIN_FILE}")
else()
    message(STATUS "No toolchain file specified.")
endif()

if(WIN32)
    add_compile_options(/MP)
    add_compile_options(/Ob2) # perform more aggresive function inlining to reduce the number of exported symbols, adopted from https://github.com/tensorflow/tensorflow/pull/10962
    set(CMAKE_DEBUG_POSTFIX "d" CACHE STRING "Postfix for debug libraries" FORCE)
endif()

find_program(CCACHE_PROGRAM ccache)

set(CMAKE_POLICY_VERSION_MINIMUM 3.5) # Support for CMake 4

if(CCACHE_PROGRAM)
    message(STATUS "Using ccache: ${CCACHE_PROGRAM}")

    set_property(GLOBAL PROPERTY RULE_LAUNCH_COMPILE "${CCACHE_PROGRAM}")
    set_property(GLOBAL PROPERTY RULE_LAUNCH_LINK "${CCACHE_PROGRAM}")
endif()


# CMP0074 dictates that find_package searches environment variable "[packageName]_ROOT" along with regular variable [packageName]_ROOT
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW) # Only introduced in 3.12
endif()

if(POLICY CMP0028)
  cmake_policy(SET CMP0028 NEW)
endif()

if(DEPTHAI_BOOTSTRAP_VCPKG)
    if(CMAKE_TOOLCHAIN_FILE AND NOT CMAKE_TOOLCHAIN_FILE MATCHES "generated/toolchain.cmake$")
        get_filename_component(_abs_toolchain "${CMAKE_TOOLCHAIN_FILE}" ABSOLUTE)
        set(VCPKG_CHAINLOAD_TOOLCHAIN_FILE "${_abs_toolchain}" CACHE STRING "Toolchain to chainload" FORCE)
    endif()

    message(STATUS "Including vcpkg.cmake")
    include(cmake/vcpkg.cmake)
    include(cmake/depthaiVcpkgFeatures.cmake)

    # The ASan toolchains need the ports of the protobuf stack built with ASan as well, so that their
    # container-overflow annotations match the ones of the library: cmake/triplets/x64-linux-asan.cmake
    if(VCPKG_CHAINLOAD_TOOLCHAIN_FILE MATCHES "/(asan|asan-ubsan)\\.cmake$")
        cmake_host_system_information(RESULT _host_platform QUERY OS_PLATFORM)
        if(VCPKG_TARGET_TRIPLET)
            if(NOT VCPKG_TARGET_TRIPLET MATCHES "-asan$")
                message(WARNING "The vcpkg triplet ${VCPKG_TARGET_TRIPLET} builds the ports without ASan: ASan reports false "
                                "container-overflow errors in protobuf, see cmake/triplets/x64-linux-asan.cmake")
            endif()
        elseif(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux" AND _host_platform STREQUAL "x86_64")
            set(VCPKG_TARGET_TRIPLET "x64-linux-asan" CACHE STRING "Vcpkg target triplet (ex. x86-windows)" FORCE)
            message(STATUS "Sanitizer toolchain: using vcpkg triplet ${VCPKG_TARGET_TRIPLET}")
        else()
            message(WARNING "No vcpkg triplet with ASan for this platform: ASan reports false container-overflow "
                            "errors in protobuf, see cmake/triplets/x64-linux-asan.cmake")
        endif()
    endif()
else()
    message(STATUS "DEPTHAI_BOOTSTRAP_VCPKG is OFF")
endif()

# Minimal supported macOS version. Default: the major version of the macOS that builds, at least 11.0, as Homebrew
# builds its libraries: a build that links libraries of the system (for example OpenCV of Homebrew) runs only on that
# macOS anyway. The Python wheels set 11.0 (setup.py). For binaries for older macOS: -D CMAKE_OSX_DEPLOYMENT_TARGET=11.0
# or the environment variable MACOSX_DEPLOYMENT_TARGET.
if(CMAKE_HOST_APPLE AND NOT DEFINED CMAKE_OSX_DEPLOYMENT_TARGET AND "$ENV{MACOSX_DEPLOYMENT_TARGET}" STREQUAL "")
    execute_process(COMMAND sw_vers -productVersion OUTPUT_VARIABLE _macos_version OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    string(REGEX MATCH "^[0-9]+" _macos_major "${_macos_version}")
    set(_deployment_target 11.0)
    if(_macos_major GREATER 11)
        set(_deployment_target "${_macos_major}.0")
    endif()
    set(CMAKE_OSX_DEPLOYMENT_TARGET "${_deployment_target}" CACHE STRING "Minimum macOS version of the build")
endif()

# Set type to canonicalize relative paths for user-provided toolchain
set(CMAKE_TOOLCHAIN_FILE "" CACHE FILEPATH "CMake toolchain path")

# Create a custom toolchain to pass certain options to dependencies
set(gen_toolchain "${CMAKE_CURRENT_BINARY_DIR}/generated/toolchain.cmake")

if(EXISTS "${gen_toolchain}" AND ("${_INTERNAL_DEPTHAI_ORIGINAL_CMAKE_TOOLCHAIN_FILE}" STREQUAL "${CMAKE_TOOLCHAIN_FILE}" OR NOT "${CMAKE_TOOLCHAIN_FILE}" STREQUAL ""))
    message(STATUS "Using existing generated toolchain")
else()
    message(STATUS "Generating new toolchain...")
    configure_file(
        "${CMAKE_CURRENT_LIST_DIR}/cmake/toolchain/custom.cmake.in"
        "${gen_toolchain}"
        @ONLY
    )
endif()

set(CMAKE_TOOLCHAIN_FILE "${gen_toolchain}" CACHE STRING "" FORCE)
if(DEFINED _INTERNAL_DEPTHAI_ORIGINAL_CMAKE_TOOLCHAIN_FILE)
    message(STATUS "Using specified toolchain file: ${_INTERNAL_DEPTHAI_ORIGINAL_CMAKE_TOOLCHAIN_FILE} combined into: ${CMAKE_TOOLCHAIN_FILE}")
else()
    message(STATUS "Using toolchain file: ${CMAKE_TOOLCHAIN_FILE}")
endif()

# Create depthai project
project(depthai VERSION "3.13.0" LANGUAGES CXX C)
set(DEPTHAI_PRE_RELEASE_TYPE "") # Valid options are "alpha", "beta", "rc", ""
set(DEPTHAI_PRE_RELEASE_VERSION "0") # Valid options are "0", "1", "2", ...

# Set DEPTHAI_VERSION universally, not conditionally
if(DEPTHAI_PRE_RELEASE_TYPE STREQUAL "")
    set(DEPTHAI_VERSION ${PROJECT_VERSION})
else()
    set(DEPTHAI_VERSION ${PROJECT_VERSION}-${DEPTHAI_PRE_RELEASE_TYPE}.${DEPTHAI_PRE_RELEASE_VERSION})
endif()

get_directory_property(has_parent PARENT_DIRECTORY)
if(has_parent)
    set(DEPTHAI_VERSION ${DEPTHAI_VERSION} PARENT_SCOPE)  # Set in parent scope if there's a parent
endif()

# Set default build type depending on context
set(default_build_type "Release")
if(EXISTS "${CMAKE_SOURCE_DIR}/.git" AND NOT DEFINED ENV{CI})
    set(default_build_type "Debug")
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "Setting build type to '${default_build_type}' as none was specified.")
    set(CMAKE_BUILD_TYPE "${default_build_type}" CACHE STRING "Choose the type of build." FORCE)
    # Set the possible values of build type for cmake-gui
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

# Set to export compile commands for tools like clang-tidy and format
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Add module path
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}/cmake/")
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}/cmake/sanitizers")

# Force Colored output when using Ninja
# Global option - affects all targets
option(FORCE_COLORED_OUTPUT "Always produce ANSI-colored output (GNU/Clang only)" OFF)
if(FORCE_COLORED_OUTPUT)
    if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "GNU")
       add_compile_options(-fdiagnostics-color=always)
    elseif("${CMAKE_CXX_COMPILER_ID}" STREQUAL "Clang")
       add_compile_options(-fcolor-diagnostics)
    endif()
endif()

# Specify exporting all symbols on Windows
if(WIN32 AND BUILD_SHARED_LIBS)
    set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON CACHE BOOL "")
endif()

### Constants
set(PROJECT_EXPORT_GROUP "${PROJECT_NAME}Targets")

## Check if cloned or sources
find_package(Git)
if(GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse --show-toplevel
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        RESULT_VARIABLE _git_root_dir_error
        OUTPUT_VARIABLE _git_root_dir
        ERROR_QUIET
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    set(DEPTHAI_DOWNLOADED_SOURCES ON)
    if(_git_root_dir_error EQUAL 0 AND "${_git_root_dir}" STREQUAL "${CMAKE_CURRENT_LIST_DIR}")
        set(DEPTHAI_DOWNLOADED_SOURCES OFF)
    endif()
    message(DEBUG "Git root dir (${_git_root_dir_error}): ${_git_root_dir}")
    message(DEBUG "DepthAI as downloaded sources: ${DEPTHAI_DOWNLOADED_SOURCES}")
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        OUTPUT_VARIABLE BUILD_COMMIT
        ERROR_QUIET
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    execute_process(
        COMMAND ${GIT_EXECUTABLE} show -s --format=%ci ${BUILD_COMMIT}
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        OUTPUT_VARIABLE BUILD_COMMIT_DATETIME
        ERROR_QUIET
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
endif()

### Get and find dependencies


# Include project dependencies
set(DEPTHAI_DEPENDENCY_INCLUDE "" CACHE FILEPATH "Optional cmake file to append to dependency processing, e.g. additional find_package()")
include(depthaiDependencies)

# Add threads preference
set(THREADS_PREFER_PTHREAD_FLAG ON)


# TODO Remove shared naming
set(DEPTHAI_SHARED_3RDPARTY_INCLUDE
    ${CMAKE_CURRENT_LIST_DIR}/include/3rdparty/
)
# Add depthai-bootloader-shared
include(${CMAKE_CURRENT_LIST_DIR}/shared/depthai-bootloader-shared.cmake)

if(DEPTHAI_ENABLE_KOMPUTE)
    add_subdirectory(shaders)

    list(APPEND targets_to_export shaders)
endif()

# Add flags helpers
include(Flags)

include(depthaiRust)

### End of dependencies

set(TARGET_CORE_NAME ${PROJECT_NAME}-core)
set(TARGET_CORE_ALIAS core)

########################
# OpenCV Support 1
########################
set(THIRDPARTY_OPENCV_LIBRARIES "" CACHE STRING "Optional libraries to link OpenCV support, e.g. TBB::tbb")
set(TARGET_OPENCV_NAME ${PROJECT_NAME}-opencv)
set(TARGET_OPENCV_ALIAS opencv)
if(DEPTHAI_OPENCV_SUPPORT)
    set(REQUIRED_OPENCV_LIBRARIES "opencv_core" "opencv_imgproc" "opencv_videoio" "opencv_highgui" "opencv_calib3d" "opencv_features2d")
    set(OPENCV_SUPPORT_AVAILABLE ${OpenCV_FOUND})
    foreach(lib ${REQUIRED_OPENCV_LIBRARIES})
        if(NOT (lib IN_LIST OpenCV_LIBS))
            set(OPENCV_SUPPORT_AVAILABLE FALSE)
        endif()
    endforeach()

    if(OPENCV_SUPPORT_AVAILABLE)
        # Add public compile definition indicating that OpenCV support is available
        set(DEPTHAI_HAVE_OPENCV_SUPPORT ON)

        message(STATUS "OpenCV and required libraries (${REQUIRED_OPENCV_LIBRARIES}) found. OpenCV Support enabled")
    else()
        message(STATUS "OpenCV or required libraries (${REQUIRED_OPENCV_LIBRARIES}) not found. OpenCV Support disabled")
    endif()
endif()

########################
# PCL Support 1
########################
set(TARGET_PCL_NAME ${PROJECT_NAME}-pcl)
set(TARGET_PCL_ALIAS pcl)
if(DEPTHAI_PCL_SUPPORT)
    if(PCL_FOUND)
        # Add public compile definition indicating that PCL support is available
        set(DEPTHAI_HAVE_PCL_SUPPORT ON)

        message(STATUS "PCL found. PCL Support enabled")
    else()
        message(STATUS "PCL not found. PCL Support disabled")
    endif()
endif()

########################
# RTABMap Support 1
########################
set(THIRDPARTY_RTABMAP_LIBRARIES "rtabmap::utilite" CACHE STRING "Optional libraries to link RTABMap support, e.g. TBB::tbb")
set(TARGET_RTABMAP_NAME ${PROJECT_NAME}-rtabmap)
set(TARGET_RTABMAP_ALIAS rtabmap)
if(DEPTHAI_RTABMAP_SUPPORT)
    if(${RTABMap_FOUND})
        set(DEPTHAI_HAVE_RTABMAP_SUPPORT ON)
        message(STATUS "RTABMAP found. RTABMAP Support enabled")
    else()
        message(WARNING "RTABMAP not found. RTABMAP Support disabled")
    endif()
endif()

########################
# Basalt Support 1
########################
set(THIRDPARTY_BASALT_LIBRARIES "basalt_sdk::basalt_sdk" CACHE STRING "Optional libraries to link Basalt support, e.g. TBB::tbb")
set(TARGET_BASALT_NAME ${PROJECT_NAME}-basalt)
set(TARGET_BASALT_ALIAS basalt)
if(DEPTHAI_BASALT_SUPPORT)
    if(${basalt_sdk_FOUND})
        set(DEPTHAI_HAVE_BASALT_SUPPORT ON)
        message(STATUS "Basalt found. Basalt Support enabled")
    else()
        message(WARNING "Basalt not found. Basalt Support disabled")
    endif()
endif()

########################
# OKVIS2 Support 1
########################
set(THIRDPARTY_OKVIS_LIBRARIES "okvis::okvis_multisensor_processing" CACHE STRING "Optional libraries to link OKVIS2 support")
set(TARGET_OKVIS_NAME ${PROJECT_NAME}-okvis)
set(TARGET_OKVIS_ALIAS okvis)
set(TARGET_OKVIS_SOURCES src/okvis/OkvisSLAM.cpp src/utility/ImuResampler.cpp)
if(DEPTHAI_OKVIS_SUPPORT)
    if(NOT DEPTHAI_HAVE_OPENCV_SUPPORT)
        message(FATAL_ERROR "DEPTHAI_OKVIS_SUPPORT requires the OpenCV modules listed above.")
    endif()
    if(${okvis_FOUND})
        set(DEPTHAI_HAVE_OKVIS_SUPPORT ON)
        message(STATUS "OKVIS2 found. OKVIS2 Support enabled")
    else()
        message(WARNING "OKVIS2 not found. OKVIS2 Support disabled")
    endif()
endif()

# Create core library
# Sources of depthai::device-manager (bootloader, XLink, embedded resources, logging); also part of depthai::core
set(DEPTHAI_DEVICE_MANAGER_SOURCES
    src/device/DeviceBootloader.cpp
    src/device/Platform.cpp
    src/device/Version.cpp
    src/xlink/XLinkConnection.cpp
    src/xlink/XLinkStream.cpp
    src/openvino/OpenVINO.cpp
    src/openvino/BlobReader.cpp
    src/utility/Resources.cpp
    src/utility/Initialization.cpp
    src/utility/XLinkGlobalProfilingLogger.cpp
    src/utility/Logging.cpp
    src/utility/LogCallback.cpp
    src/utility/Environment.cpp
    src/utility/Platform.cpp
    src/utility/ArchiveUtil.cpp
    src/utility/Serialization.cpp
    src/utility/Checksum.cpp
    src/utility/Memory.cpp
    src/utility/SharedMemory.cpp
    src/utility/VectorMemory.cpp
    src/utility/MemoryWrappers.cpp
    src/bspatch/bspatch.c
)

# json conversions and str() of the types that the public headers declare with DEPTHAI_SERIALIZE*_DECL
set(DEPTHAI_SERIALIZATION_SOURCES
    src/utility/serialization/Common.cpp
    src/utility/serialization/Datatypes.cpp
    src/utility/serialization/Device.cpp
    src/utility/serialization/Pipeline.cpp
    src/utility/serialization/Properties.cpp
)

set(DEPTHAI_IMGPROC_SOURCES
    src/imgproc/Arith.cpp
    src/imgproc/Calib.cpp
    src/imgproc/Color.cpp
    src/imgproc/Contour.cpp
    src/imgproc/Convert.cpp
    src/imgproc/Depth.cpp
    src/imgproc/Estimate.cpp
    src/imgproc/Features.cpp
    src/imgproc/Filter.cpp
    src/imgproc/FrameViews.cpp
    src/imgproc/Geometry.cpp
    src/imgproc/Image.cpp
    src/imgproc/ImageView.cpp
    src/imgproc/Lut.cpp
    src/imgproc/Points.cpp
    src/imgproc/Region.cpp
    src/imgproc/Remap.cpp
    src/imgproc/Resize.cpp
    src/imgproc/Runtime.cpp
    src/imgproc/Stitch.cpp
    src/imgproc/Tensor.cpp
    src/imgproc/Warp.cpp
)
if(DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4 OR DEPTHAI_BUILD_TESTS)
    list(APPEND DEPTHAI_IMGPROC_SOURCES src/imgproc/Gpu.cpp)
endif()

set(TARGET_CORE_SOURCES
    # depthai-bootloader-shared sources
    "${DEPTHAI_BOOTLOADER_SHARED_SOURCES}"
    ${DEPTHAI_SERIALIZATION_SOURCES}
    ${DEPTHAI_IMGPROC_SOURCES}
    # sources shared with depthai::device-manager
    "${DEPTHAI_DEVICE_MANAGER_SOURCES}"
    # sources
    src/common/ModelType.cpp
    src/common/WorldConstraints.cpp
    src/device/CrashDump.cpp
    src/device/CrashDumpManager.cpp
    src/device/Device.cpp
    src/device/DeviceBase.cpp
    src/device/HealthCheck.cpp
    # src/device/CallbackHandler.cpp
    src/device/CalibrationHandler.cpp
    src/pipeline/Pipeline.cpp
    src/pipeline/PipelineStateApi.cpp
    src/pipeline/AssetManager.cpp
    src/pipeline/MessageQueue.cpp
    src/pipeline/Node.cpp
    src/pipeline/InputQueue.cpp
    src/pipeline/ThreadedNode.cpp
    src/pipeline/ThreadedHostNode.cpp
    src/pipeline/DeviceNode.cpp
    src/pipeline/DeviceNodeGroup.cpp
    src/pipeline/node/internal/PipelineEventAggregation.cpp
    src/pipeline/node/internal/PipelineStateMerge.cpp
    src/pipeline/node/internal/XLinkIn.cpp
    src/pipeline/node/internal/XLinkOut.cpp
    src/pipeline/node/ColorCamera.cpp
    src/pipeline/node/Camera.cpp
    src/pipeline/node/Thermal.cpp
    src/pipeline/node/ToF.cpp
    src/pipeline/node/MessageDemux.cpp
    src/pipeline/node/MonoCamera.cpp
    src/pipeline/node/StereoDepth.cpp
    src/pipeline/node/Sync.cpp
    src/pipeline/node/NeuralNetwork.cpp
    src/pipeline/node/ImageManip.cpp
    src/pipeline/node/Warp.cpp
    src/pipeline/node/VideoEncoder.cpp
    src/pipeline/node/DetectionNetwork.cpp
    src/pipeline/node/Script.cpp
    src/pipeline/node/BenchmarkIn.cpp
    src/pipeline/node/BenchmarkOut.cpp
    src/pipeline/node/SpatialDetectionNetwork.cpp
    src/pipeline/node/SystemLogger.cpp
    src/pipeline/node/SpatialLocationCalculator.cpp
    src/pipeline/node/AprilTag.cpp
    src/pipeline/node/ObjectTracker.cpp
    src/pipeline/node/IMU.cpp
    src/pipeline/node/EdgeDetector.cpp
    src/pipeline/node/SPIIn.cpp
    src/pipeline/node/SPIOut.cpp
    src/pipeline/node/FeatureTracker.cpp
    src/pipeline/node/Align.cpp
    src/pipeline/node/ImageAlign.cpp
    src/pipeline/node/Stitching.cpp
    src/pipeline/utilities/Stitching/Stitching.cpp
    src/pipeline/utilities/Stitching/FixedBlender.cpp
    src/pipeline/utilities/Stitching/FixedPanoramaCompositor.cpp
    src/pipeline/utilities/Stitching/PanoramaRegistration.cpp
    src/pipeline/utilities/Stitching/PlanarStitcher.cpp
    src/pipeline/node/ToF.cpp
    src/pipeline/node/DetectionParser.cpp
    src/pipeline/node/SegmentationParser.cpp
    src/pipeline/utilities/DetectionParser/DetectionParserUtils.cpp
    src/pipeline/utilities/SpatialLocationCalculator/SpatialUtils.cpp
    src/pipeline/utilities/Alignment/AlignmentUtilities.cpp
    src/pipeline/utilities/Alignment/FrameRemap.cpp
    src/pipeline/utilities/Alignment/PointRemap.cpp
    src/pipeline/utilities/Alignment/StereoMatrices.cpp
    src/pipeline/utilities/SegmentationParser/SegmentationParserUtils.cpp
    src/pipeline/node/UVC.cpp
    src/pipeline/node/internal/XLinkInHost.cpp
    src/pipeline/node/internal/XLinkOutHost.cpp
    src/pipeline/node/host/HostNode.cpp
    src/pipeline/node/host/RGBD.cpp
    src/pipeline/node/Vpp.cpp
    src/pipeline/node/Gate.cpp
    src/pipeline/datatype/DatatypeEnum.cpp
    src/pipeline/datatype/ADataType.cpp
    src/pipeline/node/PointCloud.cpp
    src/pipeline/node/NeuralDepth.cpp
    src/pipeline/node/Depth.cpp
    src/pipeline/node/GPUStereo.cpp
    src/pipeline/node/NeuralAssistedStereo.cpp
    src/beta/node/ToFStereoFusion.cpp
    src/pipeline/node/Rectification.cpp
    src/pipeline/datatype/Buffer.cpp
    src/pipeline/datatype/Transformable.cpp
    src/pipeline/datatype/ImgFrame.cpp
    src/pipeline/datatype/ImgTransformations.cpp
    src/pipeline/datatype/Extrinsics.cpp
    src/pipeline/datatype/EncodedFrame.cpp
    src/pipeline/datatype/ImgAnnotations.cpp
    src/pipeline/datatype/ImageManipConfig.cpp
    src/pipeline/datatype/ImageFiltersConfig.cpp
    src/pipeline/datatype/ImageAlignConfig.cpp
    src/pipeline/datatype/AlignConfig.cpp
    src/pipeline/datatype/CameraControl.cpp
    src/pipeline/datatype/NNData.cpp
    src/pipeline/datatype/ImgDetectionsT.cpp
    src/pipeline/datatype/SegmentationMask.cpp
    src/pipeline/datatype/ImgDetections.cpp
    src/pipeline/datatype/SpatialImgDetections.cpp
    src/pipeline/datatype/SystemInformation.cpp
    src/pipeline/datatype/SystemInformationRVC4.cpp
    src/pipeline/datatype/StreamMessageParser.cpp
    src/pipeline/datatype/SpatialLocationCalculatorData.cpp
    src/pipeline/datatype/SpatialLocationCalculatorConfig.cpp
    src/pipeline/datatype/DetectionParserConfig.cpp
    src/pipeline/datatype/SyncConfig.cpp
    src/pipeline/datatype/SegmentationParserConfig.cpp
    src/pipeline/datatype/AprilTags.cpp
    src/pipeline/datatype/AprilTagConfig.cpp
    src/pipeline/datatype/Tracklets.cpp
    src/pipeline/datatype/IMUData.cpp
    src/pipeline/datatype/StereoDepthConfig.cpp
    src/pipeline/datatype/NeuralDepthConfig.cpp
    src/pipeline/datatype/GPUStereoConfig.cpp
    src/pipeline/datatype/EdgeDetectorConfig.cpp
    src/pipeline/datatype/TrackedFeatures.cpp
    src/pipeline/datatype/FeatureTrackerConfig.cpp
    src/pipeline/datatype/ToFConfig.cpp
    src/pipeline/datatype/BenchmarkReport.cpp
    src/pipeline/datatype/PointCloudConfig.cpp
    src/pipeline/datatype/ObjectTrackerConfig.cpp
    src/pipeline/datatype/PointCloudData.cpp
    src/pipeline/datatype/PipelineEvent.cpp
    src/pipeline/datatype/PipelineState.cpp
    src/pipeline/datatype/PipelineEventAggregationConfig.cpp
    src/pipeline/datatype/RGBDData.cpp
    src/pipeline/datatype/MapData.cpp
    src/pipeline/datatype/MessageGroup.cpp
    src/pipeline/datatype/ThermalConfig.cpp
    src/pipeline/datatype/TransformData.cpp
    src/pipeline/datatype/Odometry.cpp
    src/pipeline/datatype/PacketizedData.cpp
    src/properties/Properties.cpp
    src/capabilities/Capabilities.cpp
    src/pipeline/datatype/VppConfig.cpp
    src/pipeline/datatype/GateControl.cpp
    src/pipeline/datatype/RecordControl.cpp
    src/pipeline/datatype/RecordStatus.cpp
    src/utility/H26xParsers.cpp
    src/utility/ImageManipImpl.cpp
    src/utility/ObjectTrackerImpl.cpp
    src/utility/ProtoSerializable.cpp
    src/utility/PipelineEventDispatcher.cpp
    src/utility/PipelineImplHelper.cpp
    src/utility/RecordReplay.cpp
    src/utility/RecordingStore.cpp
    src/utility/ReplayArchive.cpp
    src/utility/ReplayPlayback.cpp
    src/utility/ReplayCacheStore.cpp
    src/utility/EncodedVideoRecorder.cpp
    src/utility/McapImpl.cpp
    src/utility/Compression.cpp
    src/utility/ArchiveSession.cpp
    src/utility/Telemetry.cpp
    src/utility/ImuFailureTelemetry.cpp
    src/utility/Uuid.cpp
    src/utility/DistortionRefinementUtils.cpp
    src/utility/UndistortMap.cpp
    src/utility/matrixOps.cpp
    src/utility/EepromDataParser.cpp
    src/utility/LogCollection.cpp
    src/utility/OCVPorts.cpp
    src/device/DeviceGate.cpp
    src/nn_archive/NNArchive.cpp
    src/nn_archive/NNArchiveVersionedConfig.cpp
    src/modelzoo/Zoo.cpp
)

list(APPEND TARGET_CORE_SOURCES
    src/pipeline/datatype/ImgDetectionsFilterConfig.cpp
    src/pipeline/utilities/ImgDetectionsFilter/ImgDetectionsFilterImpl.cpp
    src/pipeline/node/ImgDetectionsFilter.cpp
)

if(DEPTHAI_BUILD_BETA)
    list(APPEND TARGET_CORE_SOURCES
        src/utility/serialization/Beta.cpp
        src/beta/BetaNode.cpp
        src/beta/device/MultiDeviceCalibrationHandler.cpp
        src/beta/datatype/Classifications.cpp
        src/beta/datatype/Clusters.cpp
        src/beta/datatype/Keypoints.cpp
        src/beta/datatype/MultiDeviceCalibrationControl.cpp
        src/beta/datatype/MultiDeviceCalibrationResult.cpp
        src/beta/datatype/Lines.cpp
        src/beta/datatype/Map2D.cpp
        src/beta/datatype/Predictions.cpp
        src/beta/datatype/ClassificationSequenceParserConfig.cpp
        src/beta/datatype/FastSAMParserConfig.cpp
        src/beta/datatype/HRNetParserConfig.cpp
        src/beta/datatype/MLSDParserConfig.cpp
        src/beta/datatype/MPPalmDetectionParserConfig.cpp
        src/beta/datatype/MapOutputParserConfig.cpp
        src/beta/datatype/PPTextDetectionParserConfig.cpp
        src/beta/datatype/RFDETRParserConfig.cpp
        src/beta/datatype/SCRFDParserConfig.cpp
        src/beta/datatype/SuperAnimalParserConfig.cpp
        src/beta/datatype/XFeatMonoParserConfig.cpp
        src/beta/datatype/XFeatStereoParserConfig.cpp
        src/beta/datatype/YuNetParserConfig.cpp
        src/beta/node/ClassificationParser.cpp
        src/beta/node/ClassificationSequenceParser.cpp
        src/beta/node/EmbeddingsParser.cpp
        src/beta/node/FastSAMParser.cpp
        src/beta/node/HRNetParser.cpp
        src/beta/node/ImageOutputParser.cpp
        src/beta/node/KeypointParser.cpp
        src/beta/node/LaneDetectionParser.cpp
        src/beta/node/MapOutputParser.cpp
        src/beta/node/MLSDParser.cpp
        src/beta/node/MPPalmDetectionParser.cpp
        src/beta/node/PPTextDetectionParser.cpp
        src/beta/node/RegressionParser.cpp
        src/beta/node/RFDETRParser.cpp
        src/beta/node/SCRFDParser.cpp
        src/beta/node/SuperAnimalParser.cpp
        src/beta/node/XFeatMonoParser.cpp
        src/beta/node/XFeatStereoParser.cpp
        src/beta/node/YuNetParser.cpp
        src/beta/utilities/Classification/ClassificationUtils.cpp
        src/beta/utilities/Detection/DetectionUtils.cpp
        src/beta/utilities/Detection/MaskUtils.cpp
        src/beta/utilities/FastSAM/FastSAMUtils.cpp
        src/beta/utilities/Keypoints/KeypointsUtils.cpp
        src/beta/utilities/LaneDetection/LaneDetectionUtils.cpp
        src/beta/utilities/MediaPipe/MediaPipeUtils.cpp
        src/beta/utilities/MLSD/MLSDUtils.cpp
        src/beta/utilities/PPText/PPTextUtils.cpp
        src/beta/utilities/RFDETR/RFDETRUtils.cpp
        src/beta/utilities/SCRFD/SCRFDUtils.cpp
        src/beta/utilities/XFeat/XFeatUtils.cpp
        src/beta/utilities/YuNet/YuNetUtils.cpp
    )
endif()

if(DEPTHAI_ENABLE_CURL)
    list(APPEND TARGET_CORE_SOURCES
        src/utility/StartupNotifications.cpp
    )
endif()

if(DEPTHAI_ENABLE_REMOTE_CONNECTION)
    list(APPEND TARGET_CORE_SOURCES
        src/remote_connection/RemoteConnection.cpp
        src/remote_connection/RemoteConnectionImpl.cpp
    )
endif()

if(DEPTHAI_ENABLE_PROTOBUF)
    list(APPEND TARGET_CORE_SOURCES
        src/utility/ProtoSerialize.cpp
    )
endif()

if(DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    list(APPEND TARGET_CORE_SOURCES
        src/pipeline/node/DynamicCalibrationNode.cpp
        src/pipeline/node/WorldConstraintsValidation.cpp
        src/pipeline/datatype/DynamicCalibrationResults.cpp
        src/pipeline/datatype/DynamicCalibrationControl.cpp
        src/pipeline/node/AutoCalibration.cpp
        src/pipeline/datatype/AutoCalibrationResult.cpp
        src/pipeline/datatype/AutoCalibrationConfig.cpp
    )
    if(DEPTHAI_BUILD_BETA)
        list(APPEND TARGET_CORE_SOURCES
            src/beta/node/MultiDeviceCalibration.cpp
        )
    endif()
endif()

set(TARGET_OPENCV_SOURCES
    src/opencv/ColorizeDepthFrame.cpp
    src/opencv/ImgFrame.cpp
    src/pipeline/node/host/Display.cpp
    src/pipeline/node/host/HostCamera.cpp
    src/pipeline/node/host/Record.cpp
    src/utility/RecordSession.cpp
    src/pipeline/node/host/Replay.cpp
    src/pipeline/node/ImageFilters.cpp
    src/opencv/RecordReplay.cpp
    src/opencv/ReplayDecode.cpp
    src/opencv/HolisticRecordReplay.cpp
)

if(DEPTHAI_ENABLE_EVENTS_MANAGER)  # encodes ImgFrames with OpenCV
    list(APPEND TARGET_OPENCV_SOURCES
        src/utility/EventsManager.cpp
    )
endif()

set(TARGET_PCL_SOURCES src/pcl/PointCloudData.cpp)

set(TARGET_BASALT_SOURCES src/basalt/BasaltVIO.cpp)

set(TARGET_RTABMAP_SOURCES
    src/rtabmap/RTABMapConversions.cpp
    src/rtabmap/RTABMapVIO.cpp
    src/rtabmap/RTABMapSLAM.cpp
)

if(NOT DEPTHAI_HAVE_OPENCV_SUPPORT)
    list(APPEND TARGET_CORE_SOURCES
        src/pipeline/node/host/Record.cpp
        src/utility/RecordSession.cpp
        src/utility/VideoRecorder.cpp
    )
endif()

if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)
    list(APPEND TARGET_CORE_SOURCES
        ${TARGET_OPENCV_SOURCES}
    )
endif()
if(DEPTHAI_HAVE_PCL_SUPPORT AND DEPTHAI_MERGED_TARGET)
    list(APPEND TARGET_CORE_SOURCES
        ${TARGET_PCL_SOURCES}
    )
endif()

if(DEPTHAI_HAVE_BASALT_SUPPORT AND DEPTHAI_MERGED_TARGET)
    list(APPEND TARGET_CORE_SOURCES
        ${TARGET_BASALT_SOURCES}
    )
endif()

if(DEPTHAI_HAVE_OKVIS_SUPPORT AND DEPTHAI_MERGED_TARGET)
    list(APPEND TARGET_CORE_SOURCES
        ${TARGET_OKVIS_SOURCES}
    )
endif()

if(DEPTHAI_HAVE_RTABMAP_SUPPORT AND DEPTHAI_MERGED_TARGET)
    list(APPEND TARGET_CORE_SOURCES
        ${TARGET_RTABMAP_SOURCES}
    )
endif()

if(DEPTHAI_GENERATE_HOUSING_COORDS)
    include(DepthaiGenerateHousingCoordinates)
    DepthaiGenerateHousingCoordinates(
        ${CMAKE_CURRENT_BINARY_DIR}/src/HousingCoordinates.cpp        # Output file
        ${CMAKE_CURRENT_LIST_DIR}/shared/depthai_boards/batch/housing # Housing json directory
    )
    list(APPEND TARGET_CORE_SOURCES
        ${CMAKE_CURRENT_BINARY_DIR}/src/HousingCoordinates.cpp
    )
endif()


add_library(${TARGET_CORE_NAME} ${TARGET_CORE_SOURCES})
if(NOT DEPTHAI_HAVE_OPENCV_SUPPORT)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_CORE_RECORD_SUPPORT)
endif()
add_library("${PROJECT_NAME}::${TARGET_CORE_ALIAS}" ALIAS ${TARGET_CORE_NAME})
# Specify that we are building core
target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_TARGET_CORE)
if(DEPTHAI_BUILD_BETA)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_BETA)
endif()
# Specifies name of generated IMPORTED target (set to alias)
set_target_properties(${TARGET_CORE_NAME} PROPERTIES EXPORT_NAME ${TARGET_CORE_ALIAS})
# depthai::core and depthai::device-manager define the same symbols; make CMake refuse a consumer that links both
set_property(TARGET ${TARGET_CORE_NAME} PROPERTY INTERFACE_DEPTHAI_FLAVOR "core")
set_property(TARGET ${TARGET_CORE_NAME} APPEND PROPERTY COMPATIBLE_INTERFACE_STRING DEPTHAI_FLAVOR)
if(DEPTHAI_UNITY_BUILD)
    set_target_properties(${TARGET_CORE_NAME} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 8)
    # MSVC defines M_PI only when _USE_MATH_DEFINES is set before the first <cmath>. Sources define it
    # themselves, which is too late when an earlier source of the batch included <cmath>.
    if(MSVC)
        target_compile_definitions(${TARGET_CORE_NAME} PRIVATE _USE_MATH_DEFINES=)
    endif()
    set_source_files_properties(
        # These define file-local names that other sources also define, define macros, or have a
        # file-scope using-directive.
        src/beta/datatype/Classifications.cpp
        src/beta/datatype/Keypoints.cpp
        src/beta/datatype/Lines.cpp
        src/beta/datatype/Predictions.cpp
        src/beta/device/MultiDeviceCalibrationHandler.cpp
        src/beta/node/FastSAMParser.cpp
        src/beta/node/HRNetParser.cpp
        src/beta/node/ImageOutputParser.cpp
        src/beta/node/MLSDParser.cpp
        src/beta/node/MapOutputParser.cpp
        src/beta/node/MultiDeviceCalibration.cpp
        src/beta/node/PPTextDetectionParser.cpp
        src/beta/node/XFeatMonoParser.cpp
        src/beta/node/XFeatStereoParser.cpp
        src/beta/utilities/FastSAM/FastSAMUtils.cpp
        src/beta/utilities/MLSD/MLSDUtils.cpp
        src/beta/utilities/MediaPipe/MediaPipeUtils.cpp
        src/beta/utilities/PPText/PPTextUtils.cpp
        src/beta/utilities/RFDETR/RFDETRUtils.cpp
        src/beta/utilities/SCRFD/SCRFDUtils.cpp
        src/beta/utilities/YuNet/YuNetUtils.cpp
        src/device/CalibrationHandler.cpp
        src/device/DeviceBase.cpp
        src/opencv/HolisticRecordReplay.cpp
        src/pipeline/Pipeline.cpp
        src/pipeline/node/Align.cpp
        src/pipeline/node/DynamicCalibrationNode.cpp
        src/pipeline/node/ImageAlign.cpp
        src/pipeline/node/Rectification.cpp
        src/pipeline/node/Script.cpp
        src/pipeline/node/internal/XLinkInHost.cpp
        src/pipeline/node/internal/XLinkOutHost.cpp
        src/utility/McapImpl.cpp
        src/utility/OCVPorts.cpp
        src/utility/ObjectTrackerImpl.cpp
        src/utility/XLinkGlobalProfilingLogger.cpp
        # httplib.h includes <resolv.h>, which defines the macro _res. Eigen uses _res as a name.
        src/device/DeviceGate.cpp
        src/modelzoo/Zoo.cpp
        src/remote_connection/RemoteConnection.cpp
        src/remote_connection/RemoteConnectionImpl.cpp
        src/utility/EventsManager.cpp
        src/utility/LogCollection.cpp
        src/utility/StartupNotifications.cpp
        src/utility/Telemetry.cpp
        # windows.h defines the macro ERROR, and ImageManipImpl.hpp has an enumerator ERROR.
        src/pipeline/datatype/ImgTransformations.cpp
        src/pipeline/datatype/SpatialImgDetections.cpp
        src/pipeline/node/ImageManip.cpp
        src/pipeline/node/PointCloud.cpp
        src/pipeline/utilities/Alignment/AlignmentUtilities.cpp
        src/pipeline/utilities/Alignment/PointRemap.cpp
        src/pipeline/utilities/ImgDetectionsFilter/ImgDetectionsFilterImpl.cpp
        src/pipeline/utilities/Stitching/PlanarStitcher.cpp
        src/opencv/ReplayDecode.cpp
        src/utility/ImageManipImpl.cpp
        src/utility/ReplayCacheStore.cpp
        # These include large third-party headers (PCL, RTAB-Map, Basalt).
        src/basalt/BasaltVIO.cpp
        src/pcl/PointCloudData.cpp
        src/rtabmap/RTABMapConversions.cpp
        src/rtabmap/RTABMapSLAM.cpp
        src/rtabmap/RTABMapVIO.cpp
        # Each holds the json, libnop and properties code of many types.
        ${DEPTHAI_SERIALIZATION_SOURCES}
        src/utility/serialization/Beta.cpp
        PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
    )
endif()
if(MSVC)
    # MSVC error C1128 in Debug builds: the serialization sources have more sections than the default object format allows.
    set_property(SOURCE ${DEPTHAI_SERIALIZATION_SOURCES} src/utility/serialization/Beta.cpp APPEND PROPERTY COMPILE_OPTIONS /bigobj)
endif()
# Add to list of targets to export and install
list(APPEND targets_to_export ${TARGET_CORE_NAME})

if(DEPTHAI_GENERATE_HOUSING_COORDS)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_HOUSING_COORDINATES)
endif()

if(DEPTHAI_BUILD_ZOO_HELPER)
    # Add model_zoo helper binary
    find_package(fmt REQUIRED)
    find_package(yaml-cpp REQUIRED)
    find_package(argparse REQUIRED)
    set(ZOO_HELPER_SOURCES
        src/modelzoo/zoo_helper.cpp
        src/modelzoo/Zoo.cpp
        src/utility/Environment.cpp
        src/utility/Logging.cpp
        src/utility/Platform.cpp
    )
    set(ZOO_HELPER_LINK_LIBRARIES
        nlohmann_json::nlohmann_json
        fmt::fmt
        yaml-cpp::yaml-cpp
        CURL::libcurl
        cpr::cpr
        OpenSSL::Crypto
    )
    add_executable(zoo_helper ${ZOO_HELPER_SOURCES})
    target_compile_definitions(zoo_helper PRIVATE DEPTHAI_ENABLE_CURL)
    target_compile_definitions(zoo_helper PRIVATE DEPTHAI_TARGET_CORE)
    target_link_libraries(zoo_helper PRIVATE ${ZOO_HELPER_LINK_LIBRARIES})
    target_include_directories(zoo_helper
        PRIVATE
            # depthai-related include dirs - include and src (for src/utilities)
            "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include>"
            "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>"

            # argparse
            "$<BUILD_INTERFACE:${argparse_INCLUDE_DIRS}>"
    )

    # Set C++17 standard for zoo_helper
    set_property(TARGET zoo_helper PROPERTY CXX_STANDARD 17)
    set_property(TARGET zoo_helper PROPERTY CXX_STANDARD_REQUIRED ON)
    set_property(TARGET zoo_helper PROPERTY CXX_EXTENSIONS OFF)
endif()

if(DEPTHAI_ENABLE_KOMPUTE)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE shaders kompute::kompute)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_KOMPUTE)
endif()

# Add default flags to core
add_default_flags(${TARGET_CORE_NAME})

if(DEPTHAI_EXCLUDE_ARCHIVE_LIBS_SYMBOLS)
    exclude_archive_libs_symbols(${TARGET_CORE_NAME})
endif()
set(DEPTHAI_HIDES_MCAP_SYMBOLS FALSE)
# macOS and Windows resolve symbols per library, so only ELF needs this. A non-merged depthai-opencv calls MCAP from core.
if(BUILD_SHARED_LIBS AND UNIX AND NOT APPLE AND NOT (DEPTHAI_HAVE_OPENCV_SUPPORT AND NOT DEPTHAI_MERGED_TARGET))
    set(DEPTHAI_HIDES_MCAP_SYMBOLS TRUE)
    set(_hide_mcap_map "${CMAKE_CURRENT_LIST_DIR}/cmake/depthai-core-hide-mcap.map")
    target_link_options(${TARGET_CORE_NAME} PRIVATE "LINKER:--version-script=${_hide_mcap_map}")
    set_property(TARGET ${TARGET_CORE_NAME} APPEND PROPERTY LINK_DEPENDS "${_hide_mcap_map}")
endif()
if(DEPTHAI_LINK_GC_SECTIONS)
    gc_unused_sections(${TARGET_CORE_NAME})
endif()

# And clang-tidy and format
if(DEPTHAI_CLANG_TIDY)
    include(ClangTidy)
    target_clangtidy_setup(${TARGET_CORE_NAME})
endif()

# Set compiler features (c++17), and disables extensions (g++17)
set_property(TARGET ${TARGET_CORE_NAME} PROPERTY CXX_STANDARD 17)
set_property(TARGET ${TARGET_CORE_NAME} PROPERTY CXX_STANDARD_REQUIRED ON)
set_property(TARGET ${TARGET_CORE_NAME} PROPERTY CXX_EXTENSIONS OFF)
# Add interface transitive property (C++17)
if(${CMAKE_VERSION} VERSION_LESS "3.8.0")
    target_compile_features(${TARGET_CORE_NAME} INTERFACE cxx_generic_lambdas)
else()
    target_compile_features(${TARGET_CORE_NAME} INTERFACE cxx_std_17)
endif()

# Link merged target libraries and add compile definitions
if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)
    # Link to OpenCV (publicly)
    target_link_libraries(${TARGET_CORE_NAME} PUBLIC ${REQUIRED_OPENCV_LIBRARIES} ${THIRDPARTY_OPENCV_LIBRARIES})

    # Specify that we are building target opencv
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_TARGET_OPENCV)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_OPENCV_SUPPORT)

endif()
if(DEPTHAI_HAVE_PCL_SUPPORT AND DEPTHAI_MERGED_TARGET)
    # Link to PCL (publicly)
    target_link_libraries(${TARGET_CORE_NAME} PUBLIC ${PCL_LIBRARIES})

    # Specify that we are building target pcl
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_TARGET_PCL)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_PCL_SUPPORT)
    target_link_directories(${TARGET_CORE_NAME} PUBLIC 
        $<BUILD_INTERFACE:${PCL_LIBRARY_DIRS}>
        $<INSTALL_INTERFACE:include>
    )
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC ${PCL_DEFINITIONS})
endif()

if(DEPTHAI_HAVE_RTABMAP_SUPPORT AND DEPTHAI_MERGED_TARGET) 
    # Link to rtabmap
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE rtabmap::core ${THIRDPARTY_RTABMAP_LIBRARIES})

    # add compile defs
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_TARGET_RTABMAP)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_RTABMAP_SUPPORT)
    add_flag(${TARGET_CORE_NAME} -Wno-switch-enum)
endif()

if(DEPTHAI_HAVE_BASALT_SUPPORT AND DEPTHAI_MERGED_TARGET)
    # Link to Basalt
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE ${THIRDPARTY_BASALT_LIBRARIES})

    # add compile defs
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_TARGET_BASALT)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_BASALT_SUPPORT)
endif()

if(DEPTHAI_HAVE_OKVIS_SUPPORT AND DEPTHAI_MERGED_TARGET)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE ${THIRDPARTY_OKVIS_LIBRARIES} glog::glog)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_OKVIS_SUPPORT)
endif()

if(DEPTHAI_MERGED_TARGET)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_MERGED_TARGET)
endif()

if(NOT BUILD_SHARED_LIBS)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC MCAP_STATIC)
endif()
# Core builds MCAP without zstd, and McapWriter has another layout without it, so every file that includes MCAP must see
# the same define. It is a usage requirement of core in the build tree only, so depthai-opencv, the tests and the RVC4
# firmware get it from core. No public header includes MCAP, so installed users do not need it.
target_compile_definitions(${TARGET_CORE_NAME} PUBLIC $<BUILD_INTERFACE:MCAP_COMPRESSION_NO_ZSTD>)

if(DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    # Link the dynamic calibration target
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE dynamic_calibration_imported)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT)
endif()

# Set constant
set(DEPTHAI_RESOURCES_OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/resources")

# Include configuration
include(Depthai/DepthaiDeviceSideConfig)    # Depthai device binary commit/version configuration
include(Depthai/DepthaiBootloaderConfig)    # Depthai bootloader binary commit/version configuration
include(Depthai/DepthaiDeviceKbConfig)      # depthai-device-kb fwp commit/version configuration
include(Depthai/DepthaiDeviceRVC4Config)    # depthai-device-rvc4 fwp commit/version configuration
include(Depthai/DepthaiVisualizerConfig)    # depthai-visualizer commit/version configuration

# Include downloaders
include(DepthaiDownloader)                  # Depthai device binary downloader
include(DepthaiBootloaderDownloader)        # Depthai bootloader binary downloader
include(DepthaiDeviceKbDownloader)          # depthai-device-kb fwp downloader
include(DepthaiDeviceRvc4LocalFwp)          # local depthai-device-rvc4 fwp in place of the pinned one
include(DepthaiDeviceRvc4FirmwareBuild)     # depthai-device-rvc4 fwp built from device/rvc4 when no version is set
include(DepthaiVisualizerDownloader)        # depthai-visualizer downloader
include(DepthaiVisualizerLicense)           # depthai-visualizer license extraction and verification

# depthai-shared enforce commit hash match if CI
if($ENV{CI})
    # TODO(themarpe) - Disable before final merge
    # set(DEPTHAI_SHARED_COMMIT_HASH_ENFORCE ON)
    set(DEPTHAI_SHARED_COMMIT_HASH_ENFORCE OFF)
    set(DEPTHAI_BOOTLOADER_SHARED_COMMIT_HASH_ENFORCE ON)
endif()

# No user specified paths, download from server
message(STATUS "Downloading Depthai device side binaries from server...")

# Then get the Depthai device side binaries (local or download)
if(DEPTHAI_CMD_PATH OR DEPTHAI_USB2_CMD_PATH OR DEPTHAI_USB2_PATCH_PATH)
    # At least one of the paths is set. include binaries locally
    message(STATUS "Using local Depthai device side binaries...")

    DepthaiLocal(
        PATCH_ONLY ${DEPTHAI_USB2_PATCH_ONLY_MODE}
        "${DEPTHAI_RESOURCES_OUTPUT_DIR}"            # Output folder
        DEPTHAI_RESOURCE_LIST                       # List of output resources
        "${DEPTHAI_CMD_PATH}"                       # depthai.cmd
        "${DEPTHAI_USB2_CMD_PATH}"                  # depthai-usb2.cmd
        "${DEPTHAI_USB2_PATCH_PATH}"                # depthai-usb2-patch.patch
    )

else()
    # No user specified paths, download from server
    message(STATUS "Downloading Depthai device side binaries from server...")
endif()

if(DEPTHAI_ENABLE_DEVICE_FW)
    # Add device FW

    DepthaiDownload(
        "${DEPTHAI_SHARED_COMMIT_HASH}" "${DEPTHAI_SHARED_COMMIT_HASH_ENFORCE}"
        PATCH_ONLY ON
        "${DEPTHAI_RESOURCES_OUTPUT_DIR}"            # Output folder
        DEPTHAI_RESOURCE_LIST                       # List of output resources
        "${DEPTHAI_DEVICE_SIDE_MATURITY}"           # Maturity
        "${DEPTHAI_DEVICE_SIDE_COMMIT}"             # commit hash
        "${DEPTHAI_DEVICE_SIDE_VERSION}"            # Optional version
    )
    list(APPEND RESOURCE_COMPILED_FILES ${DEPTHAI_RESOURCE_LIST})
endif()

if(DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW)
    # Add bootloader FW
    DepthaiBootloaderDownload(
        "${DEPTHAI_BOOTLOADER_SHARED_COMMIT_HASH}" "${DEPTHAI_BOOTLOADER_SHARED_COMMIT_HASH_ENFORCE}"
        "${DEPTHAI_RESOURCES_OUTPUT_DIR}"                # Output folder
        DEPTHAI_BOOTLOADER_RESOURCE_LIST                # List of output resources
        "${DEPTHAI_BOOTLOADER_MATURITY}"                # Maturity
        "${DEPTHAI_BOOTLOADER_VERSION}"                 # if maturity == snapshot -> hash else version
    )
    list(APPEND RESOURCE_COMPILED_FILES ${DEPTHAI_BOOTLOADER_RESOURCE_LIST})
endif()

if(DEPTHAI_ENABLE_DEVICE_RVC3_FW)
    # Add device-kb FW
    DepthaiDeviceDownloader(
        "depthai-device-kb"
        "luxonis-keembay-snapshot-local"
        "luxonis-keembay-release-local"
        "${DEPTHAI_SHARED_COMMIT_HASH}" "${DEPTHAI_SHARED_COMMIT_HASH_ENFORCE}"
        "${DEPTHAI_RESOURCES_OUTPUT_DIR}"                # Output folder
        DEPTHAI_DEVICE_KB_RESOURCE_LIST                 # List of output resources
        "${DEPTHAI_DEVICE_KB_MATURITY}"                # Maturity
        "${DEPTHAI_DEVICE_RVC3_VERSION}"
    )
    list(APPEND RESOURCE_COMPILED_FILES ${DEPTHAI_DEVICE_KB_RESOURCE_LIST})
endif()

set(DEPTHAI_DEVICE_RVC4_FWP_BUILD_TARGET "")
if(DEPTHAI_ENABLE_DEVICE_RVC4_FW)
    if(DEPTHAI_DEVICE_RVC4_FWP_PATH)
        # A local firmware package (for example a build of device/rvc4) in place of the pinned package
        DepthaiDeviceRvc4LocalFwp(
            "${DEPTHAI_DEVICE_RVC4_FWP_PATH}"
            "${DEPTHAI_RESOURCES_OUTPUT_DIR}"                # Output folder
            DEPTHAI_DEVICE_RVC4_VERSION                       # In: pinned version, out: version of the local package
            DEPTHAI_DEVICE_RVC4_RESOURCE_LIST                 # List of output resources
        )
    elseif("${DEPTHAI_DEVICE_RVC4_VERSION}" STREQUAL "")
        # No version: build the firmware from device/rvc4 of this checkout at each build
        DepthaiDeviceRvc4FirmwareBuild(
            "${DEPTHAI_RESOURCES_OUTPUT_DIR}"                # Output folder
            DEPTHAI_DEVICE_RVC4_VERSION                       # Out: version of the built package
            DEPTHAI_DEVICE_RVC4_RESOURCE_LIST                 # List of output resources
            DEPTHAI_DEVICE_RVC4_FWP_BUILD_TARGET              # Target that builds the package
        )
        add_dependencies(${TARGET_CORE_NAME} "${DEPTHAI_DEVICE_RVC4_FWP_BUILD_TARGET}")
    else()
        if(DEPTHAI_SANITIZE AND SANITIZE_THREAD)
            string(APPEND DEPTHAI_DEVICE_RVC4_VERSION "-tsan")
        elseif(DEPTHAI_SANITIZE)
            string(APPEND DEPTHAI_DEVICE_RVC4_VERSION "-asan-ubsan")
        endif()

        # Add device-RVC4 FW
        DepthaiDeviceDownloader(
            "depthai-device-rvc4"
            "luxonis-rvc4-snapshot-local"
            "luxonis-rvc4-release-local"
            "${DEPTHAI_SHARED_COMMIT_HASH}" "${DEPTHAI_SHARED_COMMIT_HASH_ENFORCE}"
            "${DEPTHAI_RESOURCES_OUTPUT_DIR}"                # Output folder
            DEPTHAI_DEVICE_RVC4_RESOURCE_LIST                 # List of output resources
            "${DEPTHAI_DEVICE_RVC4_MATURITY}"                # Maturity
            "${DEPTHAI_DEVICE_RVC4_VERSION}"
        )
    endif()
    list(APPEND RESOURCE_COMPILED_FILES ${DEPTHAI_DEVICE_RVC4_RESOURCE_LIST})
    set(DEPTHAI_DEVICE_RVC4_EMBEDDED_VERSION "${DEPTHAI_DEVICE_RVC4_VERSION}" CACHE INTERNAL
        "Version of the RVC4 firmware package that the library embeds (scripts/generate_sbom.py)")
endif()


if(DEPTHAI_EMBED_FRONTEND)
    DepthaiVisualizerDownloader(
        "${DEPTHAI_VISUALIZER_COMMIT}"                # Visualizer hash
        "${DEPTHAI_RESOURCES_OUTPUT_DIR}"
        DEPTHAI_VISUALIZER_RESOURCE_LIST                 # List of output resources
    )
    list(APPEND RESOURCE_COMPILED_FILES ${DEPTHAI_VISUALIZER_RESOURCE_LIST}) # TODO - Handle the case non debug case
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_VISUALIZER_VERSION="${DEPTHAI_VISUALIZER_COMMIT}")
    # Extract LICENSE + THIRD_PARTY_NOTICES.md from the archive and verify against the committed notice
    DepthaiVisualizerLicense(
        "${DEPTHAI_RESOURCES_OUTPUT_DIR}/depthai-visualizer-${DEPTHAI_VISUALIZER_COMMIT}.tar.xz"
        "${CMAKE_CURRENT_SOURCE_DIR}/notices/depthai-visualizer-LICENSE"
    )
endif()

message(STATUS "LIST OF RESOURCE COMPILED FILES: ${RESOURCE_COMPILED_FILES}")
if(DEPTHAI_BINARIES_RESOURCE_COMPILE)
    # Add RC and resource compile the binares
    include(CMakeRC)

    set(DEPTHAI_RESOURCE_LIBRARY_NAME "depthai-resources")

    # Add resource library
    cmrc_add_resource_library("${DEPTHAI_RESOURCE_LIBRARY_NAME}" NAMESPACE depthai
        WHENCE "${DEPTHAI_RESOURCES_OUTPUT_DIR}"
        "${RESOURCE_COMPILED_FILES}"
    )

    # Link to resource library
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE "${DEPTHAI_RESOURCE_LIBRARY_NAME}")
    if(DEPTHAI_DEVICE_RVC4_FWP_BUILD_TARGET)
        add_dependencies("${DEPTHAI_RESOURCE_LIBRARY_NAME}" "${DEPTHAI_DEVICE_RVC4_FWP_BUILD_TARGET}")
    endif()

    # Bootloader-only resource library for depthai::device-manager, so it does not embed device firmware it cannot use
    if(DEPTHAI_BUILD_DEVICE_MANAGER)
        set(DEPTHAI_BOOTLOADER_RESOURCE_LIBRARY_NAME "depthai-bootloader-resources")
        cmrc_add_resource_library("${DEPTHAI_BOOTLOADER_RESOURCE_LIBRARY_NAME}" NAMESPACE depthai
            WHENCE "${DEPTHAI_RESOURCES_OUTPUT_DIR}"
            "${DEPTHAI_BOOTLOADER_RESOURCE_LIST}"
        )
    endif()

    # Set define that binaries are resource compiled
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_RESOURCE_COMPILED_BINARIES)

else()
    # TODO
    # Don't add RC and don't resource compile the binaries
    # Install to share/ instead for instance
endif()

# Add include directories
target_include_directories(${TARGET_CORE_NAME}
    PUBLIC
        # Relative path to include directories after installed
        "$<INSTALL_INTERFACE:include>"
        "$<INSTALL_INTERFACE:include/${DEPTHAI_SHARED_3RDPARTY_HEADERS_PATH}>"

        # Build time path to include directories
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include>"
        "$<BUILD_INTERFACE:${DEPTHAI_SHARED_PUBLIC_INCLUDE}>"
        "$<BUILD_INTERFACE:${DEPTHAI_BOOTLOADER_SHARED_PUBLIC_INCLUDE}>"
    #INTERFACE
    #    # ...
    PRIVATE
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include/depthai>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include/depthai>"
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>"
        "$<BUILD_INTERFACE:${DEPTHAI_SHARED_INCLUDE}>"
        "$<BUILD_INTERFACE:${DEPTHAI_BOOTLOADER_SHARED_INCLUDE}>"
)

target_include_directories(${TARGET_CORE_NAME} SYSTEM
    PUBLIC
        "$<BUILD_INTERFACE:${DEPTHAI_SHARED_3RDPARTY_INCLUDE}>"
)

# Add clang format after specifying include directories
if(DEPTHAI_CLANG_FORMAT)
    # HEADER DIRECTORIES
    set(header_dirs "${CMAKE_CURRENT_LIST_DIR}/include" "${CMAKE_CURRENT_LIST_DIR}/src" "${DEPTHAI_SHARED_PUBLIC_INCLUDE}" "${DEPTHAI_SHARED_INCLUDE}")
    include(ClangFormat)
    target_clangformat_setup(${TARGET_CORE_NAME} "${header_dirs}")
endif()

# link libraries
target_link_libraries(${TARGET_CORE_NAME}
    PUBLIC
        nlohmann_json::nlohmann_json
        libnop
    INTERFACE
        XLinkPublic
    PRIVATE
        fmt::fmt
        yaml-cpp::yaml-cpp
        spdlog::spdlog
        XLink
        Threads::Threads
        BZip2::BZip2
        LibArchive::LibArchive
        httplib::httplib
        semver::semver
        magic_enum::magic_enum
        liblzma::liblzma
        lz4::lz4
        Eigen3::Eigen
)
if(NOT DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE OpenSSL::Crypto)
endif()
target_link_libraries(${TARGET_CORE_NAME} PRIVATE depthai-imgproc-rust)
add_dependencies(${TARGET_CORE_NAME} depthai-imgproc-rust-build)
target_include_directories(${TARGET_CORE_NAME} PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/rust/imgproc/include>")

if(DEPTHAI_ENABLE_MP4V2)
    message(STATUS "DepthAI recording enabled, finding the mp4v2 library!")
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE mp4v2::mp4v2)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_MP4V2)
endif()

if(DEPTHAI_ENABLE_PROTOBUF)
    # Load protobuf support into library messages_proto
    message(STATUS "Protobuf support enabled")
    add_subdirectory(protos)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE protobuf::libprotobuf messages)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_ENABLE_PROTOBUF)
endif()

if(DEPTHAI_ENABLE_REMOTE_CONNECTION)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE
        foxglove-websocket::foxglove-websocket
    )
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_REMOTE_CONNECTION)
endif()

if(DEPTHAI_HAS_APRIL_TAG)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE
        apriltag::apriltag
    )
endif()

if(DEPTHAI_ENABLE_CURL)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE
        CURL::libcurl
        cpr::cpr
    )
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_CURL)
endif()

# Add compile & CMake definitions
set(DEPTHAI_DEVICE_VERSION "${DEPTHAI_DEVICE_SIDE_COMMIT}")
target_compile_definitions(${TARGET_CORE_NAME}
    PRIVATE
        # Add depthai-device version
        DEPTHAI_DEVICE_VERSION="${DEPTHAI_DEVICE_VERSION}"
        # Add depthai-bootloader version
        DEPTHAI_BOOTLOADER_VERSION="${DEPTHAI_BOOTLOADER_VERSION}"
        # Add depthai-device-kb version
        DEPTHAI_DEVICE_RVC3_VERSION="${DEPTHAI_DEVICE_RVC3_VERSION}"
        # Add depthai-device-rvc4 version
        DEPTHAI_DEVICE_RVC4_VERSION="${DEPTHAI_DEVICE_RVC4_VERSION}"
)
# Add compile flag if libusb is available
if(DEPTHAI_ENABLE_LIBUSB)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_LIBUSB)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_HAVE_LIBUSB_SUPPORT)
    set(DEPTHAI_HAVE_LIBUSB_SUPPORT ON)
endif()

if(DEPTHAI_XTENSOR_SUPPORT)
    target_compile_definitions(${TARGET_CORE_NAME} PUBLIC DEPTHAI_XTENSOR_SUPPORT)
    target_link_libraries(${TARGET_CORE_NAME} PUBLIC xtensor)
endif()

# Specify available FW
if(DEPTHAI_ENABLE_DEVICE_FW)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_DEVICE_FW)
endif()
if(DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW)
endif()
if(DEPTHAI_ENABLE_DEVICE_RVC3_FW)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_DEVICE_RVC3_FW)
endif()
if(DEPTHAI_ENABLE_DEVICE_RVC4_FW)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_DEVICE_RVC4_FW)
endif()
if(DEPTHAI_EMBED_FRONTEND)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_EMBED_FRONTEND)
endif()
if(DEPTHAI_HAS_APRIL_TAG)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_HAS_APRIL_TAG)
endif()

# Add Backward dependency if enabled (On by default)
if(DEPTHAI_ENABLE_BACKWARD)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_ENABLE_BACKWARD)
    target_link_libraries(${TARGET_CORE_NAME} PRIVATE Backward::Backward)
endif()

# Add patch only mode definition
if(DEPTHAI_USB2_PATCH_ONLY_MODE)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_PATCH_ONLY_MODE)
endif()

if(DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4)
    target_compile_definitions(${TARGET_CORE_NAME} PRIVATE DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4)
endif()

# Helper function
macro(add_runtime_dependencies depending_target dependency)
    set(dlls "")
    if(TARGET ${dependency})
        get_property(imported_configs TARGET ${dependency} PROPERTY IMPORTED_CONFIGURATIONS)
        message(STATUS "Adding runtime dependencies for ${depending_target} on ${dependency}. Imported configurations: ${imported_configs}")
        foreach(cfg ${imported_configs})
            message(STATUS "Adding runtime dependencies for ${depending_target} on ${dependency} (${cfg})")
            get_property(dll TARGET ${dependency} PROPERTY IMPORTED_LOCATION_${cfg})
            message(STATUS "Retrieved dll for ${cfg}: '${dll}'")
            list(APPEND dlls $<$<CONFIG:${cfg}>:${dll}>)
        endforeach()
        message(STATUS "Required dlls for ${depending_target} on ${dependency} are: ${dlls}")
    endif()
    # Create a list of required dll files
    list(APPEND required_dll_files ${dlls})
    list(REMOVE_DUPLICATES required_dll_files)
    # Copy the required dlls
    if(WIN32)
        add_custom_command(TARGET ${depending_target} POST_BUILD COMMAND
            "$<$<BOOL:${dlls}>:${CMAKE_COMMAND};-E;copy_if_different;${dlls};$<TARGET_FILE_DIR:${depending_target}>>"
            COMMAND_EXPAND_LISTS
            VERBATIM
        )
        message(STATUS "Required dlls for ${depending_target} are: ${dlls}")
    endif()
endmacro()
# Add libusb dll in build time when libusb is provided by vcpkg.
if(DEPTHAI_ENABLE_LIBUSB AND NOT XLINK_LIBUSB_SYSTEM)
    add_runtime_dependencies(${TARGET_CORE_NAME} usb-1.0)
endif()
# Add dynamic calibration dll in build time
if(DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    add_runtime_dependencies(${TARGET_CORE_NAME} dynamic_calibration_imported)
endif()

########################
# Device manager target
########################
# depthai::device-manager: DeviceBootloader + XLinkConnection + embedded bootloader firmware, without the
# pipeline, nodes or datatypes. Used by device management tools (e.g. oakctl) that only flash and configure.
if(DEPTHAI_BUILD_DEVICE_MANAGER)
    set(TARGET_DEVICE_MANAGER_NAME ${PROJECT_NAME}-device-manager)
    set(TARGET_DEVICE_MANAGER_ALIAS device-manager)

    add_library(${TARGET_DEVICE_MANAGER_NAME}
        "${DEPTHAI_BOOTLOADER_SHARED_SOURCES}"
        "${DEPTHAI_DEVICE_MANAGER_SOURCES}"
    )
    add_library("${PROJECT_NAME}::${TARGET_DEVICE_MANAGER_ALIAS}" ALIAS ${TARGET_DEVICE_MANAGER_NAME})
    set_target_properties(${TARGET_DEVICE_MANAGER_NAME} PROPERTIES EXPORT_NAME ${TARGET_DEVICE_MANAGER_ALIAS})
    set_property(TARGET ${TARGET_DEVICE_MANAGER_NAME} PROPERTY INTERFACE_DEPTHAI_FLAVOR "device-manager")
    set_property(TARGET ${TARGET_DEVICE_MANAGER_NAME} APPEND PROPERTY COMPATIBLE_INTERFACE_STRING DEPTHAI_FLAVOR)
    list(APPEND targets_to_export ${TARGET_DEVICE_MANAGER_NAME})

    target_compile_definitions(${TARGET_DEVICE_MANAGER_NAME}
        PUBLIC
            DEPTHAI_DEVICE_MANAGER_ONLY
        PRIVATE
            DEPTHAI_TARGET_CORE
            DEPTHAI_DEVICE_VERSION="${DEPTHAI_DEVICE_VERSION}"
            DEPTHAI_BOOTLOADER_VERSION="${DEPTHAI_BOOTLOADER_VERSION}"
            DEPTHAI_DEVICE_RVC3_VERSION="${DEPTHAI_DEVICE_RVC3_VERSION}"
            DEPTHAI_DEVICE_RVC4_VERSION="${DEPTHAI_DEVICE_RVC4_VERSION}"
    )
    if(DEPTHAI_ENABLE_LIBUSB)
        target_compile_definitions(${TARGET_DEVICE_MANAGER_NAME} PRIVATE DEPTHAI_ENABLE_LIBUSB DEPTHAI_HAVE_LIBUSB_SUPPORT)
    endif()
    if(DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW)
        target_compile_definitions(${TARGET_DEVICE_MANAGER_NAME} PRIVATE DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW)
    endif()
    if(DEPTHAI_BINARIES_RESOURCE_COMPILE)
        target_link_libraries(${TARGET_DEVICE_MANAGER_NAME} PRIVATE "${DEPTHAI_BOOTLOADER_RESOURCE_LIBRARY_NAME}")
        target_compile_definitions(${TARGET_DEVICE_MANAGER_NAME} PRIVATE DEPTHAI_RESOURCE_COMPILED_BINARIES)
    endif()
    if(DEPTHAI_ENABLE_BACKWARD)
        target_compile_definitions(${TARGET_DEVICE_MANAGER_NAME} PRIVATE DEPTHAI_ENABLE_BACKWARD)
        target_link_libraries(${TARGET_DEVICE_MANAGER_NAME} PRIVATE Backward::Backward)
    endif()

    target_include_directories(${TARGET_DEVICE_MANAGER_NAME}
        PUBLIC
            "$<INSTALL_INTERFACE:include>"
            "$<INSTALL_INTERFACE:include/${DEPTHAI_SHARED_3RDPARTY_HEADERS_PATH}>"
            "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>"
            "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include>"
            "$<BUILD_INTERFACE:${DEPTHAI_SHARED_PUBLIC_INCLUDE}>"
            "$<BUILD_INTERFACE:${DEPTHAI_BOOTLOADER_SHARED_PUBLIC_INCLUDE}>"
        PRIVATE
            "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include/depthai>"
            "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include/depthai>"
            "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>"
            "$<BUILD_INTERFACE:${DEPTHAI_SHARED_INCLUDE}>"
            "$<BUILD_INTERFACE:${DEPTHAI_BOOTLOADER_SHARED_INCLUDE}>"
    )
    target_include_directories(${TARGET_DEVICE_MANAGER_NAME} SYSTEM PUBLIC "$<BUILD_INTERFACE:${DEPTHAI_SHARED_3RDPARTY_INCLUDE}>")

    target_link_libraries(${TARGET_DEVICE_MANAGER_NAME}
        PUBLIC
            nlohmann_json::nlohmann_json
        INTERFACE
            XLinkPublic
        PRIVATE
            libnop
            fmt::fmt
            spdlog::spdlog
            XLink
            Threads::Threads
            BZip2::BZip2
            LibArchive::LibArchive
            liblzma::liblzma
            semver::semver
    )

    add_default_flags(${TARGET_DEVICE_MANAGER_NAME})
    if(DEPTHAI_VCPKG_INTERNAL_ONLY)
        exclude_archive_libs_symbols(${TARGET_DEVICE_MANAGER_NAME})
    endif()
    set_property(TARGET ${TARGET_DEVICE_MANAGER_NAME} PROPERTY CXX_STANDARD 17)
    set_property(TARGET ${TARGET_DEVICE_MANAGER_NAME} PROPERTY CXX_STANDARD_REQUIRED ON)
    set_property(TARGET ${TARGET_DEVICE_MANAGER_NAME} PROPERTY CXX_EXTENSIONS OFF)
    target_compile_features(${TARGET_DEVICE_MANAGER_NAME} INTERFACE cxx_std_17)

    if(DEPTHAI_ENABLE_LIBUSB AND NOT XLINK_LIBUSB_SYSTEM)
        add_runtime_dependencies(${TARGET_DEVICE_MANAGER_NAME} usb-1.0)
    endif()
    if(APPLE)
        set_target_properties(${TARGET_DEVICE_MANAGER_NAME} PROPERTIES INSTALL_RPATH "@loader_path;@loader_path/")
    elseif(UNIX)
        set_target_properties(${TARGET_DEVICE_MANAGER_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN:$ORIGIN/")
    endif()
endif()

########################
# OpenCV Support 2
########################
if(DEPTHAI_HAVE_OPENCV_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
    # Add depthai-core-opencv library and depthai::core::opencv alias
    add_library(${TARGET_OPENCV_NAME}
        ${TARGET_OPENCV_SOURCES}
    )
    add_library("${PROJECT_NAME}::${TARGET_OPENCV_ALIAS}" ALIAS ${TARGET_OPENCV_NAME})
    # Specifies name of generated IMPORTED target (set to alias)
    set_target_properties(${TARGET_OPENCV_NAME} PROPERTIES EXPORT_NAME ${TARGET_OPENCV_ALIAS})

    # Add default flags
    add_default_flags(${TARGET_OPENCV_NAME})
    # The sources include the private headers of depthai-core
    target_include_directories(${TARGET_OPENCV_NAME} PRIVATE $<TARGET_PROPERTY:${TARGET_CORE_NAME},INCLUDE_DIRECTORIES>)

    # Link to OpenCV (publicly)
    target_link_libraries(${TARGET_OPENCV_NAME} PUBLIC ${REQUIRED_OPENCV_LIBRARIES} ${THIRDPARTY_OPENCV_LIBRARIES})

    # Specify that we are building target opencv
    target_compile_definitions(${TARGET_OPENCV_NAME} PUBLIC DEPTHAI_TARGET_OPENCV)
    target_compile_definitions(${TARGET_OPENCV_NAME} PUBLIC DEPTHAI_HAVE_OPENCV_SUPPORT)
    if(NOT DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4)
        target_link_libraries(${TARGET_OPENCV_NAME} PRIVATE OpenSSL::Crypto)
    endif()
    # Add public dependency to depthai::core library
    target_link_libraries(${TARGET_OPENCV_NAME} PUBLIC ${TARGET_CORE_NAME})

    # Add to clangformat target
    if(COMMAND target_clangformat_setup)
        target_clangformat_setup(${TARGET_OPENCV_NAME} "")
    endif()

    # Add to list of targets to export and install
    list(APPEND targets_to_export ${TARGET_OPENCV_NAME})
endif()


########################
# PCL Support 2
########################
if(DEPTHAI_HAVE_PCL_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        # Add depthai-core-pcl library and depthai::core::pcl alias
        add_library(${TARGET_PCL_NAME} ${TARGET_PCL_SOURCES})
        add_library("${PROJECT_NAME}::${TARGET_PCL_ALIAS}" ALIAS ${TARGET_PCL_NAME})
        # Specifies name of generated IMPORTED target (set to alias)
        set_target_properties(${TARGET_PCL_NAME} PROPERTIES EXPORT_NAME ${TARGET_PCL_ALIAS})

        # Add default flags
        add_default_flags(${TARGET_PCL_NAME})

        # Link to PCL (publicly)
        target_link_libraries(${TARGET_PCL_NAME} PUBLIC ${PCL_LIBRARIES})
        target_link_libraries(${TARGET_PCL_NAME} PUBLIC pcl_io_ply)

        # Specify that we are building target pcl
        target_compile_definitions(${TARGET_PCL_NAME} PUBLIC DEPTHAI_TARGET_PCL)
        target_compile_definitions(${TARGET_PCL_NAME} PUBLIC DEPTHAI_HAVE_PCL_SUPPORT)

        target_include_directories(${TARGET_PCL_NAME} PUBLIC ${PCL_INCLUDE_DIRS})
        target_link_directories(${TARGET_PCL_NAME} PUBLIC ${PCL_LIBRARY_DIRS})
        target_compile_definitions(${TARGET_PCL_NAME} PUBLIC ${PCL_DEFINITIONS})

        # Add public dependency to depthai::core library
        target_include_directories(${TARGET_CORE_NAME} PUBLIC $<TARGET_PROPERTY:${TARGET_PCL_NAME},INTERFACE_INCLUDE_DIRECTORIES>)
        target_link_libraries(${TARGET_PCL_NAME} PUBLIC ${TARGET_CORE_NAME})

        # Add to clangformat target
        if(COMMAND target_clangformat_setup)
            target_clangformat_setup(${TARGET_PCL_NAME} "")
        endif()

        # Add to list of targets to export and install
        list(APPEND targets_to_export ${TARGET_PCL_NAME})
endif()

########################
# RTABMap Support 2
########################
if(DEPTHAI_HAVE_RTABMAP_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
    if(NOT APPLE)
        SET(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib")
    endif()
    # Add depthai-rtabmap library and depthai::rtabmap alias
    add_library(${TARGET_RTABMAP_NAME}
    src/rtabmap/RTABMapConversions.cpp
    src/rtabmap/RTABMapVIO.cpp 
    src/rtabmap/RTABMapSLAM.cpp
    )
    add_library("${PROJECT_NAME}::${TARGET_RTABMAP_ALIAS}" ALIAS ${TARGET_RTABMAP_NAME})
    # Specifies name of generated IMPORTED target (set to alias)
    set_target_properties(${TARGET_RTABMAP_NAME} PROPERTIES EXPORT_NAME ${TARGET_RTABMAP_ALIAS})

    # Add default flags
    add_default_flags(${TARGET_RTABMAP_NAME})
    add_flag(${TARGET_RTABMAP_NAME} -Wno-switch-enum)
    # Link to RTABMap (publicly)
    target_link_libraries(${TARGET_RTABMAP_NAME} PRIVATE rtabmap::core ${TARGET_OPENCV_NAME} ${TARGET_PCL_NAME} ${THIRDPARTY_RTABMAP_LIBRARIES} spdlog::spdlog)

    target_include_directories(${TARGET_RTABMAP_NAME} PRIVATE "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>")
    # Add public compile definition indicating that RTABMap support is available
    set(DEPTHAI_HAVE_RTABMAP_SUPPORT ON)

    # Specify that we are building target rtabmap
    target_compile_definitions(${TARGET_RTABMAP_NAME} PUBLIC DEPTHAI_TARGET_RTABMAP)
    target_compile_definitions(${TARGET_RTABMAP_NAME} PUBLIC DEPTHAI_HAVE_RTABMAP_SUPPORT)
    # Add public dependency to depthai::core library
    target_link_libraries(${TARGET_RTABMAP_NAME} PUBLIC ${TARGET_CORE_NAME})

    # Add to clangformat target
    if(COMMAND target_clangformat_setup)
        target_clangformat_setup(${TARGET_RTABMAP_NAME} "")
    endif()

    # Add to list of targets to export and install
    list(APPEND targets_to_export ${TARGET_RTABMAP_NAME})

    message(STATUS "RTABMap and required libraries (${REQUIRED_RTABMAP_LIBRARIES}) found. RTABMap Support enabled")
endif()


########################
# Basalt Support 2
########################
if(DEPTHAI_HAVE_BASALT_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)

    # Add depthai-basalt library and depthai::basalt alias
    add_library(${TARGET_BASALT_NAME} src/basalt/BasaltVIO.cpp )
    add_library("${PROJECT_NAME}::${TARGET_BASALT_ALIAS}" ALIAS ${TARGET_BASALT_NAME})

    # Specifies name of generated IMPORTED target (set to alias)
    set_target_properties(${TARGET_BASALT_NAME} PROPERTIES EXPORT_NAME ${TARGET_BASALT_ALIAS})

    # Add default flags
    add_default_flags(${TARGET_BASALT_NAME})
    add_flag(${TARGET_BASALT_NAME} -Wno-switch-enum)

    # Link to Basalt (publicly)
    target_link_libraries(${TARGET_BASALT_NAME} PRIVATE ${THIRDPARTY_BASALT_LIBRARIES} ${TARGET_OPENCV_NAME} spdlog::spdlog)
    # Add public compile definition indicating that Basalt support is available
    set(DEPTHAI_HAVE_BASALT_SUPPORT ON)

    # Specify that we are building target basalt
    target_compile_definitions(${TARGET_BASALT_NAME} PUBLIC DEPTHAI_TARGET_BASALT)
    target_compile_definitions(${TARGET_BASALT_NAME} PUBLIC DEPTHAI_HAVE_BASALT_SUPPORT)

    # Add public dependency to depthai::core library
    target_link_libraries(${TARGET_BASALT_NAME} PUBLIC ${TARGET_CORE_NAME})

    # Add to clangformat target
    if(COMMAND target_clangformat_setup)
        target_clangformat_setup(${TARGET_BASALT_NAME} "")
    endif()

    # Add to list of targets to export and install
    list(APPEND targets_to_export ${TARGET_BASALT_NAME})

    message(STATUS "Basalt and required libraries (${REQUIRED_BASALT_LIBRARIES}) found. Basalt Support enabled")
endif()

########################
# OKVIS2 Support 2
########################
if(DEPTHAI_HAVE_OKVIS_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
    add_library(${TARGET_OKVIS_NAME} ${TARGET_OKVIS_SOURCES})
    add_library("${PROJECT_NAME}::${TARGET_OKVIS_ALIAS}" ALIAS ${TARGET_OKVIS_NAME})
    set_target_properties(${TARGET_OKVIS_NAME} PROPERTIES EXPORT_NAME ${TARGET_OKVIS_ALIAS})

    add_default_flags(${TARGET_OKVIS_NAME})
    add_flag(${TARGET_OKVIS_NAME} -Wno-switch-enum)

    target_link_libraries(${TARGET_OKVIS_NAME} PRIVATE ${THIRDPARTY_OKVIS_LIBRARIES} glog::glog ${TARGET_OPENCV_NAME} spdlog::spdlog)
    target_include_directories(${TARGET_OKVIS_NAME} PRIVATE "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>")
    target_compile_definitions(${TARGET_OKVIS_NAME} PUBLIC DEPTHAI_TARGET_OKVIS)
    target_compile_definitions(${TARGET_OKVIS_NAME} PUBLIC DEPTHAI_HAVE_OKVIS_SUPPORT)
    target_link_libraries(${TARGET_OKVIS_NAME} PUBLIC ${TARGET_CORE_NAME})

    if(COMMAND target_clangformat_setup)
        target_clangformat_setup(${TARGET_OKVIS_NAME} "")
    endif()

    list(APPEND targets_to_export ${TARGET_OKVIS_NAME})

    message(STATUS "OKVIS2 found. Target ${TARGET_OKVIS_NAME} enabled")
endif()

########################
# Combined target
########################
set(TARGET_ALL_ALIAS all)
set(TARGET_ALL_NAME ${PROJECT_NAME}-all)
if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_HAVE_PCL_SUPPORT AND DEPTHAI_HAVE_BASALT_SUPPORT AND DEPTHAI_HAVE_RTABMAP_SUPPORT)
    add_library(${TARGET_ALL_NAME} INTERFACE)
    add_library("${PROJECT_NAME}::${TARGET_ALL_ALIAS}" ALIAS ${TARGET_ALL_NAME})
    # Specifies name of generated IMPORTED target (set to alias)
    set_target_properties(${TARGET_ALL_NAME} PROPERTIES EXPORT_NAME ${TARGET_ALL_ALIAS})
    target_link_libraries(${TARGET_ALL_NAME} INTERFACE ${TARGET_CORE_NAME} ${TARGET_OPENCV_NAME} ${TARGET_PCL_NAME} ${TARGET_BASALT_NAME} ${TARGET_RTABMAP_NAME})

    # Add to list of targets to export and install
    list(APPEND targets_to_export ${TARGET_ALL_NAME})

    message(STATUS "OpenCV, PCL, Basalt and RTABMap found. Combined target enabled")
endif()



########################
# Sanitizers
########################
if(DEPTHAI_SANITIZE)
    find_package(Sanitizers)
    add_sanitizers(${TARGET_CORE_NAME})
    if(DEPTHAI_BUILD_DEVICE_MANAGER)
        add_sanitizers(${TARGET_DEVICE_MANAGER_NAME})
    endif()
    if(DEPTHAI_HAVE_OPENCV_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        add_sanitizers(${TARGET_OPENCV_NAME})
    endif()
    if(DEPTHAI_HAVE_RTABMAP_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        add_sanitizers(${TARGET_RTABMAP_NAME})
    endif()
    if(DEPTHAI_HAVE_BASALT_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        add_sanitizers(${TARGET_BASALT_NAME})
    endif()
    if(DEPTHAI_HAVE_OKVIS_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        add_sanitizers(${TARGET_OKVIS_NAME})
    endif()
    if(DEPTHAI_HAVE_PCL_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        add_sanitizers(${TARGET_PCL_NAME})
    endif()
    if(DEPTHAI_XLINK_LOCAL)
        add_sanitizers(XLink)
        if(XLINK_LIBUSB_LOCAL)
            add_sanitizers(usb-1.0)
        endif()
    endif()
endif()
function(private_data)
            set(one URL SHA1 CREDENTIALS LOCATION FILE)
            set(multiple HTTPHEADER)

            cmake_parse_arguments(x "" "${one}" "${multiple}" "${ARGN}")

            if(x_HTTPHEADER)
                message(FATAL_ERROR "HTTPHEADER argument of private_data not supported if HUNTER_ENABLED is OFF")
            endif()
            if(x_CREDENTIALS)
                message(FATAL_ERROR "CREDENTIALS argument of private_data not supported if HUNTER_ENABLED is OFF")
            endif()

            if(NOT x_URL)
                message(FATAL_ERROR "URL not provided to private_data")
            endif()
            if(NOT x_SHA1)
                message(FATAL_ERROR "SHA1 not provided to private_data")
            endif()
            if(NOT x_FILE)
                message(FATAL_ERROR "FILE not provided to private_data")
            endif()
            if(NOT x_LOCATION)
                message(FATAL_ERROR "LOCATION not provided to private_data")
            endif()

            set(x_DOWNLOAD_LOCATION "${CMAKE_CURRENT_BINARY_DIR}/_private_data/${x_FILE}")

            file(DOWNLOAD
                ${x_URL}
                ${x_DOWNLOAD_LOCATION}
                EXPECTED_HASH SHA1=${x_SHA1}
                TLS_VERIFY ON
            )

            # Set the output variable
            set(${x_LOCATION} "${x_DOWNLOAD_LOCATION}" PARENT_SCOPE)
endfunction()

########################
# Testing infrastructure
########################
include(CTest)
enable_testing()

########################
# Tests
########################
if (DEPTHAI_BUILD_TESTS)
    add_subdirectory(tests)
endif()

########################
# Examples (can also act as tests)
########################
if (DEPTHAI_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if (EMSCRIPTEN)
    add_subdirectory(bindings/js)
endif()

if (DEPTHAI_BUILD_PYTHON)
  add_subdirectory(bindings/python)
endif()

########################
# Documentation
########################
if (DEPTHAI_BUILD_DOCS)
    include(DepthaiDoxygen)
    DepthaiDoxygen()
endif()

########################
# Build configuration
########################
# Add year information
string(TIMESTAMP BUILD_DATETIME "%Y-%m-%d %H:%M:%S +0000" UTC)
message(STATUS "BUILD_DATETIME: ${BUILD_DATETIME}, BUILD_COMMIT: ${BUILD_COMMIT}, BUILD_COMMIT_DATETIME: ${BUILD_COMMIT_DATETIME}")

# Configure build information (version, opencv, pcl support)
set(DEPTHAI_VERSION_HEADER "${CMAKE_CURRENT_BINARY_DIR}/include/depthai/build/version.hpp")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/include/depthai/build")
# About 70 sources include version.hpp through ErrorMacros.hpp. When only the time changed, keep the
# BUILD_DATETIME of the existing header, so that a reconfigure does not compile them all again.
if(EXISTS "${DEPTHAI_VERSION_HEADER}")
    file(READ "${DEPTHAI_VERSION_HEADER}" _old_version_header)
    if(_old_version_header MATCHES "BUILD_DATETIME = \"([^\"]*)\"")
        set(_new_build_datetime "${BUILD_DATETIME}")
        set(BUILD_DATETIME "${CMAKE_MATCH_1}")
        configure_file("${CMAKE_CURRENT_LIST_DIR}/cmake/version.hpp.in" "${CMAKE_CURRENT_BINARY_DIR}/version.hpp.check")
        file(READ "${CMAKE_CURRENT_BINARY_DIR}/version.hpp.check" _check_version_header)
        if(NOT _check_version_header STREQUAL _old_version_header)
            set(BUILD_DATETIME "${_new_build_datetime}")
        endif()
    endif()
endif()
configure_file(
    "${CMAKE_CURRENT_LIST_DIR}/cmake/version.hpp.in"
    "${DEPTHAI_VERSION_HEADER}"
)

# The public compile definitions of depthai::core as a header, for consumers that do not use CMake
set(DEPTHAI_DEFINITIONS_HEADER "${CMAKE_CURRENT_BINARY_DIR}/include/depthai/build/definitions.hpp")
get_target_property(_public_definitions ${TARGET_CORE_NAME} INTERFACE_COMPILE_DEFINITIONS)
set(DEPTHAI_PUBLIC_DEFINITIONS "")
foreach(_definition IN LISTS _public_definitions)
    if(_definition MATCHES "^([A-Za-z_][A-Za-z0-9_]*)(=(.*))?$")
        set(_value "1")
        if(CMAKE_MATCH_2)
            set(_value "${CMAKE_MATCH_3}")
        endif()
        string(APPEND DEPTHAI_PUBLIC_DEFINITIONS "#ifndef ${CMAKE_MATCH_1}\n    #define ${CMAKE_MATCH_1} ${_value}\n#endif\n")
    elseif(_definition)
        message(STATUS "Public compile definition '${_definition}' is not in ${DEPTHAI_DEFINITIONS_HEADER}")
    endif()
endforeach()
configure_file("${CMAKE_CURRENT_LIST_DIR}/cmake/definitions.hpp.in" "${DEPTHAI_DEFINITIONS_HEADER}" @ONLY)

########################
# Export and install
########################
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# Add additional targets to export group
if(NOT BUILD_SHARED_LIBS)
    list(APPEND targets_to_export XLink depthai-imgproc-rust)
    if(DEPTHAI_BINARIES_RESOURCE_COMPILE)
        list(APPEND targets_to_export ${DEPTHAI_RESOURCE_LIBRARY_NAME} cmrc-base)
        if(DEPTHAI_BUILD_DEVICE_MANAGER)
            list(APPEND targets_to_export ${DEPTHAI_BOOTLOADER_RESOURCE_LIBRARY_NAME})
        endif()
    endif()
    if(DEPTHAI_ENABLE_PROTOBUF)
        list(APPEND targets_to_export messages)
    endif()
    if(DEPTHAI_ENABLE_REMOTE_CONNECTION)
        list(APPEND targets_to_export foxglove_websocket)
    endif()
endif()

# Export targets (capability to import current build directory)
export(TARGETS ${targets_to_export} NAMESPACE ${PROJECT_NAME}:: FILE "${PROJECT_NAME}Targets.cmake")

# Dependencies file
configure_file("cmake/${PROJECT_NAME}Dependencies.cmake" ${PROJECT_NAME}Dependencies.cmake COPYONLY)

# Write project version
write_basic_package_version_file(${PROJECT_NAME}ConfigVersion.cmake VERSION ${PROJECT_VERSION} COMPATIBILITY AnyNewerVersion)

# Configure config file (one for exporting build directory, one for installation)
configure_file(cmake/${PROJECT_NAME}Config.cmake.in ${PROJECT_NAME}Config.cmake @ONLY)

# Config for installation
set(DEPTHAI_DEPENDENCIES_INSTALLATION_PATH_REL "./dependencies")
configure_file(cmake/${PROJECT_NAME}Config.cmake.in _install/${PROJECT_NAME}Config.cmake @ONLY)

# Modify RPath to point to the cmake/depthai/dependencies/lib
# note: macOS is APPLE and also UNIX!
if(APPLE)
  set_target_properties(${TARGET_CORE_NAME} PROPERTIES INSTALL_RPATH "@loader_path;@loader_path/")
elseif(UNIX)
  set_target_properties(${TARGET_CORE_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN:$ORIGIN/")
endif()

# Export to CMake registry if specified
if(CMAKE_EXPORT_PACKAGE_REGISTRY)
    export(PACKAGE depthai)
endif()

if(DEPTHAI_INSTALL)

    # Install targets
    install(
        TARGETS ${targets_to_export}
        EXPORT ${PROJECT_EXPORT_GROUP}
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    )

    if(NOT BUILD_SHARED_LIBS)
        install(FILES "${DEPTHAI_RUST_ARCHIVE}" DESTINATION "${CMAKE_INSTALL_LIBDIR}")
    endif()

    # Install depthai public headers
    install(DIRECTORY include/depthai DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
    install(FILES "${DEPTHAI_VERSION_HEADER}" "${DEPTHAI_DEFINITIONS_HEADER}" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/depthai/build")
    # Install license and notices
    install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE" DESTINATION "${CMAKE_INSTALL_DATAROOTDIR}/${PROJECT_NAME}")
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/notices/" DESTINATION "${CMAKE_INSTALL_DATAROOTDIR}/${PROJECT_NAME}/notices")
    # Install depthai-bootloader-shared public headers
    install(DIRECTORY "${DEPTHAI_BOOTLOADER_SHARED_PUBLIC_INCLUDE}/" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
    # Install resources if not RC'd
    if(NOT DEPTHAI_BINARIES_RESOURCE_COMPILE)
        install(DIRECTORY "${DEPTHAI_RESOURCES_OUTPUT_DIR}/" DESTINATION "${CMAKE_INSTALL_DATAROOTDIR}/${PROJECT_NAME}")
    endif()
    # Install any required dll files
    if(DEFINED required_dll_files)
        set(DLL_INSTALLATION_DIR "${CMAKE_INSTALL_LIBDIR}")
        if(WIN32)
            set(DLL_INSTALLATION_DIR "${CMAKE_INSTALL_BINDIR}")
        endif()
        message(STATUS "Required dlls for core are: ${required_dll_files} and they will be installed to ${DLL_INSTALLATION_DIR}")
        install(FILES ${required_dll_files} DESTINATION "${DLL_INSTALLATION_DIR}")
    endif()

    # Install export group (information about targets)
    install(EXPORT ${PROJECT_EXPORT_GROUP}
        NAMESPACE ${PROJECT_NAME}::
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}"
    )

    # Install CMake specific files
    install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/_install/${PROJECT_NAME}Config.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}"
    )

endif()
