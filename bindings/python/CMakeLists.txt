cmake_minimum_required(VERSION 3.20)

# Set policies
# CMP0074 dictates that find_package searches environment variable "[packageName]_ROOT" along with regular variable [packageName]_ROOT
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW) # Only introduced in 3.12
endif()

if(POLICY CMP0028)
  cmake_policy(SET CMP0028 NEW)
endif()

# Specify path separator
set(SYS_PATH_SEPARATOR ";")
if(UNIX)
    set(SYS_PATH_SEPARATOR ":")
endif()

# Move binary dir if windows, to shorten the path
if(WIN32)
    set(HUNTER_BINARY_DIR "${HUNTER_GATE_ROOT}/_bin" CACHE STRING "Hunter binary directory")
endif()

# Pybindings project
set(TARGET_NAME depthai)
project(depthai VERSION "0") # revision of bindings [depthai-core].[rev]

# Add module paths
list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake/")

# Constants
set(DOCSTRINGS_INCLUDE_PLACEHOLDER_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated/include)
set(DOCSTRINGS_INCLUDE_PLACEHOLDER_PATH ${DOCSTRINGS_INCLUDE_PLACEHOLDER_DIR}/docstring.hpp)
set(DEFAULT_DOCSTRINGS_OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/generated/depthai_python_docstring.hpp)

# First specify options
# option(DEPTHAI_PYTHON_USE_FIND_PACKAGE "Use find_package for depthai-core" OFF)
option(DEPTHAI_PYTHON_ENABLE_TESTS "Enable tests" OFF)
option(DEPTHAI_PYTHON_ENABLE_EXAMPLES "Enable examples" OFF)
option(DEPTHAI_PYTHON_BUILD_DOCSTRINGS "Generate docstrings from header files if module 'pybind11_mkdoc' available" ON)
option(DEPTHAI_PYTHON_EMBEDDED_MODULE "Create an embeddable module" OFF)
option(DEPTHAI_PYTHON_STABLE_ABI "Build Python bindings against Python's Stable ABI (abi3, Python 3.12+)" OFF)
option(DEPTHAI_PYTHON_GIL_FREE "Declare Python bindings safe to run with the GIL disabled" OFF)
include(CMakeDependentOption)
cmake_dependent_option(DEPTHAI_PYTHON_TEST_GIL_DISABLED
    "Run Python tests and examples with PYTHON_GIL=0 and verify GIL state"
    OFF "DEPTHAI_PYTHON_GIL_FREE" OFF)
option(DEPTHAI_PYTHON_TEST_SKIP_MISSING_DEPENDENCIES "Skip examples whose optional Python dependencies are unavailable" OFF)
set(DEPTHAI_PYTHON_TEST_EXTRA_PATH "" CACHE PATH "Additional Python module directory for tests and examples (e.g. an OpenCV python_loader)")
set(DEPTHAI_PYTHON_TEST_ENVIRONMENT "")
if(DEPTHAI_PYTHON_TEST_GIL_DISABLED)
    execute_process(
        COMMAND ${PYTHON_EXECUTABLE} -c "import sysconfig; print(sysconfig.get_config_var('Py_GIL_DISABLED') == 1)"
        OUTPUT_VARIABLE DEPTHAI_PYTHON_IS_FREE_THREADED
        OUTPUT_STRIP_TRAILING_WHITESPACE
        COMMAND_ERROR_IS_FATAL ANY
    )
    if(NOT DEPTHAI_PYTHON_IS_FREE_THREADED STREQUAL "True")
        message(FATAL_ERROR "DEPTHAI_PYTHON_TEST_GIL_DISABLED requires a free-threaded Python interpreter")
    endif()
    set(DEPTHAI_PYTHON_TEST_ENVIRONMENT "PYTHON_GIL=0" "DEPTHAI_REQUIRE_GIL_DISABLED=1")
endif()

# Add pybind11 dependency
#add_subdirectory(pybind11-2.5.0)

# Disable LTO if MINGW compiler
if(MINGW)
    set(PYBIND11_LTO_CXX_FLAGS "" CACHE STRING "" FORCE)
endif()

# Add external dependencies
add_subdirectory(external)

set(SOURCE_LIST
    src/py_bindings.cpp
    src/XLinkBindings.cpp
    src/DeviceBindings.cpp
    src/CalibrationHandlerBindings.cpp
    src/DeviceBootloaderBindings.cpp
    src/DatatypeBindings.cpp
    src/MessageQueueBindings.cpp
    src/pipeline/PipelineBindings.cpp
    src/pipeline/CommonBindings.cpp
    src/pipeline/AssetManagerBindings.cpp
    src/openvino/OpenVINOBindings.cpp
    src/nn_archive/NNArchiveBindings.cpp
    src/log/LogBindings.cpp
    src/VersionBindings.cpp
    src/PlatformBindings.cpp
    src/CrashDumpBindings.cpp
    src/common/ModelTypeBindings.cpp

    src/pipeline/node/NodeBindings.cpp

    src/pipeline/node/ColorCameraBindings.cpp
    src/pipeline/node/CameraBindings.cpp
    src/pipeline/node/HostCameraBindings.cpp
    src/pipeline/node/DisplayBindings.cpp
    src/pipeline/node/MonoCameraBindings.cpp
    src/pipeline/node/StereoDepthBindings.cpp
    src/pipeline/node/NeuralNetworkBindings.cpp
    src/pipeline/node/GateBindings.cpp
    src/pipeline/node/VideoEncoderBindings.cpp
    src/pipeline/node/ImageManipBindings.cpp
    src/pipeline/node/SPIOutBindings.cpp
    src/pipeline/node/SPIInBindings.cpp
    src/pipeline/node/DetectionNetworkBindings.cpp
    src/pipeline/node/SystemLoggerBindings.cpp
    src/pipeline/node/ScriptBindings.cpp
    src/pipeline/node/SpatialLocationCalculatorBindings.cpp
    src/pipeline/node/SpatialDetectionNetworkBindings.cpp
    src/pipeline/node/ObjectTrackerBindings.cpp
    src/pipeline/node/IMUBindings.cpp
    src/pipeline/node/EdgeDetectorBindings.cpp
    src/pipeline/node/FeatureTrackerBindings.cpp
    src/pipeline/node/ThermalBindings.cpp
    src/pipeline/node/ToFBindings.cpp
    src/pipeline/node/AprilTagBindings.cpp
    src/pipeline/node/DetectionParserBindings.cpp
    src/pipeline/node/SegmentationParserBindings.cpp
    src/pipeline/node/WarpBindings.cpp
    src/pipeline/node/SyncBindings.cpp
    src/pipeline/node/BenchmarkBindings.cpp
    src/pipeline/node/UVCBindings.cpp
    src/pipeline/node/ToFBindings.cpp
    src/pipeline/node/PointCloudBindings.cpp
    src/pipeline/node/MessageDemuxBindings.cpp
    src/pipeline/node/HostNodeBindings.cpp
    src/pipeline/node/RecordBindings.cpp
    src/pipeline/node/ReplayBindings.cpp
    src/pipeline/node/ImageAlignBindings.cpp
    src/pipeline/node/StitchingBindings.cpp
    src/pipeline/datatype/ImgDetectionsFilterConfigBindings.cpp
    src/pipeline/node/ImgDetectionsFilterBindings.cpp
    src/pipeline/node/AlignBindings.cpp
    src/pipeline/node/RGBDBindings.cpp
    src/pipeline/node/ImageFiltersBindings.cpp
    src/pipeline/node/RectificationBindings.cpp
    src/pipeline/node/NeuralDepthBindings.cpp
    src/pipeline/node/GPUStereoBindings.cpp
    src/pipeline/node/DepthBindings.cpp
    src/pipeline/node/NeuralAssistedStereoBindings.cpp
    src/pipeline/FilterParamsBindings.cpp
    src/pipeline/node/VppBindings.cpp
    src/pipeline/datatype/ADatatypeBindings.cpp
    src/pipeline/datatype/AprilTagConfigBindings.cpp
    src/pipeline/datatype/AprilTagsBindings.cpp
    src/pipeline/datatype/BufferBindings.cpp
    src/pipeline/datatype/ProtoSerializableBindings.cpp
    src/pipeline/datatype/TransformableBindings.cpp
    src/pipeline/datatype/CameraControlBindings.cpp
    src/pipeline/datatype/EdgeDetectorConfigBindings.cpp
    src/pipeline/datatype/FeatureTrackerConfigBindings.cpp
    src/pipeline/datatype/GateControlBindings.cpp
    src/pipeline/datatype/RecordControlBindings.cpp
    src/pipeline/datatype/RecordStatusBindings.cpp
    src/pipeline/datatype/ThermalConfigBindings.cpp
    src/pipeline/datatype/ToFConfigBindings.cpp
    src/pipeline/datatype/ImageManipConfigBindings.cpp
    src/pipeline/datatype/ImgDetectionsBindings.cpp
    src/pipeline/datatype/DetectionParserConfigBindings.cpp
    src/pipeline/datatype/SyncConfigBindings.cpp
    src/pipeline/datatype/SegmentationParserConfigBindings.cpp
    src/pipeline/datatype/SegmentationMaskBindings.cpp
    src/pipeline/datatype/ImgFrameBindings.cpp
    src/pipeline/datatype/EncodedFrameBindings.cpp
    src/pipeline/datatype/IMUDataBindings.cpp
    src/pipeline/datatype/MapDataBindings.cpp
    src/pipeline/datatype/MessageGroupBindings.cpp
    src/pipeline/datatype/NNDataBindings.cpp
    src/pipeline/datatype/NeuralDepthConfigBindings.cpp
    src/pipeline/datatype/OdometryBindings.cpp
    src/pipeline/datatype/GPUStereoConfigBindings.cpp
    src/pipeline/datatype/RGBDDataBindings.cpp
    src/pipeline/datatype/SpatialImgDetectionsBindings.cpp
    src/pipeline/datatype/SpatialLocationCalculatorConfigBindings.cpp
    src/pipeline/datatype/SpatialLocationCalculatorDataBindings.cpp
    src/pipeline/datatype/StereoDepthConfigBindings.cpp
    src/pipeline/datatype/SystemInformationBindings.cpp
    src/pipeline/datatype/TrackedFeaturesBindings.cpp
    src/pipeline/datatype/TrackletsBindings.cpp
    src/pipeline/datatype/BenchmarkReportBindings.cpp
    src/pipeline/datatype/PointCloudConfigBindings.cpp
    src/pipeline/datatype/ObjectTrackerConfigBindings.cpp
    src/pipeline/datatype/PointCloudDataBindings.cpp
    src/pipeline/datatype/PipelineEventBindings.cpp
    src/pipeline/datatype/PipelineStateBindings.cpp
    src/pipeline/datatype/TransformDataBindings.cpp
    src/pipeline/datatype/ImageAlignConfigBindings.cpp
    src/pipeline/datatype/AlignConfigBindings.cpp
    src/pipeline/datatype/ImgAnnotationsBindings.cpp
    src/pipeline/datatype/VppConfigBindings.cpp
    src/remote_connection/RemoteConnectionBindings.cpp

    src/capabilities/CapabilityBindings.cpp
    src/capabilities/CapabilityRangeBindings.cpp
    src/capabilities/ImgFrameCapabilityBindings.cpp

    src/modelzoo/ZooBindings.cpp

    src/remote_connection/RemoteConnectionBindings.cpp
    src/utility/EventsManagerBindings.cpp
)

if(DEPTHAI_BUILD_BETA)
    list(APPEND SOURCE_LIST
        src/beta/device/MultiDeviceCalibrationHandlerBindings.cpp
        src/beta/datatype/ClassificationsBindings.cpp
        src/beta/datatype/ClustersBindings.cpp
        src/beta/datatype/KeypointsBindings.cpp
        src/beta/datatype/LinesBindings.cpp
        src/beta/datatype/Map2DBindings.cpp
        src/beta/datatype/PredictionsBindings.cpp
        src/beta/datatype/MultiDeviceCalibrationControlBindings.cpp
        src/beta/datatype/MultiDeviceCalibrationResultBindings.cpp
        src/beta/datatype/ClassificationSequenceParserConfigBindings.cpp
        src/beta/datatype/FastSAMParserConfigBindings.cpp
        src/beta/datatype/HRNetParserConfigBindings.cpp
        src/beta/datatype/MLSDParserConfigBindings.cpp
        src/beta/datatype/MPPalmDetectionParserConfigBindings.cpp
        src/beta/datatype/MapOutputParserConfigBindings.cpp
        src/beta/datatype/PPTextDetectionParserConfigBindings.cpp
        src/beta/datatype/RFDETRParserConfigBindings.cpp
        src/beta/datatype/SCRFDParserConfigBindings.cpp
        src/beta/datatype/SuperAnimalParserConfigBindings.cpp
        src/beta/datatype/XFeatMonoParserConfigBindings.cpp
        src/beta/datatype/XFeatStereoParserConfigBindings.cpp
        src/beta/datatype/YuNetParserConfigBindings.cpp
        src/beta/node/ClassificationParserBindings.cpp
        src/beta/node/ClassificationSequenceParserBindings.cpp
        src/beta/node/EmbeddingsParserBindings.cpp
        src/beta/node/FastSAMParserBindings.cpp
        src/beta/node/HRNetParserBindings.cpp
        src/beta/node/ImageOutputParserBindings.cpp
        src/beta/node/KeypointParserBindings.cpp
        src/beta/node/LaneDetectionParserBindings.cpp
        src/beta/node/MapOutputParserBindings.cpp
        src/beta/node/MLSDParserBindings.cpp
        src/beta/node/MPPalmDetectionParserBindings.cpp
        src/beta/node/PPTextDetectionParserBindings.cpp
        src/beta/node/RegressionParserBindings.cpp
        src/beta/node/RFDETRParserBindings.cpp
        src/beta/node/SCRFDParserBindings.cpp
        src/beta/node/SuperAnimalParserBindings.cpp
        src/beta/node/ToFStereoFusionBindings.cpp
        src/beta/node/XFeatMonoParserBindings.cpp
        src/beta/node/XFeatStereoParserBindings.cpp
        src/beta/node/YuNetParserBindings.cpp
    )
endif()

if(DEPTHAI_OPENCV_SUPPORT)
    list(APPEND SOURCE_LIST
        src/utility/NDArrayConverter.cpp
    )
endif()

if(DEPTHAI_BASALT_SUPPORT)
    list(APPEND SOURCE_LIST
        src/pipeline/node/BasaltVIOBindings.cpp
    )
endif()

if(DEPTHAI_OKVIS_SUPPORT)
    list(APPEND SOURCE_LIST
        src/pipeline/node/OkvisSLAMBindings.cpp
    )
endif()

if(DEPTHAI_RTABMAP_SUPPORT)
    list(APPEND SOURCE_LIST
        src/pipeline/node/RTABMapVIOBindings.cpp
        src/pipeline/node/RTABMapSLAMBindings.cpp
    )
endif()

if(DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    list(APPEND SOURCE_LIST
        src/pipeline/node/DynamicCalibrationBindings.cpp
        src/pipeline/datatype/DynamicCalibrationResultsBindings.cpp
        src/pipeline/datatype/DynamicCalibrationControlBindings.cpp
        src/pipeline/node/AutoCalibrationBindings.cpp
        src/pipeline/datatype/AutoCalibrationConfigBindings.cpp
        src/pipeline/datatype/AutoCalibrationResultBindings.cpp
    )
    if(DEPTHAI_BUILD_BETA)
        list(APPEND SOURCE_LIST
            src/beta/node/MultiDeviceCalibrationBindings.cpp
        )
    endif()
endif()

# Add files for python module
# Only the module entry point needs the GIL declaration switch.
set_property(SOURCE src/py_bindings.cpp APPEND PROPERTY COMPILE_DEFINITIONS
    "DEPTHAI_PYTHON_GIL_FREE=$<BOOL:${DEPTHAI_PYTHON_GIL_FREE}>")
set(DEPTHAI_PYTHON_STABLE_ABI_ARG "")
if(DEPTHAI_PYTHON_STABLE_ABI)
    if(DEPTHAI_PYTHON_EMBEDDED_MODULE)
        message(FATAL_ERROR "DEPTHAI_PYTHON_STABLE_ABI is not supported with DEPTHAI_PYTHON_EMBEDDED_MODULE")
    endif()
    if(DEPTHAI_PYTHON_GIL_FREE)
        message(FATAL_ERROR "DEPTHAI_PYTHON_STABLE_ABI is not supported with DEPTHAI_PYTHON_GIL_FREE")
    endif()
    set(DEPTHAI_PYTHON_STABLE_ABI_ARG STABLE_ABI)
endif()

if(DEPTHAI_PYTHON_EMBEDDED_MODULE)
    add_library(${TARGET_NAME} ${SOURCE_LIST})
    # pybind11_add_module sets this for the normal module. pybind11 declares its namespace with hidden visibility,
    # and without this preset GCC warns for each class that derives from a pybind11 class (-Wattributes).
    set_target_properties(${TARGET_NAME} PROPERTIES CXX_VISIBILITY_PRESET hidden)
else()
    # pybind11 adds -flto to Release builds, and GCC then runs all LTO code generation of the module
    # in one process ("using serial compilation of 128 LTRANS jobs"). -flto=auto runs it in parallel.
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 10 AND NOT MINGW
       AND NOT DEFINED CMAKE_INTERPROCEDURAL_OPTIMIZATION)
        set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
        set(DEPTHAI_PYTHON_GCC_PARALLEL_LTO ON)
    endif()
    pybind11_add_module(${TARGET_NAME} ${DEPTHAI_PYTHON_STABLE_ABI_ARG} ${SOURCE_LIST})
    if(DEPTHAI_PYTHON_GCC_PARALLEL_LTO)
        target_compile_options(${TARGET_NAME} PRIVATE "$<$<CONFIG:Release,MinSizeRel>:-flto=auto;-fno-fat-lto-objects>")
        target_link_options(${TARGET_NAME} PRIVATE "$<$<CONFIG:Release,MinSizeRel>:-flto=auto>")
    endif()
    # When depthai-core hides the symbols of its static dependencies, the module links its own copy
    # of the few that it uses (spdlog, zlib). Do not export these copies from the module either.
    if(DEPTHAI_EXCLUDE_ARCHIVE_LIBS_SYMBOLS AND COMMAND exclude_archive_libs_symbols)
        exclude_archive_libs_symbols(${TARGET_NAME})
    endif()
    # Removes most of the unused static OpenCV code that the module links
    if(DEPTHAI_LINK_GC_SECTIONS AND COMMAND gc_unused_sections)
        gc_unused_sections(${TARGET_NAME})
    endif()
    # The module is glue code between Python and depthai-core, so build it with -O2, not with the -O3
    # of CMAKE_CXX_FLAGS_RELEASE. -O3 duplicates code (loop unswitching/peeling, function cloning)
    # in each binding, which makes the module ~6% larger (x7 in the wheel). In the measured binding
    # paths (ImgFrame, MessageQueue, getters) the speed difference was within the noise (~5%).
    # Also a link option: with LTO, some compilers (Clang) take the level from the link command.
    if(CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$")
        target_compile_options(${TARGET_NAME} PRIVATE "$<$<CONFIG:Release>:-O2>")
        target_link_options(${TARGET_NAME} PRIVATE "$<$<CONFIG:Release>:-O2>")
        # NNData numpy <-> tensor conversion is a hot loop: keep -O3 for it (with -O2 it is ~8% slower)
        set_property(SOURCE src/pipeline/datatype/NNDataBindings.cpp APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3>")
    endif()
endif()
if(DEPTHAI_UNITY_BUILD)
    set_target_properties(${TARGET_NAME} PROPERTIES UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 8)
    # HostNodeBindings.cpp has a file-scope using-directive. NNDataBindings.cpp must define
    # FORCE_IMPORT_ARRAY before its first include.
    set_source_files_properties(src/pipeline/node/HostNodeBindings.cpp src/pipeline/datatype/NNDataBindings.cpp
        src/utility/NDArrayConverter.cpp
        PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON
    )
endif()

if(WIN32)
    # Copy dlls to target directory - Windows only
    # Do not copy the Python interpreter DLL (python3XX.dll): the interpreter that imports the module
    # has already loaded it, so a copy next to the module is never used.
    set(DEPTHAI_PYTHON_INTERPRETER_DLL_REGEX "(^|[/\\\\])python3[0-9]*t?(_d)?\\.dll$")
    # TARGET_RUNTIME_DLLS generator expression available since CMake 3.21
    if(CMAKE_VERSION VERSION_LESS "3.21")
        file(GLOB depthai_dll_libraries "${HUNTER_INSTALL_PREFIX}/bin/*.dll")
        list(FILTER depthai_dll_libraries EXCLUDE REGEX "${DEPTHAI_PYTHON_INTERPRETER_DLL_REGEX}")
    else()
        set(depthai_dll_libraries "$<FILTER:$<TARGET_RUNTIME_DLLS:${TARGET_NAME}>,EXCLUDE,${DEPTHAI_PYTHON_INTERPRETER_DLL_REGEX}>")
    endif()
    add_custom_command(TARGET ${TARGET_NAME} POST_BUILD COMMAND
        "$<$<BOOL:${depthai_dll_libraries}>:${CMAKE_COMMAND};-E;copy_if_different;${depthai_dll_libraries};$<TARGET_FILE_DIR:${TARGET_NAME}>>"
        COMMAND_EXPAND_LISTS
        VERBATIM
    )

    # Disable "d" postfix, so python can import the library as is
    set_target_properties(${TARGET_NAME} PROPERTIES DEBUG_POSTFIX "")
endif()

# Add stubs (pyi) generation step after building bindings
execute_process(COMMAND "${PYTHON_EXECUTABLE}" "-c" "from mypy import api" RESULT_VARIABLE error OUTPUT_QUIET ERROR_QUIET)
if(error OR CMAKE_CROSSCOMPILING)
    message(WARNING "Mypy not available or cross compiling - stubs won't be generated or checked")
else()
    get_target_property(bindings_directory ${TARGET_NAME} LIBRARY_OUTPUT_DIRECTORY)
    if(NOT bindings_directory)
        set(bindings_directory ${CMAKE_CURRENT_BINARY_DIR})
    endif()

    message(STATUS "Mypy available, creating and checking stubs. Running with generate_stubs.py ${TARGET_NAME} ${bindings_directory}")
    if (NOT EXISTS "${CMAKE_CURRENT_LIST_DIR}/generate_stubs.py")
        message(FATAL_ERROR "Cannot add custom build command, ${CMAKE_CURRENT_LIST_DIR}/generate_stubs.py not found")
    endif ()
    add_custom_command(TARGET ${TARGET_NAME} POST_BUILD COMMAND
        ${CMAKE_COMMAND} -E env
        # Python path (to find compiled module)
        "PYTHONPATH=$<TARGET_FILE_DIR:${TARGET_NAME}>${SYS_PATH_SEPARATOR}$ENV{PYTHONPATH}"
        ${PYTHON_EXECUTABLE} "${CMAKE_CURRENT_LIST_DIR}/generate_stubs.py" "${TARGET_NAME}" "$<TARGET_FILE_DIR:${TARGET_NAME}>" "${PIP_TEMP_LIB_FOLDER}"
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    )
endif()

# Docstring options
if(DEPTHAI_PYTHON_DOCSTRINGS_INPUT AND DEPTHAI_PYTHON_DOCSTRINGS_OUTPUT)
    message(FATAL_ERROR "DEPTHAI_PYTHON_DOCSTRINGS_INPUT and DEPTHAI_PYTHON_DOCSTRINGS_OUTPUT are mutually exclusive")
endif()

if(DEPTHAI_PYTHON_DOCSTRINGS_OUTPUT)
    # If output is specified set both input and output to same the path
    set(docstring_input_path ${DEPTHAI_PYTHON_DOCSTRINGS_OUTPUT})
    set(docstring_output_path ${DEPTHAI_PYTHON_DOCSTRINGS_OUTPUT})
else()
    # If input docstrings explicitly specified, use those and disable building
    if(DEPTHAI_PYTHON_DOCSTRINGS_INPUT)
        set(docstring_input_path ${DEPTHAI_PYTHON_DOCSTRINGS_INPUT})
        message(STATUS "Disabled building of docstrings - using docstrings specified by DEPTHAI_PYTHON_DOCSTRINGS_INPUT (${DEPTHAI_PYTHON_DOCSTRINGS_INPUT})")
        set(DEPTHAI_PYTHON_BUILD_DOCSTRINGS OFF CACHE BOOL "Generate docstrings from header files if module 'pybind11_mkdoc' available" FORCE)
    else()
        # Otherwise set default location as input
        set(docstring_input_path ${DEFAULT_DOCSTRINGS_OUTPUT})
    endif()

    # Set default output location
    set(docstring_output_path ${DEFAULT_DOCSTRINGS_OUTPUT})
endif()

if(DEPTHAI_PYTHON_BUILD_DOCSTRINGS)
    option(DEPTHAI_PYTHON_FORCE_DOCSTRINGS "Force that docstrings are generated, module 'pybind11_mkdoc' required" OFF)
endif()

# Configure include placeholder with INPUT path
configure_file(cmake/docstring.hpp.in ${DOCSTRINGS_INCLUDE_PLACEHOLDER_PATH})
# Add target to generate docstrings
if (DEPTHAI_PYTHON_BUILD_DOCSTRINGS)
    include(pybind11-mkdoc)
    set(DEPTHAI_MKDOC_TARGETS depthai::core)
    if(DEPTHAI_BASALT_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        list(APPEND DEPTHAI_MKDOC_TARGETS depthai::basalt)
    endif()
    if(DEPTHAI_OKVIS_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        list(APPEND DEPTHAI_MKDOC_TARGETS depthai::okvis)
    endif()
    if(DEPTHAI_RTABMAP_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
        list(APPEND DEPTHAI_MKDOC_TARGETS depthai::rtabmap)
    endif()
    # Set up docstrings for combined targets
    target_pybind11_mkdoc_setup_combined(${docstring_output_path} ${DEPTHAI_PYTHON_FORCE_DOCSTRINGS} ${DEPTHAI_MKDOC_TARGETS})

    if(TARGET pybind11_mkdoc)
        # Add dependency to mkdoc target (makes sure that mkdoc is executed, and docstrings available)
        add_dependencies(${TARGET_NAME} pybind11_mkdoc)
    else()
        # Generate default docstrings to OUTPUT path
        configure_file(cmake/default_docstring.hpp.in ${docstring_output_path} COPYONLY)
    endif()
else()
    # Generate default docstrings to OUTPUT path
    configure_file(cmake/default_docstring.hpp.in ${docstring_output_path} COPYONLY)
endif()

# Add include directory
target_include_directories(${TARGET_NAME} PRIVATE src ${DOCSTRINGS_INCLUDE_PLACEHOLDER_DIR} "${CMAKE_CURRENT_LIST_DIR}/../../src")
if(DEPTHAI_OPENCV_SUPPORT)
    target_include_directories(${TARGET_NAME} PRIVATE external/pybind11_opencv_numpy)
endif()

set(DEPTHAI_LINK_TARGET depthai::core)
if(DEPTHAI_OPENCV_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
    list(APPEND DEPTHAI_LINK_TARGET depthai::opencv)
endif()

if(DEPTHAI_BASALT_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
    list(APPEND DEPTHAI_LINK_TARGET depthai::basalt)
endif()
if(DEPTHAI_OKVIS_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
    list(APPEND DEPTHAI_LINK_TARGET depthai::okvis)
endif()
if(DEPTHAI_RTABMAP_SUPPORT AND DEPTHAI_PCL_SUPPORT AND NOT DEPTHAI_MERGED_TARGET)
    list(APPEND DEPTHAI_LINK_TARGET depthai::rtabmap)
endif()

target_link_libraries(${TARGET_NAME}
    PUBLIC
        # pybind11
        pybind11::pybind11
        ${DEPTHAI_LINK_TARGET}
        hedley
        pybind11_json
        xtensor-python
        spdlog::spdlog
)

# Add embedded module option, otherwise link to pybind11 as usual
if(DEPTHAI_PYTHON_EMBEDDED_MODULE)
    target_compile_definitions(${TARGET_NAME} PRIVATE DEPTHAI_PYTHON_EMBEDDED_MODULE)
endif()

if(DEPTHAI_ENABLE_REMOTE_CONNECTION)
    target_compile_definitions(${TARGET_NAME} PRIVATE DEPTHAI_ENABLE_REMOTE_CONNECTION)
endif()
if(DEPTHAI_ENABLE_EVENTS_MANAGER)
    target_compile_definitions(${TARGET_NAME} PRIVATE DEPTHAI_ENABLE_EVENTS_MANAGER)
endif()

# Add the clang-format target
if(COMMAND target_clangformat_setup)
    set(header_dirs "${CMAKE_CURRENT_LIST_DIR}/src")
    target_clangformat_setup(${TARGET_NAME} "${header_dirs}")
endif()

# Find Git
find_package(Git)

# Add build information (commit, date)
set(BUILD_COMMIT "dev")
if(GIT_FOUND)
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

# Add local commit hash (or 'dev' if unable to retrieve) if not build by CI
if(NOT DEFINED ENV{CI} AND NOT DEPTHAI_PYTHON_COMMIT_HASH)
    set(DEPTHAI_PYTHON_COMMIT_HASH ${BUILD_COMMIT})
endif()

# Get version to use
set(version_command "import find_version as v; print(v.get_package_version())")
if(DEPTHAI_PYTHON_COMMIT_HASH)
    set(version_command "import find_version as v; print(v.get_package_dev_version('${DEPTHAI_PYTHON_COMMIT_HASH}'))")
endif()
execute_process(COMMAND ${PYTHON_EXECUTABLE} "-c" "${version_command}"
    OUTPUT_VARIABLE DEPTHAI_PYTHON_VERSION
    OUTPUT_STRIP_TRAILING_WHITESPACE
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
)


string(TIMESTAMP BUILD_DATETIME "%Y-%m-%d %H:%M:%S +0000" UTC)
# Keep the BUILD_DATETIME of the last configure while the version and the commit are the same. A new time at each
# configure would compile py_bindings.cpp again and then link the module again, also when no source changed.
set(_python_build_info "${DEPTHAI_PYTHON_VERSION} ${BUILD_COMMIT} ${BUILD_COMMIT_DATETIME}")
if(DEPTHAI_PYTHON_BUILD_DATETIME AND "${DEPTHAI_PYTHON_BUILD_INFO}" STREQUAL "${_python_build_info}")
    set(BUILD_DATETIME "${DEPTHAI_PYTHON_BUILD_DATETIME}")
else()
    set(DEPTHAI_PYTHON_BUILD_DATETIME "${BUILD_DATETIME}" CACHE INTERNAL "Build time that the Python module reports")
    set(DEPTHAI_PYTHON_BUILD_INFO "${_python_build_info}" CACHE INTERNAL "Version and commit of DEPTHAI_PYTHON_BUILD_DATETIME")
endif()
# Only py_bindings.cpp uses these values. As target definitions, a new BUILD_DATETIME at each configure
# would compile all binding sources again.
set_property(SOURCE src/py_bindings.cpp APPEND PROPERTY COMPILE_DEFINITIONS
    "DEPTHAI_PYTHON_VERSION=\"${DEPTHAI_PYTHON_VERSION}\""
    "DEPTHAI_PYTHON_COMMIT_HASH=\"${BUILD_COMMIT}\""
    "DEPTHAI_PYTHON_COMMIT_DATETIME=\"${BUILD_COMMIT_DATETIME}\""
    "DEPTHAI_PYTHON_BUILD_DATETIME=\"${BUILD_DATETIME}\""
)
set_source_files_properties(src/py_bindings.cpp PROPERTIES SKIP_UNITY_BUILD_INCLUSION ON)

# Sanitizer runtime preload settings for loading the sanitized shared library from Python
set(ASAN_ENVIRONMENT_VARS "")
if(SANITIZE_ADDRESS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        if(APPLE)
            execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libclang_rt.asan_osx_dynamic.dylib OUTPUT_VARIABLE LIBASAN_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
        else()
            execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libclang_rt.asan-${CMAKE_HOST_SYSTEM_PROCESSOR}.so OUTPUT_VARIABLE LIBASAN_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
        endif()
    elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libasan.so OUTPUT_VARIABLE LIBASAN_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
        execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libstdc++.so OUTPUT_VARIABLE LIBSTDCXX_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
    endif()
    if(APPLE AND LIBASAN_PATH AND EXISTS "${LIBASAN_PATH}")
        list(APPEND ASAN_ENVIRONMENT_VARS "DYLD_INSERT_LIBRARIES=${LIBASAN_PATH}" "ASAN_OPTIONS=leak_check_at_exit=0")
    elseif(UNIX AND LIBASAN_PATH AND EXISTS "${LIBASAN_PATH}")
        if(LIBSTDCXX_PATH AND EXISTS "${LIBSTDCXX_PATH}")
            list(APPEND ASAN_ENVIRONMENT_VARS "LD_PRELOAD=${LIBASAN_PATH}:${LIBSTDCXX_PATH}" "ASAN_OPTIONS=leak_check_at_exit=0")
        else()
            list(APPEND ASAN_ENVIRONMENT_VARS "LD_PRELOAD=${LIBASAN_PATH}" "ASAN_OPTIONS=leak_check_at_exit=0")
        endif()
    endif()
elseif(SANITIZE_THREAD)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        if(APPLE)
            execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libclang_rt.tsan_osx_dynamic.dylib OUTPUT_VARIABLE LIBTSAN_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
        else()
            execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libclang_rt.tsan-${CMAKE_HOST_SYSTEM_PROCESSOR}.so OUTPUT_VARIABLE LIBTSAN_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
        endif()
    elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libtsan.so OUTPUT_VARIABLE LIBTSAN_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
        execute_process(COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=libstdc++.so OUTPUT_VARIABLE LIBSTDCXX_PATH OUTPUT_STRIP_TRAILING_WHITESPACE)
    endif()
    if(APPLE AND LIBTSAN_PATH AND EXISTS "${LIBTSAN_PATH}")
        list(APPEND ASAN_ENVIRONMENT_VARS "DYLD_INSERT_LIBRARIES=${LIBTSAN_PATH}")
    elseif(UNIX AND LIBTSAN_PATH AND EXISTS "${LIBTSAN_PATH}")
        if(LIBSTDCXX_PATH AND EXISTS "${LIBSTDCXX_PATH}")
            list(APPEND ASAN_ENVIRONMENT_VARS "LD_PRELOAD=${LIBTSAN_PATH}:${LIBSTDCXX_PATH}")
        else()
            list(APPEND ASAN_ENVIRONMENT_VARS "LD_PRELOAD=${LIBTSAN_PATH}")
        endif()
    endif()
endif()
# UBSan reports have no stack trace by default
if(SANITIZE_UNDEFINED)
    list(APPEND ASAN_ENVIRONMENT_VARS "UBSAN_OPTIONS=print_stacktrace=1")
endif()
if(ASAN_ENVIRONMENT_VARS)
    message(STATUS "Sanitizer environment variables: ${ASAN_ENVIRONMENT_VARS}")
endif()

########################
# Testing
########################
if(DEPTHAI_PYTHON_ENABLE_TESTS OR DEPTHAI_PYTHON_ENABLE_EXAMPLES)
    include(CTest)
    enable_testing()
endif()

########################
# Tests
########################
if (DEPTHAI_PYTHON_ENABLE_TESTS)
    add_subdirectory(tests)
endif()

########################
# Examples (can also act as tests)
########################
if (DEPTHAI_PYTHON_ENABLE_EXAMPLES)
    add_subdirectory(../../examples/python ${CMAKE_BINARY_DIR}/examples/python)
endif()
