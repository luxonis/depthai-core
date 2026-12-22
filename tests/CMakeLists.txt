# Add CMake testing infrastructure
include(CTest)
enable_testing()

# Add Catch2 for writing tests
find_package(Catch2 CONFIG REQUIRED)

# Add Trompeloeil mocking framework
include(FetchContent)
FetchContent_Declare(
    trompeloeil
    GIT_REPOSITORY https://github.com/rollbear/trompeloeil.git
    GIT_TAG        v44  # You can update this to the latest version
)
FetchContent_MakeAvailable(trompeloeil)

# Print details of the Catch2 package
message(STATUS "Catch2_FOUND: ${Catch2_FOUND}")
message(STATUS "Catch2_VERSION: ${Catch2_VERSION}")
message(STATUS "Catch2_INCLUDE_DIRS: ${Catch2_INCLUDE_DIRS}")
message(STATUS "Catch2_LIBRARIES: ${Catch2_LIBRARIES}")

if(DEPTHAI_FETCH_ARTIFACTS)
    # Mobilenet network
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/mobilenet-ssd_openvino_2021.2_8shave.blob"
        SHA1 "3329bb8f3a9c881ef9756d232055f9d6f38aa07b"
        FILE "mobilenet-ssd_openvino_2021.2_8shave.blob"
        LOCATION mobilenet_blob
    )

    # OpenVINO 2020.3 blob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/text-image-super-resolution-0001_2020.3_4shave.blob"
        SHA1 "f0134c9b843fe414f6d98b17a70f069d1ab0f3d8"
        FILE "text-image-super-resolution-0001_2020.3_4shave.blob"
        LOCATION openvino_2020_3_blob
    )
    # OpenVINO 2020.4 blob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/text-image-super-resolution-0001_2020.4_4shave.blob"
        SHA1 "25dcf0b146da8c85c9c4cba00ad5fdd4ed02a1b6"
        FILE "text-image-super-resolution-0001_2020.4_4shave.blob"
        LOCATION openvino_2020_4_blob
    )

    # OpenVINO 2021.1 blob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/text-image-super-resolution-0001_2021.1_4shave.blob"
        SHA1 "39c4f47f2a75627b7561e97dd7cdfcd0b1925a1e"
        FILE "text-image-super-resolution-0001_2021.1_4shave.blob"
        LOCATION openvino_2021_1_blob
    )
    # OpenVINO 2021.2 blob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/text-image-super-resolution-0001_2021.2_4shave.blob"
        SHA1 "a204467f86aa4ad63d31782ada271bea6f57f789"
        FILE "text-image-super-resolution-0001_2021.2_4shave.blob"
        LOCATION openvino_2021_2_blob
    )
    # OpenVINO 2021.3 blob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/text-image-super-resolution-0001_2021.3_4shave.blob"
        SHA1 "af19470feb59317e74d045bc31d93ca129c46674"
        FILE "text-image-super-resolution-0001_2021.3_4shave.blob"
        LOCATION openvino_2021_3_blob
    )
    # OpenVINO 2021.4.2 blob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/text-image-super-resolution-0001_2021.4.2_4shave.blob"
        SHA1 "164b6b2ae48d38bc4f07cc8296b8bcb7644a1578"
        FILE "text-image-super-resolution-0001_2021.4.2_4shave.blob"
        LOCATION openvino_2021_4_2_blob
    )
    # OpenVINO 2022.1.0 blob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/text-image-super-resolution-0001_2022.1.0_4shave.blob"
        SHA1 "98e94b865b9c48a92eaebd1ddc883712dfe7cfcb"
        FILE "text-image-super-resolution-0001_2022.1.0_4shave.blob"
        LOCATION openvino_2022_1_blob
    )
    # YoloV4 resource
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/yolo-v4-tiny-tf_openvino_2021.4_4shave.blob"
        SHA1 "7da2f96f7300e3828940557e6a86ac6f243eef7e"
        FILE "yolo-v4-tiny-tf_openvino_2021.4_4shave.blob"
        LOCATION tiny_yolo_v4_2021-4_4shave_blob
    )

    # Superblob
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/person-reidentification-retail-0277_openvino_2022.1_8shave.superblob"
        SHA1 "6f14e3a5388946d6de849ff4f6432702601b1003"
        FILE "person-reidentification-retail-0277_openvino_2022.1_8shave.superblob"
        LOCATION superblob_path
    )

    # NNarchives of different types
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/nnarchive/yolo_blob_nnarchive.tar.xz"
        SHA1 "6b9697e5aaf1560efbdea7f8d7487bae51def619"
        FILE "yolo_blob_nnarchive.tar.xz"
        LOCATION yolo_blob_nnarchive_path
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/nnarchive/yolo_superblob_nnarchive.tar.xz"
        SHA1 "2356fd7e5a203446211a891a74f0b23e0912eaf6"
        FILE "yolo_superblob_nnarchive.tar.xz"
        LOCATION yolo_superblob_nnarchive_path
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/nnarchive/yolo_onnx_nnarchive.tar.xz"
        SHA1 "7abb6a8c05c5f66897cd2c5c6b4f0170620dff8b"
        FILE "yolo_onnx_nnarchive.tar.xz"
        LOCATION yolo_onnx_nnarchive_path
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/images/lenna.png"
        SHA1 "3ee0d360dc12003c0d43e3579295b52b64906e85"
        FILE "lenna.png"
        LOCATION lenna_png
    )
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/recording.tar"
        SHA1 "b1e31a26c83dc1e315132c9226097da4b1a5cbb7"
        FILE "recording.tar"
        LOCATION recording_path
    )
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/construction_vest.mp4"
        SHA1 "271d8d0b702e683ce02957db7c100843de5ceaec"
        FILE "construction_vest.mp4"
        LOCATION construction_vest
    )
    private_data(
        URL "https://artifacts.luxonis.com/artifactory//luxonis-depthai-data-local/misc/dynamic_calibration_test_data.tar"
        SHA1 "520d97199757f6fa0497c4037dcca5a43c7be3de"
        FILE "dynamic_calibration_test_data.tar"
        LOCATION dynamic_calibration_test_data
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov6-nano_r2-coco-512x288_a26d1ee-detections.json"
        SHA1 "954ae635625e14cb5e73fd20f3c01eec31d0f97c"
        FILE "yolov6-nano_r2-coco-512x288_a26d1ee-detections.json"
        LOCATION yolo_v6_r2_coco_512x288_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov6-nano_r2-coco-512x384_fb1429e-detections.json"
        SHA1 "af6cea1f293622fcc2c9cb8d78fadb510a2270c9"
        FILE "yolov6-nano_r2-coco-512x384_fb1429e-detections.json"
        LOCATION yolo_v6_r2_coco_512x384_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov8-instance-segmentation-nano_coco-512x288_6c0402a-detections.json"
        SHA1 "bb29fb9a6bc041f7e90769df4cde3a6ca890e521"
        FILE "yolov8-instance-segmentation-nano_coco-512x288_6c0402a-detections.json"
        LOCATION yolo_v8_instance_segmentation_nano_coco_512x288_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov8-large-pose-estimation_coco-640x352_1868e39-detections.json"
        SHA1 "397fd5e1b80f47050cb827af92b5b13fb4f35bc6"
        FILE "yolov8-large-pose-estimation_coco-640x352_1868e39-detections.json"
        LOCATION yolo_v8_large_pose_estimation_coco_640x352_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov8-instance-segmentation-large_coco-640x352_701031f-detections.json"
        SHA1 "21ee42c2f560d7f977f1895387f6e6834c7dd2b5"
        FILE "yolov8-instance-segmentation-large_coco-640x352_701031f-detections.json"
        LOCATION yolo_v8_instance_segmentation_large_coco_640x352_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov10-nano_coco-512x288_007b5fe-detections.json"
        SHA1 "3530b6c02a2cb8f18220de2dcb78c1e4d5fd4733"
        FILE "yolov10-nano_coco-512x288_007b5fe-detections.json"
        LOCATION yolo_v10_nano_coco_512x288_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/ppe-detection_640x640_419a4e5-detections.json"
        SHA1 "aff07108511958fcfa281bc8ce25dd0647d63ab5"
        FILE "ppe-detection_640x640_419a4e5-detections.json"
        LOCATION ppe_detection_640x640_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolo-p_bdd100k-320x320_7019bb8-detections.json"
        SHA1 "ec6b99aeb87a22ab98cb0b042a83ed7d4ae7756b"
        FILE "yolo-p_bdd100k-320x320_7019bb8-detections.json"
        LOCATION yolo_p_bdd100k_320x320_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/fire-detection_512x288_4a8263c-detections.json"
        SHA1 "a0fbdd1b8a92a041f7b8e79ce60fd7aa8fa2c36a"
        FILE "fire-detection_512x288_4a8263c-detections.json"
        LOCATION fire_detection_512x288_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/videos/pedestrians_walking_4k_25fps.mp4"
        SHA1 "9e4708d5579aa6b8e82f49d6999302eec6a5076b"
        FILE "pedestrians_walking_4k_25fps.mp4"
        LOCATION people_walking_video
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/videos/fire_hd_1920_1080_24fps.mp4"
        SHA1 "98bfa29dd30c10b58118e3e0a2d32e3f8c18b12c"
        FILE "fire_hd_1920_1080_24fps.mp4"
        LOCATION fire_video
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/images/kitchen1.png"
        SHA1 "e566d4d0dce0b30a3e4cdc3b693e1c6385867822"
        FILE "kitchen1.png"
        LOCATION kitchen_image
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov8-instance-segmentation-large_coco-640x352_701031f-segmentation_mask.png"
        SHA1 "f837f89294ba8ab4ae2d30b75d1e2b141a930f8c"
        FILE "yolov8-instance-segmentation-large_coco-640x352_701031f-segmentation_mask.png"
        LOCATION yolo_v8_instance_segmentation_large_coco_640x352_kitchen_segmentation_gt
    )

    private_data(
        URL "https://artifacts.luxonis.com/api/v1/repositories/luxonis-depthai-data-local/download/misc/parser_testing/images/detection_parser/yolov8-instance-segmentation-large_coco-640x352_701031f/nnData.bin"
        SHA1 "298b0b69a22cc1fbd89ec95e9de5f2865a6c3f77"
        FILE "yolov8-instance-segmentation-large_coco-640x352_701031f-segmentation_nn_data.bin"
        LOCATION yolo_v8_instance_segmentation_large_coco_640x352_kitchen_segmentation_nn_data
    )

    private_data(
        URL "https://artifacts.luxonis.com/api/v1/repositories/luxonis-depthai-data-local/download/misc/parser_testing/images/detection_parser/yolov8-instance-segmentation-large_coco-640x352_701031f/metadata.bin"
        SHA1 "ebb04c34eaae80e5009c8fb2f4b78d09d64314d5"
        FILE "yolov8-instance-segmentation-large_coco-640x352_701031f-segmentation_nn_metadata.bin"
        LOCATION yolo_v8_instance_segmentation_large_coco_640x352_kitchen_segmentation_nn_metadata
    )
    private_data(
        URL "https://artifacts.luxonis.com/api/v1/repositories/luxonis-depthai-data-local/download/yolo_v8_seg_640x352_kitchen.dai"
        SHA1 "40b3973f3a6c87d256211a05f8c23abd1d11982a"
        FILE "yolo_v8_seg_640x352_kitchen.dai"
        LOCATION yolo_v8_seg_640x352_kitchen_dai
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/parser_testing/ground_truth_files/detection_parser/yolov8-instance-segmentation-large_coco-640x352_701031f-segmentation_mask_v2.png"
        SHA1 "cf947acf1c210efba34c363fe6d8fd8d02293601"
        FILE "yolov8-instance-segmentation-large_coco-640x352_701031f-segmentation_mask_v2.png"
        LOCATION yolo_v8_instance_segmentation_large_coco_640x352_kitchen_segmentation_gt_v2
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/test_recording.tar"
        SHA1 "5f93fba780c07ab858c8d5bef3a591078e021ff5"
        FILE "test_recording.tar"
        LOCATION test_recording
    )

        private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/neural_depth_recording.tar"
        SHA1 "fa2248c56fc16f3ced3d4a4d39b3ce32a889a494"
        FILE "neural_depth_recording.tar"
        LOCATION neural_depth_recording
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/holistic_recording_transformations.tar"
        SHA1 "be6ef1f24a26d8e604283a6dac59ede035425feb"
        FILE "holistic_recording_transformations.tar"
        LOCATION holistic_recording
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/test_calib.json"
        SHA1 "d745e1cdf18dda1ef00311250676407df207df4c"
        FILE "test_calib.json"
        LOCATION test_calib
        )
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/misc/img_transformations_test_data.tar.xz"
        SHA1 "3b48c23684ef22a6a0cebd16594afa69ceaed2d5"
        FILE "img_transformations_test_data.tar.xz"
        LOCATION img_transformations_test_data
    )

        private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/depthai-beta-parser-test-data.tar.xz"
        SHA1 "a49bd64e4d2066f2a3d70b93e5b5d1c48ac9ceef"
        FILE "depthai-beta-parser-test-data.tar.xz"
        LOCATION beta_parser_test_nndata
    )
endif()

set(test_env
    # Misc
    "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1"
    # vcpkg dependencies are built without ASan: protobuf containers then give false container-overflow
    # reports (inline code from instrumented objects annotates memory that libprotobuf.a then writes)
    # TODO: remove when the vcpkg dependencies are built with ASan
    "ASAN_OPTIONS=detect_container_overflow=0"
    # DepthAI
    "DEPTHAI_SEARCH_TIMEOUT=30000"
    "DEPTHAI_RECONNECT_TIMEOUT=0"
)

if(DEPTHAI_TESTS_ENABLE_REPLAY)
    if(DEPTHAI_FETCH_ARTIFACTS)
        list(APPEND test_env "DEPTHAI_REPLAY=${holistic_recording}")
    else()
        message(WARNING "DEPTHAI_TESTS_ENABLE_REPLAY is enabled, but DEPTHAI_FETCH_ARTIFACTS is OFF. DEPTHAI_REPLAY will not be set.")
    endif()
endif()

include(CMakeParseArguments)

include_directories(${CMAKE_SOURCE_DIR}/src)

# Almost every test is one source file that includes catch2 and depthai.hpp. All tests reuse one
# precompiled header, so these headers are parsed once and not once per test.
option(DEPTHAI_TESTS_PCH "Share one precompiled header between the tests" ON)
if(DEPTHAI_TESTS_PCH)
    set(DEPTHAI_TESTS_PCH_TARGET depthai_tests_pch)
    file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/${DEPTHAI_TESTS_PCH_TARGET}.cpp" CONTENT "")
    # An executable (main comes from Catch2WithMain), so that its PIE flags match the tests that reuse its header.
    add_executable(${DEPTHAI_TESTS_PCH_TARGET} "${CMAKE_CURRENT_BINARY_DIR}/${DEPTHAI_TESTS_PCH_TARGET}.cpp")
    add_default_flags(${DEPTHAI_TESTS_PCH_TARGET} LEAN)
    set(_pch_depthai_target depthai::core)
    if(NOT DEPTHAI_MERGED_TARGET AND TARGET depthai::opencv)
        set(_pch_depthai_target depthai::opencv)
    endif()
    target_link_libraries(${DEPTHAI_TESTS_PCH_TARGET} PRIVATE ${_pch_depthai_target} ${OpenCV_LIBS} Catch2::Catch2WithMain Threads::Threads spdlog::spdlog trompeloeil)
    target_precompile_headers(${DEPTHAI_TESTS_PCH_TARGET} PRIVATE
        <catch2/catch_all.hpp>
        <depthai/depthai.hpp>
        <algorithm>
        <chrono>
        <memory>
        <optional>
        <string>
        <thread>
        <vector>
    )
    if(COMMAND add_sanitizers)
        add_sanitizers(${DEPTHAI_TESTS_PCH_TARGET})
    endif()
endif()

# Function for adding new tests
function(dai_add_test test_name test_src)
    # Parse arguments
    cmake_parse_arguments(DAT "CONFORMING" "CXX_STANDARD" "" ${ARGN})

    # Create test executable
    add_executable(${test_name} ${test_src})
    add_default_flags(${test_name} LEAN)
    if(DEPTHAI_TESTS_PCH AND (NOT DAT_CXX_STANDARD OR DAT_CXX_STANDARD STREQUAL "17") AND NOT DAT_CONFORMING)
        target_precompile_headers(${test_name} REUSE_FROM ${DEPTHAI_TESTS_PCH_TARGET})
    endif()

    # Set compiler C++ standard if specified
    if(DAT_CXX_STANDARD)
        target_compile_features(${test_name} PRIVATE cxx_std_${DAT_CXX_STANDARD})
    endif()

    # Add conforming preprocessor flags for MSVC if requested
    if(MSVC AND DAT_CONFORMING)
        if(MSVC_VERSION LESS 1925)
            target_compile_options(${test_name} PRIVATE "/experimental:preprocessor")
        else()
            target_compile_options(${test_name} PRIVATE "/Zc:preprocessor")
        endif()
    endif()

    # Add to clang-format target
    if(COMMAND target_clangformat_setup)
        target_clangformat_setup(${test_name} "")
    endif()

    # Link to core and Catch2 testing framework
    set(DEPTHAI_TARGET depthai::core)
    if(NOT DEPTHAI_MERGED_TARGET AND TARGET depthai::opencv)
        set(DEPTHAI_TARGET depthai::opencv)
    endif()
    target_link_libraries(${test_name} PRIVATE ${DEPTHAI_TARGET} ${OpenCV_LIBS} Catch2::Catch2WithMain Threads::Threads spdlog::spdlog trompeloeil)

    # Add sanitizers for tests as well
    if(COMMAND add_sanitizers)
        add_sanitizers(${test_name})
    endif()

    # Add test
    add_test(NAME ${test_name} COMMAND ${test_name})
    set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "${test_env}")


    # Copy over required DLLs (Windows)
    if(WIN32)
        # Copy DLLs to target directory - Windows only
        # TARGET_RUNTIME_DLLS generator expression available since CMake 3.21
        if(CMAKE_VERSION VERSION_LESS "3.21")
            file(GLOB depthai_dll_libraries "${HUNTER_INSTALL_PREFIX}/bin/*.dll")
        else()
            set(depthai_dll_libraries "$<TARGET_RUNTIME_DLLS:${test_name}>")
        endif()
        add_custom_command(TARGET ${test_name} POST_BUILD COMMAND
            "$<$<BOOL:${depthai_dll_libraries}>:${CMAKE_COMMAND};-E;copy_if_different;${depthai_dll_libraries};$<TARGET_FILE_DIR:${test_name}>>"
            COMMAND_EXPAND_LISTS
            VERBATIM
        )
    endif()
endfunction()

# Function for setting test labels, including label shortcuts
function(dai_set_test_labels test_name)
    set(expanded_labels "")
    set(test_env_overrides "")
    foreach(label IN LISTS ARGN)
        if(label STREQUAL "rvc2_all")
            list(APPEND expanded_labels "rvc2" "poe" "usb")
        elseif(label STREQUAL "replay")
            list(APPEND expanded_labels ${label})
            if(NOT DEPTHAI_TESTS_ENABLE_REPLAY)
                if(DEPTHAI_FETCH_ARTIFACTS)
                    list(APPEND test_env_overrides "DEPTHAI_REPLAY=${holistic_recording}")
                else()
                    message(WARNING "Test '${test_name}' requires replay, but DEPTHAI_FETCH_ARTIFACTS is OFF. DEPTHAI_REPLAY will not be set.")
                endif()
            endif()
        elseif(label STREQUAL "noreplayci")
            # Exclude these tests from the replay-enabled CI job.
            list(APPEND expanded_labels ${label})
        elseif(label STREQUAL "nousb")
            list(APPEND expanded_labels ${label})
        else()
            list(APPEND expanded_labels ${label})
        endif()
    endforeach()
    set_tests_properties(${test_name} PROPERTIES LABELS "${expanded_labels}")
    if("ci_nightly" IN_LIST expanded_labels)
        set_tests_properties(${test_name} PROPERTIES TIMEOUT 3000)
    endif()
    if(test_env_overrides)
        set_property(TEST ${test_name} APPEND PROPERTY ENVIRONMENT "${test_env_overrides}")
    endif()
endfunction()

# Function for registering the hidden Catch2 cases of an existing test executable that carry a tag,
# so they run as their own test with their own labels
function(dai_add_tagged_test test_name target tag)
    add_test(NAME ${test_name} COMMAND ${target} "[${tag}]")
    set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "${test_env}")
endfunction()

# Function for adding compile definitions to tests
function(dai_test_compile_definitions)
    if(TARGET ${ARGV0})
        target_compile_definitions(${ARGV})
        if(TARGET ${ARGV0}_conforming)
            set(ARGV0 ${ARGV0}_conforming)
            list(REMOVE_AT ARGV 0)
            list(INSERT ARGV 0 ${ARGV0})
            target_compile_definitions(${ARGV})
        endif()
    endif()
endfunction()

### Helper script to wrap the tests with a timeout ############################

add_executable(test_wrapper src/helpers/test_wrapper.cpp)
target_include_directories(test_wrapper PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_link_libraries(test_wrapper PRIVATE depthai::core Threads::Threads spdlog::spdlog)
target_compile_definitions(test_wrapper PRIVATE DEVICE_SEARCH_TIMEOUT_SECONDS=${DEPTHAI_TEST_DEVICE_SEARCH_TIMEOUT})

add_executable(telemetry_test_child src/ondevice_tests/telemetry_test_child.cpp)
add_default_flags(telemetry_test_child LEAN)
target_link_libraries(telemetry_test_child PRIVATE depthai::core Threads::Threads spdlog::spdlog)

add_executable(telemetry_multi_device_test_child src/ondevice_tests/telemetry_multi_device_test_child.cpp)
add_default_flags(telemetry_multi_device_test_child LEAN)
target_link_libraries(telemetry_multi_device_test_child PRIVATE depthai::core Threads::Threads spdlog::spdlog)

### On-host tests #############################################################

# Superblob test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(openvino_test src/onhost_tests/openvino/openvino_test.cpp)
    target_compile_definitions(openvino_test PRIVATE SUPERBLOB_PATH="${superblob_path}")
    dai_set_test_labels(openvino_test onhost ci)
endif()

# CalibrationHandler test
dai_add_test(calibration_handler_test src/onhost_tests/calibration_handler_test.cpp)
dai_set_test_labels(calibration_handler_test onhost ci)

dai_add_test(board_imu_rotation_test src/onhost_tests/board_imu_rotation_test.cpp)
target_compile_definitions(board_imu_rotation_test PRIVATE DEPTHAI_BOARDS_PATH="${PROJECT_SOURCE_DIR}/shared/depthai_boards/boards")
dai_set_test_labels(board_imu_rotation_test onhost ci)

# Board catalog stereo-pair compatibility test
dai_add_test(stereo_pair_board_compatibility_test src/onhost_tests/stereo_pair_board_compatibility_test.cpp)
target_compile_definitions(stereo_pair_board_compatibility_test PRIVATE DEPTHAI_BOARDS_PATH="${PROJECT_SOURCE_DIR}/shared/depthai_boards/boards")
dai_set_test_labels(stereo_pair_board_compatibility_test onhost ci)

# Calibration CBA merge test
dai_add_test(calibration_cba_merge_test src/onhost_tests/calibration_cba_merge_test.cpp)
dai_set_test_labels(calibration_cba_merge_test onhost)
set_property(TEST calibration_cba_merge_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_ALLOW_FACTORY_FLASHING=868632271")

# XLInkInHost test
dai_add_test(xlink_in_host_test src/onhost_tests/pipeline/node/internal/XLinkInHostTest.cpp)
dai_set_test_labels(xlink_in_host_test onhost ci)

# Multi-device pipeline API test (host only)
dai_add_test(multi_device_pipeline_test src/onhost_tests/pipeline/multi_device_pipeline_test.cpp)
dai_set_test_labels(multi_device_pipeline_test onhost)

# Public NNArchive head serialization (no downloaded model required)
dai_add_test(nn_archive_head_test src/onhost_tests/nn_archive/head_test.cpp)
dai_set_test_labels(nn_archive_head_test onhost ci)

# NNArchive test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(nn_archive_test src/onhost_tests/nn_archive/nn_archive_test.cpp)
    target_link_libraries(nn_archive_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
    target_include_directories(nn_archive_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
    target_compile_definitions(nn_archive_test PRIVATE
        BLOB_ARCHIVE_PATH="${yolo_blob_nnarchive_path}"
        SUPERBLOB_ARCHIVE_PATH="${yolo_superblob_nnarchive_path}"
        ONNX_ARCHIVE_PATH="${yolo_onnx_nnarchive_path}"
    )
    dai_set_test_labels(nn_archive_test onhost ci)
endif()

dai_add_test(device_platform_test src/onhost_tests/device_platform_test.cpp)
dai_set_test_labels(device_platform_test onhost ci)
if(UNIX)
    dai_add_test(device_gate_rvc2ng_test src/onhost_tests/device_gate_rvc2ng_test.cpp)
    target_link_libraries(device_gate_rvc2ng_test PRIVATE httplib::httplib)
    if(DEPTHAI_DEVICE_RVC2NG_FWP_PATH)
        target_compile_definitions(device_gate_rvc2ng_test PRIVATE
            DEPTHAI_TEST_RVC2NG_FWP_PATH="${DEPTHAI_DEVICE_RVC2NG_FWP_PATH}"
            DEPTHAI_TEST_RVC2NG_VERSION="${DEPTHAI_DEVICE_RVC2NG_VERSION}"
        )
    endif()
    dai_set_test_labels(device_gate_rvc2ng_test onhost ci)
    add_test(NAME device_gate_rvc2ng_unset_test COMMAND device_gate_rvc2ng_test "[unset-firmware]")
    dai_set_test_labels(device_gate_rvc2ng_unset_test onhost ci)
    add_test(NAME device_gate_rvc2ng_cached_test COMMAND device_gate_rvc2ng_test "[cached-firmware]")
    dai_set_test_labels(device_gate_rvc2ng_cached_test onhost ci)
    add_test(NAME device_gate_rvc2ng_session_request_test COMMAND device_gate_rvc2ng_test "[session-request]")
    dai_set_test_labels(device_gate_rvc2ng_session_request_test onhost ci)
    set_tests_properties(device_gate_rvc2ng_test device_gate_rvc2ng_unset_test device_gate_rvc2ng_cached_test device_gate_rvc2ng_session_request_test PROPERTIES RUN_SERIAL TRUE TIMEOUT 20 ENVIRONMENT "${test_env}")
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND NOT BUILD_SHARED_LIBS)
    dai_add_test(device_gate_usb_test src/onhost_tests/device_gate_usb_test.cpp)
    target_link_options(device_gate_usb_test PRIVATE "-Wl,--wrap=XLinkGateBegin" "-Wl,--wrap=XLinkGateEnd"
                                                   "-Wl,--wrap=XLinkGateTransactionRead" "-Wl,--wrap=XLinkGateTransactionWrite")
    dai_set_test_labels(device_gate_usb_test onhost ci)
    set_tests_properties(device_gate_usb_test PROPERTIES TIMEOUT 5)
endif()

dai_add_test(benchmark_host_test src/onhost_tests/benchmark_host_test.cpp)
dai_set_test_labels(benchmark_host_test onhost ci)
set_tests_properties(benchmark_host_test PROPERTIES TIMEOUT 5)

# Eeprom naming parsing tests
dai_add_test(naming_test src/onhost_tests/naming_test.cpp)
dai_set_test_labels(naming_test onhost ci)

# Image transformations test
dai_add_test(image_transformations_test src/onhost_tests/image_transformations_test.cpp)
if(DEPTHAI_ENABLE_PROTOBUF)
    # The protobuf round trip uses generated message types directly and includes
    # src/utility/ProtoSerialize.hpp, which resolves depthai headers relative to
    # include/depthai. Keep protobuf private to depthai::core, but link this
    # consumer to the generated messages.
    target_include_directories(image_transformations_test PRIVATE ${CMAKE_SOURCE_DIR}/include/depthai)
    target_link_libraries(image_transformations_test PRIVATE messages)
endif()
dai_set_test_labels(image_transformations_test onhost ci)
dai_add_test(img_transformation_rebase_test src/onhost_tests/img_transformation_rebase_test.cpp)
dai_set_test_labels(img_transformation_rebase_test onhost ci)

# Matrix operations tests
dai_add_test(matrix_ops_tests src/onhost_tests/matrix_ops_tests.cpp)
dai_set_test_labels(matrix_ops_tests onhost ci)

# Normalization tests
dai_add_test(normalization_test src/onhost_tests/normalization_test.cpp)
dai_set_test_labels(normalization_test onhost ci)

# Depth unit tests
dai_add_test(depth_unit_test src/onhost_tests/depth_unit_test.cpp)
dai_set_test_labels(depth_unit_test onhost ci)

# MessageQueue tests
dai_add_test(message_queue_test src/onhost_tests/message_queue_test.cpp)
dai_set_test_labels(message_queue_test onhost ci)

# StreamMessageParser tests
dai_add_test(stream_message_parser_test src/onhost_tests/stream_message_parser_test.cpp)
target_include_directories(stream_message_parser_test PRIVATE $<TARGET_PROPERTY:XLink,INCLUDE_DIRECTORIES>)
dai_set_test_labels(stream_message_parser_test onhost ci)

# Datatype hierarchy completeness
dai_add_test(datatype_enum_test src/onhost_tests/pipeline/datatype/datatype_enum_test.cpp)
dai_set_test_labels(datatype_enum_test onhost ci)

# Bootloader version tests
dai_add_test(bootloader_version_test src/onhost_tests/bootloader_version_test.cpp)
dai_set_test_labels(bootloader_version_test onhost ci)

# Bootloader configuration tests
dai_add_test(bootloader_config_test src/onhost_tests/bootloader_config_test.cpp)
dai_set_test_labels(bootloader_config_test onhost ci)

# Crash dump serialization test
dai_add_test(crash_dump_serialization_test src/onhost_tests/crash_dump_serialization_test.cpp)
dai_set_test_labels(crash_dump_serialization_test onhost ci)

# Environment test
dai_add_test(env_test src/onhost_tests/utility/env_test.cpp)
dai_set_test_labels(env_test onhost ci)

## Dummy filesystem lock process for `platform_test`
add_executable(fslock_dummy src/onhost_tests/utility/fslock_dummy.cpp)
add_default_flags(fslock_dummy LEAN)
target_link_libraries(fslock_dummy PRIVATE depthai::core)

# Platform tests
dai_add_test(platform_test src/onhost_tests/utility/platform_test.cpp)
dai_set_test_labels(platform_test onhost ci)
target_compile_definitions(platform_test PRIVATE FSLOCK_DUMMY_PATH="$<TARGET_FILE:fslock_dummy>")
add_dependencies(platform_test fslock_dummy)

# Startup notification filtering
if(DEPTHAI_ENABLE_CURL)
    dai_add_test(startup_notifications_test src/onhost_tests/utility/startup_notifications_test.cpp)
    target_link_libraries(startup_notifications_test PRIVATE httplib::httplib)
    target_compile_definitions(startup_notifications_test PRIVATE DEPTHAI_ENABLE_CURL)
    dai_set_test_labels(startup_notifications_test onhost ci)
endif()

# Telemetry fork safety test
dai_add_test(telemetry_fork_test src/onhost_tests/utility/telemetry_fork_test.cpp)
dai_set_test_labels(telemetry_fork_test onhost ci nowindows)

# Circular buffer test
dai_add_test(circular_buffer_test src/onhost_tests/utility/circular_buffer_test.cpp)
dai_set_test_labels(circular_buffer_test onhost ci)

# EventsManager test
if(DEPTHAI_ENABLE_EVENTS_MANAGER)
    dai_add_test(events_manager_test src/onhost_tests/utility/events_manager_test.cpp)
    dai_set_test_labels(events_manager_test onhost ci)
endif()

# Pipeline debugging tests
dai_add_test(pipeline_debugging_host_test src/onhost_tests/pipeline_debugging_host_test.cpp)
dai_set_test_labels(pipeline_debugging_host_test onhost ci)

# Datatype tests
dai_add_test(nndata_test src/onhost_tests/pipeline/datatype/nndata_test.cpp)
dai_set_test_labels(nndata_test onhost ci)

if(DEPTHAI_XTENSOR_SUPPORT)
    dai_add_test(nndata_strides_device_test src/ondevice_tests/nndata_strides_device_test.cpp)
    dai_set_test_labels(nndata_strides_device_test ondevice rvc2_all rvc4 ci)
endif()

#ImgDetections tests
dai_add_test(imgdetections_test src/onhost_tests/pipeline/datatype/imgdetections_test.cpp)
dai_set_test_labels(imgdetections_test onhost ci)

#ImgFrame tests
dai_add_test(imgframe_test src/onhost_tests/pipeline/datatype/imgframe_test.cpp)
dai_set_test_labels(imgframe_test onhost ci)

# PointCloudData / PointCloudConfig / PointCloudProperties datatype tests
dai_add_test(pointclouddata_test src/onhost_tests/pipeline/datatype/pointclouddata_test.cpp)
dai_set_test_labels(pointclouddata_test onhost ci)

# PointCloud node tests
dai_add_test(point_cloud_test src/onhost_tests/point_cloud_test.cpp)
dai_set_test_labels(point_cloud_test onhost ci)

# PointCloud node multi-stream (merged) tests
dai_add_test(point_cloud_multi_stream_test src/onhost_tests/pipeline/node/point_cloud_multi_stream_test.cpp)
dai_set_test_labels(point_cloud_multi_stream_test onhost ci)

# Model zoo settings tests (also valid without libcurl)
dai_add_test(model_zoo_settings_test src/onhost_tests/model_zoo_settings_test.cpp)
dai_set_test_labels(model_zoo_settings_test onhost ci)

# Model description tests
dai_add_test(model_slug_test src/onhost_tests/model_slug_test.cpp)
dai_set_test_labels(model_slug_test onhost ci)

# GPUStereo node tests
dai_add_test(gpu_stereo_node_test src/onhost_tests/pipeline/node/gpu_stereo_node_test.cpp)
dai_set_test_labels(gpu_stereo_node_test onhost ci)

# Stitching device-node configuration tests (must not require host OpenCV support)
dai_add_test(stitching_device_node_test src/onhost_tests/pipeline/node/stitching_device_node_test.cpp)
dai_set_test_labels(stitching_device_node_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_STITCHING AND DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(stitching_node_test src/onhost_tests/pipeline/node/stitching_node_test.cpp)
    target_compile_definitions(stitching_node_test PRIVATE KITCHEN_IMAGE_PATH="${kitchen_image}")
    dai_set_test_labels(stitching_node_test onhost ci)
endif()

if(DEPTHAI_HAVE_OPENCV_STITCHING)
    dai_add_test(planar_stitching_node_test src/onhost_tests/pipeline/node/planar_stitching_node_test.cpp)
    dai_set_test_labels(planar_stitching_node_test onhost ci)
endif()

# Remote connection tests
if(DEPTHAI_ENABLE_REMOTE_CONNECTION)
    dai_add_test(remote_connection_test src/onhost_tests/remote_connection_test.cpp)
    dai_set_test_labels(remote_connection_test onhost ci nowindows)
endif()
### On-device tests ###########################################################

# Sustained device load test (nightly only)
dai_add_test(stress_test src/ondevice_tests/stress_test.cpp)
dai_set_test_labels(stress_test ondevice rvc2_all rvc4 rvc4rgb ci_nightly noreplayci)
set_tests_properties(stress_test PROPERTIES TIMEOUT 600)

# Camera stream restart test
dai_add_test(camera_stream_restart_test src/ondevice_tests/camera_stream_restart_test.cpp)
dai_set_test_labels(camera_stream_restart_test ondevice rvc2_all rvc4 rvc4rgb ci noreplayci smoke)  # Replay ignores camera stop/start controls

# DepthAI logging test
dai_add_test(logging_test src/ondevice_tests/logging_test.cpp)
dai_set_test_labels(logging_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

# Telemetry redirect test
dai_add_test(telemetry_test src/ondevice_tests/telemetry_test.cpp)
target_include_directories(telemetry_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_link_libraries(telemetry_test PRIVATE httplib::httplib)
target_compile_definitions(telemetry_test PRIVATE DEPTHAI_TELEMETRY_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_test_child>")
add_dependencies(telemetry_test telemetry_test_child)
dai_set_test_labels(telemetry_test ondevice rvc2_all rvc4 rvc4rgb ci noreplayci smoke)  # A replayed camera starts no sensor, so no sensor-mode event

# Telemetry redirect test across multiple devices
dai_add_test(telemetry_multi_device_test src/ondevice_tests/telemetry_multi_device_test.cpp)
target_include_directories(telemetry_multi_device_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_link_libraries(telemetry_multi_device_test PRIVATE httplib::httplib)
target_compile_definitions(telemetry_multi_device_test PRIVATE
    DEPTHAI_TELEMETRY_MULTI_DEVICE_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_multi_device_test_child>")
add_dependencies(telemetry_multi_device_test telemetry_multi_device_test_child)
dai_set_test_labels(telemetry_multi_device_test ondevice rvc2_all rvc4 rvc4rgb)

# OpenVINO blob test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(openvino_blob_test src/ondevice_tests/openvino_blob_test.cpp)
    target_compile_definitions(openvino_blob_test PRIVATE
        OPENVINO_2020_3_BLOB_PATH="${openvino_2020_3_blob}"
        OPENVINO_2020_4_BLOB_PATH="${openvino_2020_4_blob}"
        OPENVINO_2021_1_BLOB_PATH="${openvino_2021_1_blob}"
        OPENVINO_2021_2_BLOB_PATH="${openvino_2021_2_blob}"
        OPENVINO_2021_3_BLOB_PATH="${openvino_2021_3_blob}"
        OPENVINO_2021_4_BLOB_PATH="${openvino_2021_4_2_blob}"
        OPENVINO_2022_1_BLOB_PATH="${openvino_2022_1_blob}"
    )
    dai_set_test_labels(openvino_blob_test ondevice rvc2_all ci)
endif()

# Vpp node tests
dai_add_test(vpp_test src/ondevice_tests/vpp_test.cpp)
dai_set_test_labels(vpp_test ondevice rvc4 ci smoke)

# GPUStereo node (device execution) test
dai_add_test(gpu_stereo_device_test src/ondevice_tests/gpu_stereo_node_test.cpp)
dai_set_test_labels(gpu_stereo_device_test ondevice rvc4 ci smoke)

# Dynamic calibration tests
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(dynamic_calibration_test src/ondevice_tests/dynamic_calibration_test.cpp)
    dai_set_test_labels(dynamic_calibration_test ondevice rvc2_all rvc4 ci)
    target_compile_definitions(
        dynamic_calibration_test
        PRIVATE RECORDING_PATH="${dynamic_calibration_test_data}"
                HOLISTIC_RECORDING_PATH="${holistic_recording}"
    )
endif()

dai_add_test(dynamic_calibration_onhost_test src/onhost_tests/dynamic_calibration_test.cpp)
dai_set_test_labels(dynamic_calibration_onhost_test onhost)

dai_add_test(flash_eeprom_fields_test src/ondevice_tests/flash_eeprom_fields_test.cpp)
dai_set_test_labels(flash_eeprom_fields_test ondevice rvc2_all rvc4)

# Neural network test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(neural_network_test src/ondevice_tests/neural_network_test.cpp)
    target_compile_definitions(neural_network_test PRIVATE BLOB_PATH="${mobilenet_blob}")
    dai_set_test_labels(neural_network_test ondevice rvc2_all ci)
endif()

dai_add_test(spatial_location_calculator_test src/ondevice_tests/pipeline/node/spatial_location_calculator_test.cpp)
dai_set_test_labels(spatial_location_calculator_test ondevice rvc2_all rvc4 ci smoke)

# Color camera test
dai_add_test(color_camera_node_test src/ondevice_tests/color_camera_node_test.cpp)
dai_set_test_labels(color_camera_node_test ondevice rvc2_all ci noreplayci)

# Pipeline test
dai_add_test(pipeline_test src/ondevice_tests/pipeline_test.cpp)
dai_set_test_labels(pipeline_test ondevice rvc2_all ci)

# Pipeline debugging tests
dai_add_test(pipeline_debugging_rvc4_test src/ondevice_tests/pipeline_debugging_rvc4_test.cpp)
dai_set_test_labels(pipeline_debugging_rvc4_test rvc4 ci smoke)
target_compile_definitions(pipeline_debugging_rvc4_test PRIVATE VIDEO_PATH="${construction_vest}")
dai_add_test(pipeline_debugging_rvc2_test src/ondevice_tests/pipeline_debugging_rvc2_test.cpp)
dai_set_test_labels(pipeline_debugging_rvc2_test rvc2 ci)
target_compile_definitions(pipeline_debugging_rvc2_test PRIVATE VIDEO_PATH="${construction_vest}")

# Device USB Speed and serialization macros test
dai_add_test(device_usbspeed_test src/ondevice_tests/device_usbspeed_test.cpp)
dai_set_test_labels(device_usbspeed_test ondevice rvc2 usb ci)

dai_add_test(device_usbspeed_test_17 src/ondevice_tests/device_usbspeed_test.cpp CXX_STANDARD 17)
dai_set_test_labels(device_usbspeed_test_17 ondevice rvc2 usb ci)

dai_add_test(device_usbspeed_test_20 src/ondevice_tests/device_usbspeed_test.cpp CXX_STANDARD 20)
dai_set_test_labels(device_usbspeed_test_20 ondevice rvc2 usb ci)

# Device Properties test
dai_add_test(device_properties_test src/ondevice_tests/device_properties_test.cpp)
dai_set_test_labels(device_properties_test ondevice rvc2_all rvc4 ci smoke)

# Filesystem test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(filesystem_test src/ondevice_tests/filesystem_test.cpp)
    target_compile_definitions(filesystem_test PRIVATE BLOB_PATH="${mobilenet_blob}")
    dai_set_test_labels(filesystem_test rvc2_all ci)

    dai_add_test(filesystem_test_17 src/ondevice_tests/filesystem_test.cpp CXX_STANDARD 17)
    target_compile_definitions(filesystem_test_17 PRIVATE BLOB_PATH="${mobilenet_blob}")
    dai_set_test_labels(filesystem_test_17 rvc2_all ci)

    dai_add_test(filesystem_test_20 src/ondevice_tests/filesystem_test.cpp CXX_STANDARD 20)
    target_compile_definitions(filesystem_test_20 PRIVATE BLOB_PATH="${mobilenet_blob}")
    dai_set_test_labels(filesystem_test_20 rvc2_all ci)
endif()

# Encoded frame test
dai_add_test(encoded_frame_test src/ondevice_tests/encoded_frame_test.cpp CXX_STANDARD 17)
dai_set_test_labels(encoded_frame_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

# MessageGroup tests
dai_add_test(message_group_test src/ondevice_tests/message_group_test.cpp CXX_STANDARD 17)
dai_set_test_labels(message_group_test ondevice rvc2_all rvc4 ci smoke)

# Pointcloud test
dai_add_test(pointcloud_test src/ondevice_tests/pointcloud_test.cpp)
dai_set_test_labels(pointcloud_test ondevice rvc2_all ci)
dai_add_test(pointcloud_gpu_test src/ondevice_tests/pointcloud_gpu_test.cpp)
dai_set_test_labels(pointcloud_gpu_test ondevice rvc4)
dai_add_test(pointcloud_multi_stream_device_test src/ondevice_tests/pointcloud_multi_stream_device_test.cpp)
dai_set_test_labels(pointcloud_multi_stream_device_test ondevice rvc4 ci smoke)

# RGBD test
dai_add_test(rgbd_test src/ondevice_tests/rgbd_test.cpp)
dai_set_test_labels(rgbd_test ondevice rvc2_all rvc4 ci smoke)

# Input/Output naming test
dai_add_test(input_output_naming_test src/ondevice_tests/input_output_naming_test.cpp)
dai_set_test_labels(input_output_naming_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

# Resolutions test
dai_add_test(resolutions_test src/ondevice_tests/resolutions_test.cpp)
dai_set_test_labels(resolutions_test ondevice) # TODO(jakob) Make the test runnable in CI

# Serialization test
dai_add_test(serialization_test src/onhost_tests/serialization_test.cpp)
dai_set_test_labels(serialization_test ondevice rvc2_all ci)

if(DEPTHAI_ENABLE_PROTOBUF)
    # ProtoSerializable save/load test
    dai_add_test(proto_serializable_test src/onhost_tests/proto_serializable_test.cpp)
    # The test directly uses generated protobuf message types.  Keep protobuf
    # private to depthai::core, but link this consumer to the generated messages.
    target_link_libraries(proto_serializable_test PRIVATE messages)
    dai_set_test_labels(proto_serializable_test ci)
endif()

if(DEPTHAI_BUILD_BETA)
    dai_add_test(multi_device_calibration_handler_test src/onhost_tests/multi_device_calibration_handler_test.cpp)
    dai_set_test_labels(multi_device_calibration_handler_test onhost ci)

    dai_add_test(multi_device_calibration_result_test src/onhost_tests/multi_device_calibration_result_test.cpp)
    dai_set_test_labels(multi_device_calibration_result_test onhost ci)

    # One RVC2 device with a RAM-only calibration whose chain root is not the lowest socket.
    dai_add_test(multi_device_calibration_origin_test src/ondevice_tests/multi_device_calibration_origin_test.cpp)
    dai_set_test_labels(multi_device_calibration_origin_test ondevice rvc2_all ci noreplayci)  # Replayed frames keep their recorded extrinsics

    dai_add_test(beta_parser_config_test src/onhost_tests/beta_parser_config_test.cpp)
    dai_set_test_labels(beta_parser_config_test onhost ci)

    dai_add_test(beta_parser_properties_test src/onhost_tests/beta_parser_properties_test.cpp)
    dai_set_test_labels(beta_parser_properties_test onhost ci)

    dai_add_test(beta_parser_test src/onhost_tests/beta_parser_test.cpp)
    dai_set_test_labels(beta_parser_test onhost ci)
    target_compile_definitions(beta_parser_test PRIVATE
        BETA_PARSER_TEST_DATA_PATH="${beta_parser_test_nndata}"
    )
endif()

# GPU availability test
dai_add_test(gpu_availability_test src/ondevice_tests/gpu_availability_test.cpp)
dai_set_test_labels(gpu_availability_test ondevice rvc4)

# Subnode test
dai_add_test(subnode_test src/ondevice_tests/pipeline/subnode_test.cpp)
dai_set_test_labels(subnode_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

dai_add_test(depth_node_test src/ondevice_tests/pipeline/node/depth_node_test.cpp)
dai_set_test_labels(depth_node_test ondevice rvc2_all rvc4 ci)

# Depth algorithm selection (on-device)
dai_add_test(depth_algorithm_selection_test src/ondevice_tests/pipeline/node/depth_algorithm_selection_test.cpp)
dai_set_test_labels(depth_algorithm_selection_test ondevice rvc2_all rvc4 ci smoke)

# Detection network test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(detection_network_test src/ondevice_tests/pipeline/node/detection_network_test.cpp)
    target_compile_definitions(detection_network_test PRIVATE
        BLOB_ARCHIVE_PATH="${yolo_blob_nnarchive_path}"
        SUPERBLOB_ARCHIVE_PATH="${yolo_superblob_nnarchive_path}"
        ONNX_ARCHIVE_PATH="${yolo_onnx_nnarchive_path}"
    )
    dai_set_test_labels(detection_network_test ondevice rvc2_all ci)
endif()

if(DEPTHAI_HAS_APRIL_TAG)
    dai_add_test(apriltag_runtime_test src/onhost_tests/pipeline/node/apriltag_runtime_test.cpp)
    target_include_directories(apriltag_runtime_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
    dai_set_test_labels(apriltag_runtime_test onhost ci)
    dai_add_tagged_test(apriltag_device_test apriltag_runtime_test device)
    dai_set_test_labels(apriltag_device_test ondevice rvc4 ci smoke)
    # The embedded RVC4 firmware lacks NV16 support.
    dai_add_tagged_test(apriltag_nv16_test apriltag_runtime_test nv16)
    dai_set_test_labels(apriltag_nv16_test ondevice ci)
    dai_add_tagged_test(apriltag_config_device_test apriltag_runtime_test config)
    dai_set_test_labels(apriltag_config_device_test ondevice rvc4 ci smoke)
    set_tests_properties(apriltag_config_device_test PROPERTIES SKIP_RETURN_CODE 4)
endif()

# Synthetic DetectionParser runtime tests do not require model downloads.
if(DEPTHAI_XTENSOR_SUPPORT)
    dai_add_test(detection_parser_runtime_test src/onhost_tests/detection_parser_runtime_test.cpp)
    dai_set_test_labels(detection_parser_runtime_test onhost ci)
    dai_add_test(detection_parser_runtime_device_test src/onhost_tests/detection_parser_runtime_test.cpp)
    target_compile_definitions(detection_parser_runtime_device_test PRIVATE DETECTION_PARSER_TEST_DEVICE)
    dai_set_test_labels(detection_parser_runtime_device_test ondevice rvc2_all rvc4 ci smoke)
endif()

# DetectionParser test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(detection_parser_test src/ondevice_tests/pipeline/node/detection_parser_test.cpp)
    target_compile_definitions(detection_parser_test PRIVATE
        YOLO_V6_R2_COCO_512x288_GROUND_TRUTH="${yolo_v6_r2_coco_512x288_gt}"
        YOLO_V6_R2_COCO_512x384_GROUND_TRUTH="${yolo_v6_r2_coco_512x384_gt}"
        YOLO_V8_INSTANCE_SEGMENTATION_NANO_COCO_512x288_GROUND_TRUTH="${yolo_v8_instance_segmentation_nano_coco_512x288_gt}"
        YOLO_V8_LARGE_POSE_ESTIMATION_COCO_640x352_GROUND_TRUTH="${yolo_v8_large_pose_estimation_coco_640x352_gt}"
        YOLO_V8_INSTANCE_SEGMENTATION_LARGE_COCO_640x352_GROUND_TRUTH="${yolo_v8_instance_segmentation_large_coco_640x352_gt}"
        YOLO_V10_NANO_COCO_512x288_GROUND_TRUTH="${yolo_v10_nano_coco_512x288_gt}"
        PPE_DETECTION_640x640_GROUND_TRUTH="${ppe_detection_640x640_gt}"
        YOLO_P_BDD100K_320x320_GROUND_TRUTH="${yolo_p_bdd100k_320x320_gt}"
        FIRE_DETECTION_512x288_GROUND_TRUTH="${fire_detection_512x288_gt}"
        PEOPLE_WALKING_VIDEO="${people_walking_video}"
        FIRE_VIDEO="${fire_video}"
        KITCHEN_IMAGE_PATH="${kitchen_image}"
        YOLO_V8_INSTANCE_SEGMENTATION_LARGE_COCO_640x352_KITCHEN_SEGMENTATION_GROUND_TRUTH="${yolo_v8_instance_segmentation_large_coco_640x352_kitchen_segmentation_gt_v2}"
        YOLO_V8_INSTANCE_SEGMENTATION_LARGE_COCO_640x352_KITCHEN_SEGMENTATION_NN_DATA="${yolo_v8_seg_640x352_kitchen_dai}"
    )
    dai_set_test_labels(detection_parser_test ondevice rvc4 ci)
endif()

# SegmentationParser test
dai_add_test(segmentation_parser_test src/ondevice_tests/pipeline/node/segmentation_parser_test.cpp)
dai_set_test_labels(segmentation_parser_test ondevice rvc4 ci smoke)

# Spatial detection network test
dai_add_test(spatial_detection_network_test src/ondevice_tests/pipeline/node/spatial_detection_network_test.cpp)
dai_set_test_labels(spatial_detection_network_test ondevice rvc2_all rvc4 ci smoke)
if(DEPTHAI_FETCH_ARTIFACTS AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    target_compile_definitions(spatial_detection_network_test PRIVATE
        YOLOV6N_RVC2NG_PATH="${yolov6n_rvc2ng}"
        KITCHEN_IMAGE_PATH="${kitchen_image}"
    )
    dai_add_tagged_test(spatial_detection_network_rvc2ng_test spatial_detection_network_test rvc2ng)
    dai_set_test_labels(spatial_detection_network_rvc2ng_test ondevice rvc2ng smoke)
endif()

dai_add_test(neural_network_nnarchive_behavior_test src/ondevice_tests/pipeline/node/neural_network_nnarchive_behavior_test.cpp)
target_include_directories(neural_network_nnarchive_behavior_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(neural_network_nnarchive_behavior_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
dai_set_test_labels(neural_network_nnarchive_behavior_test ondevice rvc4 ci smoke)

# NeuralNetwork node test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(neural_network_node_test src/ondevice_tests/pipeline/node/neural_network_node_test.cpp)
    target_compile_definitions(neural_network_node_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(neural_network_node_test ondevice rvc2_all rvc4 ci noreplayci)

    dai_add_test(neural_network_blob_test src/ondevice_tests/pipeline/node/neural_network_blob_test.cpp)
    target_compile_definitions(neural_network_blob_test PRIVATE
        BLOB_ARCHIVE_PATH="${yolo_blob_nnarchive_path}"
        SUPERBLOB_ARCHIVE_PATH="${yolo_superblob_nnarchive_path}"
    )
    dai_set_test_labels(neural_network_blob_test ondevice)
endif()

# ImgTransformations tests
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(img_transformation_test src/ondevice_tests/img_transformation_test.cpp CXX_STANDARD 17)
    target_compile_definitions(img_transformation_test PRIVATE TRANSFORMATION_TEST_DATA="${img_transformations_test_data}")
    dai_set_test_labels(img_transformation_test ondevice rvc2_all rvc4 ci noreplayci)  # Replayed frames have no extrinsics device ID
endif()


# EEPROM undistortion test (RVC2 only)
dai_add_test(eeprom_undistortion_test src/ondevice_tests/eeprom_undistortion_test.cpp)
dai_set_test_labels(eeprom_undistortion_test ondevice rvc2_all ci)

# Regression tests for encountered bugs
dai_add_test(regression_camera_concurrency_test src/ondevice_tests/regression/camera_concurrency.cpp)
dai_set_test_labels(regression_camera_concurrency_test ondevice rvc4 ci noreplayci)

dai_add_test(regression_message_group_test src/ondevice_tests/regression/message_group.cpp)
dai_set_test_labels(regression_message_group_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

dai_add_test(regression_boot_test src/ondevice_tests/regression/boot.cpp)
dai_set_test_labels(regression_boot_test ondevice rvc2 rvc4 usb ci noreplayci smoke)

# Sync test
dai_add_test(sync_test src/ondevice_tests/pipeline/node/sync_test.cpp)
dai_set_test_labels(sync_test ondevice rvc2_all rvc4 ci smoke)

# Fsync test
dai_add_test(fsync_test src/ondevice_tests/pipeline/node/fsync_test.cpp)
dai_set_test_labels(fsync_test ondevice rvc2 usb rvc4 ci noreplayci)

# Multi-device frame sync test (External and PTP)
dai_add_test(multi_device_fsync_test src/onhost_tests/multi_device_fsync_test.cpp)
target_include_directories(multi_device_fsync_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_sources(multi_device_fsync_test PRIVATE src/onhost_tests/utility/fsync_ptp_test_utils.cpp)
dai_set_test_labels(multi_device_fsync_test ondevice rvc4fsync ci noreplayci)

dai_add_test(multi_device_ptp_test src/onhost_tests/multi_device_ptp_test.cpp)
target_include_directories(multi_device_ptp_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_sources(multi_device_ptp_test PRIVATE src/onhost_tests/utility/fsync_ptp_test_utils.cpp)
dai_set_test_labels(multi_device_ptp_test ondevice rvc4ptp ci noreplayci)

## Large messages tests
dai_add_test(bridge_large_messages src/ondevice_tests/bridge_large_messages.cpp)
# Only test on RVC4, as RVC2 is not yet supported to auto-increase the max stream capacity
dai_set_test_labels(bridge_large_messages ondevice rvc4 rvc4rgb ci smoke)
# ImageAlign test
dai_add_test(image_align_node_test src/ondevice_tests/image_align_node_test.cpp)
dai_set_test_labels(image_align_node_test ondevice rvc2_all rvc4 ci)

# Align test
dai_add_test(align_node_test src/ondevice_tests/align_node_test.cpp)
dai_set_test_labels(align_node_test ondevice rvc4 ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    # Shared ImageAlign/Align bounds checks and synthetic rotated depth coverage.
    dai_add_test(align_coverage_test src/ondevice_tests/align_coverage_test.cpp)
    target_include_directories(align_coverage_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../src)
    dai_set_test_labels(align_coverage_test ondevice rvc2_all rvc4 ci)
    # Its ImageAlign cases alone, for RVC2NG, which has no device-side Align.
    dai_add_tagged_test(align_coverage_image_align_test align_coverage_test image-align)
    dai_set_test_labels(align_coverage_image_align_test ondevice rvc2ng)
endif()

# Align device execution test (device-side Align is only available on RVC4)
dai_add_test(align_node_device_test src/ondevice_tests/align_node_device_test.cpp)
dai_set_test_labels(align_node_device_test ondevice rvc4 ci smoke)

# Common Script node test
dai_add_test(script_node_test src/ondevice_tests/script_node_test.cpp)
dai_set_test_labels(script_node_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

dai_add_test(script_node_rvc4_test src/ondevice_tests/script_node_rvc4_test.cpp)
dai_set_test_labels(script_node_rvc4_test ondevice rvc4 rvc4rgb ci smoke)

# StereoDepth test
dai_add_test(stereo_depth_node_test src/ondevice_tests/stereo_depth_node_test.cpp)
dai_set_test_labels(stereo_depth_node_test ondevice rvc2_all rvc4 ci smoke)

# Pixel geometry regression: synthetic inputs through on-device stereo and alignment.
dai_add_test(stereo_depth_alignment_test src/ondevice_tests/stereo_depth_alignment_test.cpp)
dai_set_test_labels(stereo_depth_alignment_test ondevice rvc2_all rvc4 ci)

# StereoDepth presets on frames sent from the host; needs no stereo camera pair.
dai_add_test(stereo_depth_host_frames_test src/ondevice_tests/stereo_depth_host_frames_test.cpp)
dai_set_test_labels(stereo_depth_host_frames_test ondevice ci)

# ImageManip test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(image_manip_node_test src/ondevice_tests/pipeline/node/image_manip_test.cpp)
    target_compile_definitions(image_manip_node_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(image_manip_node_test ondevice rvc2_all rvc4 rvc4rgb rvc2ng ci)

    dai_add_test(image_manip_optimization_test src/ondevice_tests/pipeline/node/image_manip_optimization_test.cpp)
    target_compile_definitions(image_manip_optimization_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(image_manip_optimization_test ondevice rvc4 rvc4rgb ci)
    # The independent 8K Camera output case needs a sensor mode outside the RVC2NG test rig's range.
    add_test(NAME image_manip_optimization_rvc2ng_test COMMAND image_manip_optimization_test "~[camera-output]")
    set_tests_properties(image_manip_optimization_rvc2ng_test PROPERTIES ENVIRONMENT "${test_env}")
    dai_set_test_labels(image_manip_optimization_rvc2ng_test ondevice rvc2ng)
endif()

# Benchmark tests
dai_add_test(benchmark_test src/ondevice_tests/pipeline/node/benchmark_test.cpp)
dai_set_test_labels(benchmark_test ondevice rvc2_all rvc4 rvc4rgb ci noreplayci)

# SystemLogger test
dai_add_test(system_logger_test src/ondevice_tests/pipeline/node/system_logger_test.cpp)
dai_set_test_labels(system_logger_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

# Manual focus test
dai_add_test(manual_focus_test src/ondevice_tests/manual_focus_test.cpp)
dai_set_test_labels(manual_focus_test rvc2_all rvc4 rvc4rgb ci noreplayci smoke)

# IMU tests
dai_add_test(imu_test src/ondevice_tests/pipeline/node/imu_test.cpp)
dai_set_test_labels(imu_test ondevice rvc4 rvc4rgb ci noreplayci) # Many RVC2 devices do not have an IMU which supports the whole test suite; replayed IMU data skips the runtime calibration

# ObjectTracker tests
dai_add_test(object_tracker_host_test src/onhost_tests/pipeline/node/object_tracker_test.cpp)
dai_set_test_labels(object_tracker_host_test onhost ci)
dai_add_test(object_tracker_parity_test src/ondevice_tests/pipeline/node/object_tracker_parity_test.cpp)
dai_set_test_labels(object_tracker_parity_test ondevice rvc4 ci smoke)
# The video integration test also needs ReplayVideo.
if(DEPTHAI_FETCH_ARTIFACTS AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(object_tracker_test src/ondevice_tests/pipeline/node/object_tracker_test.cpp)
    dai_set_test_labels(object_tracker_test ondevice rvc2 rvc4 ci)
    target_include_directories(object_tracker_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../examples/cpp/utility")
    target_compile_definitions(object_tracker_test PRIVATE VIDEO_PATH="${construction_vest}" YOLOV6N_RVC2NG_PATH="${yolov6n_rvc2ng}")
endif()

# Record & Replay tests
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(record_replay_test src/ondevice_tests/pipeline/node/record_replay_test.cpp)
    dai_set_test_labels(record_replay_test ondevice rvc2_all rvc4) # TODO(Morato) add to CI once the test is stable
    target_compile_definitions(record_replay_test PRIVATE RECORDING_PATH="${recording_path}")
    dai_add_test(replay_test src/onhost_tests/replay_test.cpp)
    dai_set_test_labels(replay_test onhost ci)
    target_compile_definitions(replay_test PRIVATE RECORDING_PATH="${recording_path}")
    target_include_directories(replay_test PRIVATE ${PROJECT_SOURCE_DIR}/src ${PROJECT_SOURCE_DIR}/include/depthai)
    if(DEPTHAI_ENABLE_PROTOBUF)
        # The RGBD replay case directly instantiates a generated protobuf message.
        target_link_libraries(replay_test PRIVATE messages)
    endif()
endif()

# Camera tests
dai_add_test(camera_test src/ondevice_tests/pipeline/node/camera_test.cpp)
dai_set_test_labels(camera_test ondevice rvc2_all rvc4 ci noreplayci)

dai_add_test(camera_test_rvc4 src/ondevice_tests/pipeline/node/camera_test_rvc4.cpp)
dai_set_test_labels(camera_test_rvc4 ondevice rvc4 ci noreplayci smoke)

dai_add_test(camera_fps_config_test src/ondevice_tests/pipeline/node/camera_fps_config_test.cpp)
dai_set_test_labels(camera_fps_config_test ondevice rvc2_all rvc4 ci_nightly noreplayci)
set_property(TEST camera_fps_config_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_AUTOCALIBRATION=OFF")

# Camera behaviour on any connected camera: each test derives its expectations from the cameras the device reports
set(camera_behaviour_tests
    camera_streams_test
    camera_control_test
    camera_calibration_metadata_test
    camera_capability_test
    camera_isp_rate_test
    camera_mode_selection_test
    camera_pool_test
)
foreach(name IN LISTS camera_behaviour_tests)
    dai_add_test(${name} src/ondevice_tests/pipeline/node/${name}.cpp)
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
    dai_set_test_labels(${name} ondevice rvc4 ci noreplayci smoke)
endforeach()
# Picking an output from a size or rate range crashes the RVC4 firmware (OS 1.46.0).
# The other cases check RVC2NG's opaque NATIVE layout, sensor-sized ISP output,
# minimum ISP byte limit and native RAW16 sensor samples.
set(camera_behaviour_tagged_tests
    camera_capability_selection_test
    camera_native_orientation_test
    camera_isp_mode_test
    camera_isp_byte_limit_test
    camera_raw_output_test
)
dai_add_tagged_test(camera_capability_selection_test camera_capability_test capability-selection)
dai_add_tagged_test(camera_native_orientation_test camera_capability_test native-orientation)
dai_add_tagged_test(camera_isp_mode_test camera_mode_selection_test isp-mode)
dai_add_tagged_test(camera_isp_byte_limit_test camera_pool_test isp-byte-limit)
dai_add_tagged_test(camera_raw_output_test camera_pool_test camera-raw)
foreach(name IN LISTS camera_behaviour_tagged_tests)
    dai_set_test_labels(${name} ondevice)
endforeach()
set_tests_properties(${camera_behaviour_tests} ${camera_behaviour_tagged_tests} PROPERTIES TIMEOUT 180)

# Check the camera firmware's exit status through Gate over TCP.
dai_add_test(camera_shutdown_test src/ondevice_tests/pipeline/node/camera_shutdown_test.cpp)
target_include_directories(camera_shutdown_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(camera_shutdown_test PRIVATE httplib::httplib)
dai_set_test_labels(camera_shutdown_test ondevice nousb noreplayci)
set_tests_properties(camera_shutdown_test PROPERTIES TIMEOUT 180 RUN_SERIAL TRUE)

# VideoEncoder test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(video_encoder_test src/ondevice_tests/video_encoder_test.cpp)
    dai_set_test_labels(video_encoder_test ondevice rvc2 usb rvc4 rvc4rgb ci)
    target_compile_definitions(video_encoder_test PRIVATE VIDEO_PATH="${construction_vest}")
endif()

dai_add_test(video_encoder_properties_test src/onhost_tests/video_encoder_properties_test.cpp)
dai_set_test_labels(video_encoder_properties_test onhost ci)

dai_add_test(video_encoder_outputs_test src/ondevice_tests/video_encoder_outputs_test.cpp)
dai_set_test_labels(video_encoder_outputs_test ondevice)

dai_add_test(video_encoder_latency_test src/ondevice_tests/video_encoder_latency_test.cpp)
dai_set_test_labels(video_encoder_latency_test ondevice rvc4 rvc4rgb ci noreplayci smoke)

# XLinkIn test
dai_add_test(xlink_test src/ondevice_tests/xlink_test.cpp)
dai_set_test_labels(xlink_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

# runtime_calibration_test test
dai_add_test(runtime_calibration_test src/ondevice_tests/runtime_calibration_test.cpp)
dai_set_test_labels(runtime_calibration_test ondevice rvc2_all rvc4 rvc4rgb ci smoke)

# NeuralDepth test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(neural_depth_node_test src/ondevice_tests/neural_depth_node_test.cpp)
    dai_set_test_labels(neural_depth_node_test ondevice rvc4 ci noreplayci)
    target_compile_definitions(neural_depth_node_test PRIVATE
        NEURAL_REPLAY_PATH="${neural_depth_recording}"
        NEURAL_CALIBRATION_PATH="${test_calib}"
    )
    # TODO(Morato) - shouldn't be needed, but AUTOCALIBRATION seems to impact the FPS a bit at the beginning
    set_tests_properties(neural_depth_node_test PROPERTIES ENVIRONMENT "DEPTHAI_AUTOCALIBRATION=OFF")
endif()

# NeuralAssistedStereo test
dai_add_test(neural_assisted_stereo_node_test src/ondevice_tests/pipeline/node/neural_assisted_stereo_node_test.cpp)
dai_set_test_labels(neural_assisted_stereo_node_test ondevice rvc4 ci smoke)

# Gate tests
dai_add_test(gate_node_test src/ondevice_tests/pipeline/node/gate_node_tests.cpp)
dai_set_test_labels(gate_node_test ondevice rvc4 rvc2_all ci noreplayci)

# Device session tests with synthetic messages: transport, Gate grants, Sync and Demux, benchmark, close and raw RPC
foreach(name gate_node_test sync_test benchmark_test)
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
endforeach()
dai_add_tagged_test(gate_node_transport_test gate_node_test transport)
dai_add_tagged_test(gate_node_grant_test gate_node_test grants)
dai_add_tagged_test(sync_device_timestamp_test sync_test device-timestamp)
dai_add_tagged_test(benchmark_report_test benchmark_test report)
dai_add_tagged_test(benchmark_slow_close_test benchmark_test slow-close)
dai_add_test(usb_receive_lifetime_test src/ondevice_tests/usb_receive_lifetime_test.cpp)
dai_set_test_labels(usb_receive_lifetime_test ondevice usb rvc2 rvc4 rvc2ng ci noreplayci smoke)
set_tests_properties(usb_receive_lifetime_test PROPERTIES TIMEOUT 90 SKIP_RETURN_CODE 4)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    dai_add_test(restart_after_abrupt_exit_test src/ondevice_tests/restart_after_abrupt_exit_test.cpp)
    dai_set_test_labels(restart_after_abrupt_exit_test ondevice noreplayci)
    set_tests_properties(restart_after_abrupt_exit_test PROPERTIES TIMEOUT 300 SKIP_RETURN_CODE 4)
    set_property(TEST restart_after_abrupt_exit_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_PROTOCOL=usb")
endif()
dai_add_test(gate_shutdown_test src/ondevice_tests/gate_shutdown_test.cpp)
target_include_directories(gate_shutdown_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
dai_add_test(gate_rpc_test src/ondevice_tests/gate_rpc_test.cpp)
dai_add_test(calibration_override_test src/ondevice_tests/calibration_override_test.cpp)
set(device_session_tests
    gate_node_transport_test
    gate_node_grant_test
    sync_device_timestamp_test
    benchmark_report_test
    benchmark_slow_close_test
    gate_shutdown_test
    gate_rpc_test
    calibration_override_test
)
foreach(name IN LISTS device_session_tests)
    dai_set_test_labels(${name} ondevice rvc4 ci smoke)
endforeach()
set_tests_properties(${device_session_tests} PROPERTIES TIMEOUT 60)

# Writes user and factory calibration: run it only on a disposable board with erased EEPROM
dai_add_test(calibration_storage_lifecycle_test src/ondevice_tests/calibration_storage_lifecycle_test.cpp)
dai_set_test_labels(calibration_storage_lifecycle_test ondevice)
set_property(TEST calibration_storage_lifecycle_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_ALLOW_FACTORY_FLASHING=868632271")
set_tests_properties(calibration_storage_lifecycle_test PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
# The same checks without factory permission. Run it after the lifecycle test, which leaves the EEPROM erased
dai_add_tagged_test(calibration_permission_test calibration_storage_lifecycle_test no-permission)
dai_set_test_labels(calibration_permission_test ondevice)
set_tests_properties(calibration_permission_test PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE DEPENDS calibration_storage_lifecycle_test)

# AutoCalibration test
dai_add_test(auto_calibration_test src/ondevice_tests/pipeline/node/auto_calibration_test.cpp)
dai_set_test_labels(auto_calibration_test ondevice rvc4 rvc2_all ci)

# Crashdump test
dai_add_test(crashdump_test src/ondevice_tests/crashdump_test.cpp)
dai_set_test_labels(crashdump_test ondevice rvc2_all rvc4 ci noreplayci)

set(FILTER_TEST_DIR src/onhost_tests/pipeline/node)
dai_add_test(img_detections_filter_helpers_test ${FILTER_TEST_DIR}/img_detections_filter_helpers_test.cpp)
dai_set_test_labels(img_detections_filter_helpers_test onhost ci smoke)
set_tests_properties(img_detections_filter_helpers_test PROPERTIES FIXTURES_SETUP img_detections_filter_fixtures)

foreach(name img_detections_filter_test img_detections_filter_panorama_test img_detections_filter_errors_test)
    dai_add_test(${name} ${FILTER_TEST_DIR}/${name}.cpp)
    dai_set_test_labels(${name} onhost ci)
    set_tests_properties(${name} PROPERTIES FIXTURES_REQUIRED img_detections_filter_fixtures)
endforeach()

# Stitching is public (not beta) in this tree; this fixture needs no downloaded assets.
if(DEPTHAI_HAVE_OPENCV_STITCHING)
    dai_add_test(img_detections_filter_stitching_test ${FILTER_TEST_DIR}/img_detections_filter_stitching_test.cpp)
    dai_set_test_labels(img_detections_filter_stitching_test onhost ci)
    set_tests_properties(img_detections_filter_stitching_test PROPERTIES FIXTURES_REQUIRED img_detections_filter_fixtures)
endif()

dai_add_test(img_detections_filter_device_test src/ondevice_tests/pipeline/node/img_detections_filter_device_test.cpp)
target_include_directories(img_detections_filter_device_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
dai_set_test_labels(img_detections_filter_device_test ondevice rvc2_all rvc4 ci smoke)
set_tests_properties(img_detections_filter_device_test PROPERTIES FIXTURES_REQUIRED img_detections_filter_fixtures)

# Explicit Align interpolation on host and on RVC4
dai_add_test(align_interpolation_test src/ondevice_tests/align_interpolation_test.cpp)
dai_set_test_labels(align_interpolation_test ondevice rvc4 ci smoke)

# Link drop during the asset storage transfer (RVC4 over TCP/IP, local proxy uses POSIX sockets)
if(UNIX)
    dai_add_test(asset_storage_link_drop_test src/ondevice_tests/asset_storage_link_drop_test.cpp)
    dai_set_test_labels(asset_storage_link_drop_test ondevice rvc4 ci noreplayci nousb)
endif()

# PoE link reset: the host must close its XLink socket (RVC2 PoE and RVC4 over TCP/IP, connect(AF_UNSPEC) resets a TCP socket only on Linux)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    dai_add_test(poe_link_reset_test src/ondevice_tests/poe_link_reset_test.cpp)
    dai_set_test_labels(poe_link_reset_test ondevice rvc2 poe rvc4 ci noreplayci nousb smoke)
endif()

# RVC2NG: the tests that pass on the devkit. Its nightly runs every one, every push the ones labelled smoke.
set(rvc2ng_tests
    video_encoder_outputs_test
    flash_eeprom_fields_test
    pipeline_test
    input_output_naming_test
    subnode_test
    regression_boot_test
    bridge_large_messages
    camera_streams_test
    camera_shutdown_test
    camera_calibration_metadata_test
    camera_capability_test
    camera_isp_rate_test
    camera_mode_selection_test
    camera_pool_test
    camera_capability_selection_test
    camera_native_orientation_test
    camera_isp_mode_test
    camera_isp_byte_limit_test
    camera_raw_output_test
    gate_node_transport_test
    gate_node_grant_test
    sync_device_timestamp_test
    benchmark_report_test
    system_logger_test
    script_node_rvc4_test
    gate_rpc_test
    calibration_override_test
    stereo_depth_node_test
    stereo_depth_alignment_test
    stereo_depth_host_frames_test
    image_align_node_test
    img_detections_filter_device_test
    neural_network_nnarchive_behavior_test
    spatial_location_calculator_test
    object_tracker_parity_test
)
if(DEPTHAI_XTENSOR_SUPPORT)
    list(APPEND rvc2ng_tests detection_parser_runtime_device_test)
endif()
if(TEST neural_network_blob_test)
    list(APPEND rvc2ng_tests neural_network_blob_test)
endif()
if(TEST object_tracker_test)
    list(APPEND rvc2ng_tests object_tracker_test)
endif()
if(DEPTHAI_HAS_APRIL_TAG)
    list(APPEND rvc2ng_tests apriltag_device_test apriltag_nv16_test apriltag_config_device_test)
endif()
if(TEST restart_after_abrupt_exit_test)
    list(APPEND rvc2ng_tests restart_after_abrupt_exit_test)
endif()
foreach(name IN LISTS rvc2ng_tests)
    set_property(TEST ${name} APPEND PROPERTY LABELS rvc2ng)
endforeach()
# Every push on RVC2NG only, since none of these runs on RVC4
set_property(TEST video_encoder_outputs_test pipeline_test camera_capability_selection_test camera_native_orientation_test camera_isp_mode_test camera_isp_byte_limit_test
             APPEND PROPERTY LABELS smoke)
