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
    set(_pch_depthai_target ${PROJECT_NAME}::core)
    if(NOT DEPTHAI_MERGED_TARGET AND TARGET ${PROJECT_NAME}::opencv)
        set(_pch_depthai_target ${PROJECT_NAME}::opencv)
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

function(dai_test_uses_mcap test_name)
    if(DEPTHAI_HIDES_MCAP_SYMBOLS)
        target_sources(${test_name} PRIVATE ${PROJECT_SOURCE_DIR}/src/utility/McapImpl.cpp)
        target_link_libraries(${test_name} PRIVATE lz4::lz4)
    endif()
endfunction()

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
    set(DEPTHAI_TARGET ${PROJECT_NAME}::core)
    if(NOT DEPTHAI_MERGED_TARGET AND TARGET ${PROJECT_NAME}::opencv)
        set(DEPTHAI_TARGET ${PROJECT_NAME}::opencv)
    endif()
    target_link_libraries(${test_name} PRIVATE ${DEPTHAI_TARGET} ${OpenCV_LIBS} Catch2::Catch2WithMain Threads::Threads spdlog::spdlog trompeloeil)

    # Add sanitizers for tests as well
    if(COMMAND add_sanitizers)
        add_sanitizers(${test_name})
    endif()

    # Add test
    add_test(NAME ${test_name} COMMAND ${test_name})
    set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "${test_env}")
    # Catch2 returns 4 when every selected test case is skipped. Preserve that
    # result in CTest without hiding assertion failures or empty selections.
    set_tests_properties(${test_name} PROPERTIES SKIP_RETURN_CODE 4)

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
target_link_libraries(test_wrapper PRIVATE ${PROJECT_NAME}::core Threads::Threads spdlog::spdlog)
target_compile_definitions(test_wrapper PRIVATE DEVICE_SEARCH_TIMEOUT_SECONDS=${DEPTHAI_TEST_DEVICE_SEARCH_TIMEOUT})

add_executable(tcp_host_disconnect_test_child src/ondevice_tests/regression/tcp_host_disconnect_child.cpp)
add_default_flags(tcp_host_disconnect_test_child LEAN)
target_link_libraries(tcp_host_disconnect_test_child PRIVATE ${PROJECT_NAME}::core Threads::Threads spdlog::spdlog)

add_executable(telemetry_test_child src/ondevice_tests/telemetry_test_child.cpp)
add_default_flags(telemetry_test_child LEAN)
target_link_libraries(telemetry_test_child PRIVATE ${PROJECT_NAME}::core Threads::Threads spdlog::spdlog)

add_executable(telemetry_multi_device_test_child src/ondevice_tests/telemetry_multi_device_test_child.cpp)
add_default_flags(telemetry_multi_device_test_child LEAN)
target_link_libraries(telemetry_multi_device_test_child PRIVATE ${PROJECT_NAME}::core Threads::Threads spdlog::spdlog)

### On-host tests #############################################################

# Exercise Catch2's all-skipped exit code through the shared CTest registration.
dai_add_test(catch2_skip_test src/onhost_tests/catch2_skip_test.cpp)
dai_set_test_labels(catch2_skip_test onhost ci)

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

# Node::stopPipeline() test (host only)
dai_add_test(stop_pipeline_test src/onhost_tests/pipeline/stop_pipeline_test.cpp)
dai_set_test_labels(stop_pipeline_test onhost ci)

# Public NNArchive head serialization (no downloaded model required)
dai_add_test(nn_archive_head_test src/onhost_tests/nn_archive/head_test.cpp)
dai_set_test_labels(nn_archive_head_test onhost ci)

# NNArchive test
dai_add_test(nn_archive_runtime_dependencies_test src/onhost_tests/nn_archive/runtime_dependencies_test.cpp)
target_link_libraries(nn_archive_runtime_dependencies_test PRIVATE LibArchive::LibArchive liblzma::liblzma)
dai_set_test_labels(nn_archive_runtime_dependencies_test onhost ci)

if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(nn_archive_test src/onhost_tests/nn_archive/nn_archive_test.cpp)
    target_compile_definitions(nn_archive_test PRIVATE
        BLOB_ARCHIVE_PATH="${yolo_blob_nnarchive_path}"
        SUPERBLOB_ARCHIVE_PATH="${yolo_superblob_nnarchive_path}"
        ONNX_ARCHIVE_PATH="${yolo_onnx_nnarchive_path}"
    )
    dai_set_test_labels(nn_archive_test onhost ci)
endif()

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

dai_add_test(pipeline_stop_full_queue_test src/onhost_tests/pipeline/pipeline_stop_full_queue_test.cpp)
dai_set_test_labels(pipeline_stop_full_queue_test onhost ci)

dai_add_test(pipeline_schema_running_test src/onhost_tests/pipeline/pipeline_schema_running_test.cpp)
dai_set_test_labels(pipeline_schema_running_test onhost ci)

# StreamMessageParser tests
dai_add_test(stream_message_parser_test src/onhost_tests/stream_message_parser_test.cpp)
# The allocator test uses XLink's private headers, including platform compatibility headers.
target_include_directories(stream_message_parser_test PRIVATE "$<TARGET_PROPERTY:XLink,INCLUDE_DIRECTORIES>")
# It also calls XLinkPlatformAllocateData. A shared libdepthai-core does not export the XLink symbols.
target_link_libraries(stream_message_parser_test PRIVATE XLink)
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

# External frame sync role RPC values and names
dai_add_test(external_frame_sync_role_test src/onhost_tests/external_frame_sync_role_test.cpp)
dai_set_test_labels(external_frame_sync_role_test onhost ci)

# Frame sync role rules of the RVC4 firmware, built from its sources (FsyncRole.hpp needs pid_t)
if(NOT WIN32)
    dai_add_test(rvc4_fsync_role_test src/onhost_tests/rvc4_fsync_role_test.cpp)
    target_sources(rvc4_fsync_role_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/utilities/FsyncRole.cpp)
    target_include_directories(rvc4_fsync_role_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(rvc4_fsync_role_test onhost ci)
endif()

# Bilinear remap of the RVC4 firmware against OpenCV, built from its sources
if(NOT WIN32 AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rvc4_bilinear_remap_test src/onhost_tests/rvc4_bilinear_remap_test.cpp)
    dai_set_test_labels(rvc4_bilinear_remap_test onhost ci)
endif()

# Affine warp of the RVC4 firmware against OpenCV, built from its sources
if(NOT WIN32 AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rvc4_affine_rows_test src/onhost_tests/rvc4_affine_rows_test.cpp)
    target_include_directories(rvc4_affine_rows_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(rvc4_affine_rows_test onhost ci)
endif()

# Linear resize of the RVC4 firmware against OpenCV, built from its sources
if(NOT WIN32 AND NOT APPLE AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rvc4_linear_resize_test src/onhost_tests/rvc4_linear_resize_test.cpp)
    target_include_directories(rvc4_linear_resize_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(rvc4_linear_resize_test onhost ci)
endif()

# ISP route allocation of the RVC4 firmware, built from its sources
dai_add_test(rvc4_isp_route_allocator_test src/onhost_tests/rvc4_isp_route_allocator_test.cpp)
target_sources(rvc4_isp_route_allocator_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/camera/IspRouteAllocator.cpp)
target_include_directories(rvc4_isp_route_allocator_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_isp_route_allocator_test onhost ci)

# Median filter of the RVC4 firmware against OpenCV, built from the firmware sources
if(NOT WIN32 AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rvc4_median_filter_test src/onhost_tests/rvc4_median_filter_test.cpp)
    target_sources(rvc4_median_filter_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/pipeline/node/StereoDepth/MedianFilter/MedianFilter.cpp)
    target_include_directories(rvc4_median_filter_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(rvc4_median_filter_test onhost ci)
endif()

# Left-right check and merge of the full and half size disparity of the RVC4 StereoDepth, built from the firmware sources
dai_add_test(rvc4_disparity_rows_test src/onhost_tests/rvc4_disparity_rows_test.cpp)
target_include_directories(rvc4_disparity_rows_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_disparity_rows_test onhost ci)

# Disparity thresholds and depth conversion of the RVC4 NeuralDepth, built from the firmware sources
dai_add_test(rvc4_neural_depth_rows_test src/onhost_tests/rvc4_neural_depth_rows_test.cpp)
target_include_directories(rvc4_neural_depth_rows_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_neural_depth_rows_test onhost ci)

# Frames that a RVC4 camera output with a lower FPS keeps, built from the firmware sources
dai_add_test(rvc4_frame_rate_slots_test src/onhost_tests/rvc4_frame_rate_slots_test.cpp)
target_include_directories(rvc4_frame_rate_slots_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_frame_rate_slots_test onhost ci)

# Presentation timestamps that the RVC4 VideoEncoder gives to the H.264/H.265 encoder, built from the firmware sources
dai_add_test(rvc4_video_encoder_pts_test src/onhost_tests/rvc4_video_encoder_pts_test.cpp)
target_sources(rvc4_video_encoder_pts_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/pipeline/node/rvc4/VideoEncoderPts.cpp)
target_include_directories(rvc4_video_encoder_pts_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_video_encoder_pts_test onhost ci)

# Speckle filter of the RVC4 firmware and the host ImageFilters against OpenCV
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rvc4_speckle_runs_test src/onhost_tests/rvc4_speckle_runs_test.cpp)
    dai_set_test_labels(rvc4_speckle_runs_test onhost ci)
endif()

# IMU resampler (VIO input) test
dai_add_test(imu_resampler_test src/onhost_tests/utility/imu_resampler_test.cpp)
target_link_libraries(imu_resampler_test PRIVATE Eigen3::Eigen)
dai_set_test_labels(imu_resampler_test onhost ci)

# Environment test
dai_add_test(env_test src/onhost_tests/utility/env_test.cpp)
dai_set_test_labels(env_test onhost ci)

# Host library log callback test
dai_add_test(log_callback_test src/onhost_tests/utility/log_callback_test.cpp)
dai_set_test_labels(log_callback_test onhost ci)
dai_add_test(log_callback_exit_test src/onhost_tests/utility/log_callback_exit_test.cpp)
dai_set_test_labels(log_callback_exit_test onhost ci)

# XLINK_LEVEL parsing test: it reads XLink's log level, which a shared libdepthai-core exports only when it keeps
# the symbols of its static libraries (not on Windows, not with DEPTHAI_EXCLUDE_ARCHIVE_LIBS_SYMBOLS)
if(NOT (BUILD_SHARED_LIBS AND (WIN32 OR DEPTHAI_EXCLUDE_ARCHIVE_LIBS_SYMBOLS)))
    dai_add_test(xlink_level_test src/onhost_tests/utility/xlink_level_test.cpp)
    dai_set_test_labels(xlink_level_test onhost ci)
    set_property(TEST xlink_level_test APPEND PROPERTY ENVIRONMENT "XLINK_LEVEL=INFO")
endif()

## Dummy filesystem lock process for `platform_test`
add_executable(fslock_dummy src/onhost_tests/utility/fslock_dummy.cpp)
add_default_flags(fslock_dummy LEAN)
target_link_libraries(fslock_dummy PRIVATE ${PROJECT_NAME}::core)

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
if(NOT WIN32)
    dai_add_test(fork_child_test src/onhost_tests/utility/fork_child_test.cpp)
    dai_set_test_labels(fork_child_test onhost ci nowindows)
    dai_add_test(fork_device_test src/ondevice_tests/fork_device_test.cpp)
    # nousb: libusb is not fork-safe, so a fork child cannot find a USB device yet
    dai_set_test_labels(fork_device_test ondevice rvc2 poe rvc4 ci nousb nowindows)
endif()
if(NOT WIN32 AND NOT APPLE)
    dai_add_test(fork_autocalibration_test src/ondevice_tests/fork_autocalibration_test.cpp)
    dai_set_test_labels(fork_autocalibration_test ondevice rvc2 poe rvc4 ci nousb)
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_ENABLE_DEVICE_FW AND DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW AND DEPTHAI_BINARIES_RESOURCE_COMPILE)  # the tests read RssAnon from /proc/self/status
    dai_add_test(firmware_memory_test src/onhost_tests/utility/firmware_memory_test.cpp)
    dai_set_test_labels(firmware_memory_test onhost ci)
    dai_add_test(firmware_memory_device_test src/ondevice_tests/firmware_memory_test.cpp)
    dai_set_test_labels(firmware_memory_device_test ondevice rvc2_all ci)
endif()

if(DEPTHAI_ENABLE_CURL AND NOT WIN32)
    add_executable(telemetry_exit_test_child src/onhost_tests/utility/telemetry_exit_test_child.cpp)
    add_default_flags(telemetry_exit_test_child LEAN)
    target_link_libraries(telemetry_exit_test_child PRIVATE ${PROJECT_NAME}::core)
    dai_add_test(telemetry_exit_test src/onhost_tests/utility/telemetry_exit_test.cpp)
    target_compile_definitions(telemetry_exit_test PRIVATE DEPTHAI_TELEMETRY_EXIT_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_exit_test_child>")
    add_dependencies(telemetry_exit_test telemetry_exit_test_child)
    dai_set_test_labels(telemetry_exit_test onhost ci nowindows)
endif()

dai_add_test(archive_util_test src/onhost_tests/utility/archive_util_test.cpp)
target_include_directories(archive_util_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(archive_util_test PRIVATE LibArchive::LibArchive)
dai_set_test_labels(archive_util_test onhost ci)

dai_add_test(imu_failure_telemetry_test src/onhost_tests/utility/imu_failure_telemetry_test.cpp)
dai_set_test_labels(imu_failure_telemetry_test onhost ci)

# Circular buffer test
dai_add_test(circular_buffer_test src/onhost_tests/utility/circular_buffer_test.cpp)
dai_set_test_labels(circular_buffer_test onhost ci)

# EventsManager test
if(DEPTHAI_ENABLE_EVENTS_MANAGER)
    dai_add_test(events_manager_test src/onhost_tests/utility/events_manager_test.cpp)
    # The fake events service uses the generated protobuf message types.
    target_link_libraries(events_manager_test PRIVATE httplib::httplib messages)
    dai_set_test_labels(events_manager_test onhost ci)
endif()

# Pipeline debugging tests
dai_add_test(pipeline_debugging_host_test src/onhost_tests/pipeline_debugging_host_test.cpp)
dai_set_test_labels(pipeline_debugging_host_test onhost ci)

# Datatype tests
dai_add_test(nndata_test src/onhost_tests/pipeline/datatype/nndata_test.cpp)
dai_set_test_labels(nndata_test onhost ci)

dai_add_test(transform_data_test src/onhost_tests/pipeline/datatype/transform_data_test.cpp)
dai_set_test_labels(transform_data_test onhost ci)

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

# EncodedFrame tests
dai_add_test(encoded_frame_type_test src/onhost_tests/pipeline/datatype/encoded_frame_type_test.cpp)
dai_set_test_labels(encoded_frame_type_test onhost ci)

# ToF configuration transport tests
dai_add_test(tofconfig_device_test src/ondevice_tests/tofconfig_device_test.cpp)
dai_set_test_labels(tofconfig_device_test ondevice rvc2_all rvc4 ci)

# Thermal configuration transport tests; no thermal camera needed
dai_add_test(thermalconfig_device_test src/ondevice_tests/thermalconfig_device_test.cpp)
dai_set_test_labels(thermalconfig_device_test ondevice rvc2_all rvc4 ci)

#ImageManipConfig tests
dai_add_test(image_manip_config_test src/onhost_tests/pipeline/datatype/image_manip_config_test.cpp)
dai_set_test_labels(image_manip_config_test onhost ci)

#CameraControl tests
dai_add_test(camera_control_test src/onhost_tests/pipeline/datatype/camera_control_test.cpp)
dai_set_test_labels(camera_control_test onhost ci)
dai_add_test(camera_control_device_test src/ondevice_tests/camera_control_device_test.cpp)
dai_set_test_labels(camera_control_device_test ondevice rvc2_all rvc4 ci)

if(DEPTHAI_HAS_APRIL_TAG)
    dai_add_test(apriltag_node_test src/onhost_tests/pipeline/node/apriltag_node_test.cpp)
    dai_set_test_labels(apriltag_node_test onhost ci)
endif()

dai_add_test(initial_config_thread_test src/onhost_tests/pipeline/node/initial_config_thread_test.cpp)
dai_set_test_labels(initial_config_thread_test onhost ci)

dai_add_test(spatial_detection_network_config_test src/onhost_tests/pipeline/node/spatial_detection_network_config_test.cpp)
dai_set_test_labels(spatial_detection_network_config_test onhost ci)

# PointCloudData / PointCloudConfig / PointCloudProperties datatype tests
dai_add_test(pointclouddata_test src/onhost_tests/pipeline/datatype/pointclouddata_test.cpp)
dai_set_test_labels(pointclouddata_test onhost ci)

# SystemInformationRVC4 serialization compatibility
dai_add_test(systeminformationrvc4_test src/onhost_tests/pipeline/datatype/systeminformationrvc4_test.cpp)
dai_set_test_labels(systeminformationrvc4_test onhost ci)

# PointCloud node tests
dai_add_test(point_cloud_test src/onhost_tests/point_cloud_test.cpp)
dai_set_test_labels(point_cloud_test onhost ci)

# PointCloud node multi-stream (merged) tests
dai_add_test(point_cloud_multi_stream_test src/onhost_tests/pipeline/node/point_cloud_multi_stream_test.cpp)
dai_set_test_labels(point_cloud_multi_stream_test onhost ci)

# RGBD node tests with synthetic frames
dai_add_test(rgbd_host_test src/onhost_tests/pipeline/node/rgbd_node_test.cpp)
dai_set_test_labels(rgbd_host_test onhost ci)

# Model zoo settings tests (also valid without libcurl)
dai_add_test(model_zoo_settings_test src/onhost_tests/model_zoo_settings_test.cpp)
dai_set_test_labels(model_zoo_settings_test onhost ci)
if(DEPTHAI_ENABLE_CURL)
    dai_add_test(model_zoo_download_test src/onhost_tests/model_zoo_download_test.cpp)
    target_link_libraries(model_zoo_download_test PRIVATE httplib::httplib)
    dai_set_test_labels(model_zoo_download_test onhost ci)
    set_property(TEST model_zoo_download_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_ZOO_INTERNET_CHECK_TIMEOUT=10000")
    set_tests_properties(model_zoo_download_test PROPERTIES FAIL_REGULAR_EXPRESSION "\\[warning\\]")
endif()

# Model description tests
dai_add_test(model_slug_test src/onhost_tests/model_slug_test.cpp)
dai_set_test_labels(model_slug_test onhost ci)

# GPUStereo node tests
dai_add_test(gpu_stereo_node_test src/onhost_tests/pipeline/node/gpu_stereo_node_test.cpp)
dai_set_test_labels(gpu_stereo_node_test onhost ci)

# Rectification node tests (the on-device ones are rectification_node_test)
dai_add_test(rectification_host_test src/onhost_tests/pipeline/node/rectification_node_test.cpp)
dai_set_test_labels(rectification_host_test onhost ci)

# ImageManip colormap on the host node
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(image_manip_colormap_test src/onhost_tests/pipeline/node/image_manip_colormap_test.cpp)
    dai_set_test_labels(image_manip_colormap_test onhost ci)

    dai_add_test(image_filters_test src/onhost_tests/pipeline/node/image_filters_test.cpp)
    dai_set_test_labels(image_filters_test onhost ci)
endif()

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
    dai_add_test(fixed_blender_test src/onhost_tests/pipeline/utilities/fixed_blender_test.cpp)
    dai_set_test_labels(fixed_blender_test onhost ci)
endif()

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(image_align_cpu_test src/onhost_tests/pipeline/utilities/image_align_cpu_test.cpp)
    dai_set_test_labels(image_align_cpu_test onhost ci)
endif()

# Remote connection tests
if(DEPTHAI_ENABLE_REMOTE_CONNECTION)
    dai_add_test(remote_connection_test src/onhost_tests/remote_connection_test.cpp)
    dai_set_test_labels(remote_connection_test onhost ci nowindows)
endif()
### On-device tests ###########################################################

# CBA EEPROM shared-bus regression
dai_add_test(cba_eeprom_access_test src/ondevice_tests/cba_eeprom_access_test.cpp)
dai_set_test_labels(cba_eeprom_access_test ondevice rvc2 usb ci cba_eeprom noreplayci)

# Sustained device load test (nightly only)
dai_add_test(stress_test src/ondevice_tests/stress_test.cpp)
dai_set_test_labels(stress_test ondevice rvc2_all rvc4 rvc4rgb ci_nightly noreplayci)
set_tests_properties(stress_test PROPERTIES TIMEOUT 600)

# Undistorted camera outputs on RVC4 use the camera buffers on the GPU without a copy
dai_add_test(rvc4_camera_undistortion_buffers_test src/ondevice_tests/rvc4_camera_undistortion_buffers_test.cpp)
dai_set_test_labels(rvc4_camera_undistortion_buffers_test ondevice rvc4 rvc4rgb ci noreplayci)  # Replayed frames come from the host and are uploaded

# Camera stream restart test
dai_add_test(camera_stream_restart_test src/ondevice_tests/camera_stream_restart_test.cpp)
dai_set_test_labels(camera_stream_restart_test ondevice rvc2_all rvc4 rvc4rgb ci noreplayci)  # Replay ignores camera stop/start controls

# DepthAI logging test
dai_add_test(logging_test src/ondevice_tests/logging_test.cpp)
dai_set_test_labels(logging_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

# Telemetry redirect test
dai_add_test(telemetry_test src/ondevice_tests/telemetry_test.cpp)
target_include_directories(telemetry_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_link_libraries(telemetry_test PRIVATE httplib::httplib)
target_compile_definitions(telemetry_test PRIVATE DEPTHAI_TELEMETRY_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_test_child>")
add_dependencies(telemetry_test telemetry_test_child)
dai_set_test_labels(telemetry_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci noreplayci)  # A replayed camera starts no sensor, so no sensor-mode event

# Telemetry redirect test across multiple devices
dai_add_test(telemetry_multi_device_test src/ondevice_tests/telemetry_multi_device_test.cpp)
target_include_directories(telemetry_multi_device_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_link_libraries(telemetry_multi_device_test PRIVATE httplib::httplib)
target_compile_definitions(telemetry_multi_device_test PRIVATE
    DEPTHAI_TELEMETRY_MULTI_DEVICE_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_multi_device_test_child>")
add_dependencies(telemetry_multi_device_test telemetry_multi_device_test_child)
dai_set_test_labels(telemetry_multi_device_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb)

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
dai_set_test_labels(vpp_test ondevice rvc4 ci)

if(DEPTHAI_HAVE_BASALT_SUPPORT)
    # IMU-rate pose propagation of BasaltVIO
    dai_add_test(imu_propagation_test src/onhost_tests/basalt/imu_propagation_test.cpp)
    target_link_libraries(imu_propagation_test PRIVATE ${THIRDPARTY_BASALT_LIBRARIES})
    dai_set_test_labels(imu_propagation_test onhost ci)
    # BasaltVIO start-up: intrinsics, start-up errors. Not in CI (label vio): ctest -L vio
    dai_add_test(basalt_vio_test src/ondevice_tests/pipeline/node/basalt_vio_test.cpp)
    if(NOT DEPTHAI_MERGED_TARGET)
        target_link_libraries(basalt_vio_test PRIVATE ${PROJECT_NAME}::${TARGET_BASALT_ALIAS})
    endif()
    dai_set_test_labels(basalt_vio_test ondevice rvc2 rvc4 vio)
endif()

# VIO regression tests. No CI job selects the `vio` label (CI runs `ci` and `ci_nightly`).
# Run them by hand: ctest -L vio
if(DEPTHAI_HAVE_BASALT_SUPPORT AND DEPTHAI_HAVE_RTABMAP_SUPPORT)
    dai_add_test(vio_regression_test src/ondevice_tests/pipeline/node/vio_regression_test.cpp)
    if(NOT DEPTHAI_MERGED_TARGET)
        target_link_libraries(vio_regression_test PRIVATE ${PROJECT_NAME}::${TARGET_BASALT_ALIAS} ${PROJECT_NAME}::${TARGET_RTABMAP_ALIAS})
    endif()
    dai_set_test_labels(vio_regression_test ondevice rvc2 rvc4 vio)
endif()

if(DEPTHAI_HAVE_BASALT_SUPPORT AND DEPTHAI_HAVE_RTABMAP_SUPPORT)
    # Source compatibility of the VIO and SLAM API
    dai_add_test(vio_api_compat_test src/onhost_tests/basalt/vio_api_compat_test.cpp)
    if(NOT DEPTHAI_MERGED_TARGET)
        target_link_libraries(vio_api_compat_test PRIVATE ${PROJECT_NAME}::${TARGET_BASALT_ALIAS} ${PROJECT_NAME}::${TARGET_RTABMAP_ALIAS})
    endif()
    dai_set_test_labels(vio_api_compat_test onhost ci)
    # BasaltVIO and RTABMapSLAM on a synthetic scene
    dai_add_test(vio_slam_host_test src/onhost_tests/basalt/vio_slam_host_test.cpp)
    if(NOT DEPTHAI_MERGED_TARGET)
        target_link_libraries(vio_slam_host_test PRIVATE ${PROJECT_NAME}::${TARGET_BASALT_ALIAS} ${PROJECT_NAME}::${TARGET_RTABMAP_ALIAS})
    endif()
    target_link_libraries(vio_slam_host_test PRIVATE ${OpenCV_LIBS})
    dai_set_test_labels(vio_slam_host_test onhost ci)
endif()

# GPUStereo node (device execution) test
dai_add_test(gpu_stereo_device_test src/ondevice_tests/gpu_stereo_node_test.cpp)
dai_set_test_labels(gpu_stereo_device_test ondevice rvc4 ci)

# Dynamic calibration tests
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(dynamic_calibration_test src/ondevice_tests/dynamic_calibration_test.cpp)
    dai_set_test_labels(dynamic_calibration_test ondevice rvc2_all rvc4 ci)
    set_tests_properties(dynamic_calibration_test PROPERTIES FAIL_REGULAR_EXPRESSION "could not read the device name")
    target_compile_definitions(
        dynamic_calibration_test
        PRIVATE RECORDING_PATH="${dynamic_calibration_test_data}"
                HOLISTIC_RECORDING_PATH="${holistic_recording}"
    )
endif()

dai_add_test(dynamic_calibration_onhost_test src/onhost_tests/dynamic_calibration_test.cpp)
dai_set_test_labels(dynamic_calibration_onhost_test onhost)

if(DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    dai_add_test(auto_calibration_queue_test src/onhost_tests/auto_calibration_queue_test.cpp)
    dai_set_test_labels(auto_calibration_queue_test onhost ci)

    dai_add_test(world_constraints_test src/onhost_tests/world_constraints_test.cpp)
    target_link_libraries(world_constraints_test PRIVATE dynamic_calibration_imported)
    # The reconstruction is compiled into depthai::core only when OpenCV is part of it, the same condition as in the main CMakeLists.
    if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)
        target_compile_definitions(world_constraints_test PRIVATE DEPTHAI_TEST_WORLD_CONSTRAINTS_RECONSTRUCTION)
    endif()
    dai_set_test_labels(world_constraints_test onhost ci)

    # Synthetic stereo images through the pinned calibration library: a pose that puts the scene behind the cameras is refused.
    dai_add_test(dynamic_calibration_cheirality_test src/onhost_tests/dynamic_calibration_cheirality_test.cpp)
    target_link_libraries(dynamic_calibration_cheirality_test PRIVATE dynamic_calibration_imported)
    dai_set_test_labels(dynamic_calibration_cheirality_test onhost ci)

    # Conversion of depthai calibration data to the calibration library's handles.
    dai_add_test(dynamic_calibration_utils_test src/onhost_tests/dynamic_calibration_utils_test.cpp)
    target_link_libraries(dynamic_calibration_utils_test PRIVATE dynamic_calibration_imported)
    dai_set_test_labels(dynamic_calibration_utils_test onhost ci)

    dai_add_test(dynamic_calibration_distortion_refinement_test src/onhost_tests/dynamic_calibration_distortion_refinement_test.cpp)
    target_link_libraries(dynamic_calibration_distortion_refinement_test PRIVATE dynamic_calibration_imported)
    dai_set_test_labels(dynamic_calibration_distortion_refinement_test onhost ci)
endif()

dai_add_test(flash_eeprom_fields_test src/ondevice_tests/flash_eeprom_fields_test.cpp)
dai_set_test_labels(flash_eeprom_fields_test ondevice rvc2_all rvc4 ci_nightly)

# Neural network test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(neural_network_test src/ondevice_tests/neural_network_test.cpp)
    target_compile_definitions(neural_network_test PRIVATE BLOB_PATH="${mobilenet_blob}")
    dai_set_test_labels(neural_network_test ondevice rvc2_all ci)
endif()

dai_add_test(spatial_location_calculator_test src/ondevice_tests/pipeline/node/spatial_location_calculator_test.cpp)
dai_set_test_labels(spatial_location_calculator_test ondevice rvc2_all rvc4 ci)

# Color camera test
dai_add_test(color_camera_node_test src/ondevice_tests/color_camera_node_test.cpp)
dai_set_test_labels(color_camera_node_test ondevice rvc2_all ci noreplayci)

# Pipeline test
dai_add_test(pipeline_test src/ondevice_tests/pipeline_test.cpp)
dai_set_test_labels(pipeline_test ondevice rvc2_all ci)

# Pipeline debugging tests
dai_add_test(pipeline_debugging_rvc4_test src/ondevice_tests/pipeline_debugging_rvc4_test.cpp)
dai_set_test_labels(pipeline_debugging_rvc4_test rvc4 ci)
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

# DeviceBootloader user bootloader check (read-only)
dai_add_test(bootloader_user_test src/ondevice_tests/bootloader_user_test.cpp)
dai_set_test_labels(bootloader_user_test ondevice rvc2_all ci)

# Device ID test
dai_add_test(device_id_test src/ondevice_tests/device_id_test.cpp)
dai_set_test_labels(device_id_test ondevice rvc2_all rvc4 ci)

# Device Properties test
dai_add_test(device_properties_test src/ondevice_tests/device_properties_test.cpp)
dai_set_test_labels(device_properties_test ondevice rvc2_all rvc4 ci)

# DeviceBootloader DEPTHAI_WATCHDOG handling (read-only)
dai_add_test(bootloader_watchdog_env_test src/ondevice_tests/bootloader_watchdog_env_test.cpp)
dai_set_test_labels(bootloader_watchdog_env_test ondevice rvc2 usb ci)
dai_add_test(bootloader_watchdog_disabled_test src/ondevice_tests/bootloader_watchdog_disabled_test.cpp)  # Own process: getEnvAs caches DEPTHAI_WATCHDOG
dai_set_test_labels(bootloader_watchdog_disabled_test ondevice rvc2 usb ci)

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
dai_set_test_labels(encoded_frame_test ondevice rvc2_all rvc4 rvc4rgb ci)

# MessageGroup tests
dai_add_test(message_group_test src/ondevice_tests/message_group_test.cpp CXX_STANDARD 17)
dai_set_test_labels(message_group_test ondevice rvc2_all rvc4 ci noreplayrvc2poe)

# Standalone rectification on RVC2 and RVC4.
dai_add_test(rectification_node_test src/ondevice_tests/rectification_node_test.cpp)
dai_set_test_labels(rectification_node_test ondevice rvc2_all rvc4 ci)

# Pointcloud test
dai_add_test(pointcloud_test src/ondevice_tests/pointcloud_test.cpp)
dai_set_test_labels(pointcloud_test ondevice rvc2_all rvc4 ci)
dai_add_test(pointcloudconfig_device_test src/ondevice_tests/pointcloudconfig_device_test.cpp)
dai_set_test_labels(pointcloudconfig_device_test ondevice rvc2_all rvc4 ci)
dai_add_test(pointcloud_gpu_test src/ondevice_tests/pointcloud_gpu_test.cpp)
dai_set_test_labels(pointcloud_gpu_test ondevice rvc4)
dai_add_test(pointcloud_multi_stream_device_test src/ondevice_tests/pointcloud_multi_stream_device_test.cpp)
dai_set_test_labels(pointcloud_multi_stream_device_test ondevice rvc4 rvc4ffc ci)
dai_add_test(pointcloud_stop_test src/ondevice_tests/pointcloud_stop_test.cpp)
dai_set_test_labels(pointcloud_stop_test ondevice rvc2_all rvc4 ci)
set_tests_properties(pointcloud_stop_test PROPERTIES FAIL_REGULAR_EXPRESSION "Node threw exception")

# RGBD test
dai_add_test(rgbd_test src/ondevice_tests/rgbd_test.cpp)
dai_set_test_labels(rgbd_test ondevice rvc2_all rvc4 ci noreplayrvc2poe)

# Input/Output naming test
dai_add_test(input_output_naming_test src/ondevice_tests/input_output_naming_test.cpp)
dai_set_test_labels(input_output_naming_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

# Resolutions test
dai_add_test(resolutions_test src/ondevice_tests/resolutions_test.cpp)
dai_set_test_labels(resolutions_test ondevice) # TODO(jakob) Make the test runnable in CI

# Production network config test
dai_add_test(production_network_config_test src/ondevice_tests/production_network_config_test.cpp)
dai_set_test_labels(production_network_config_test ondevice rvc2 poe ci noreplayci nousb)

dai_add_test(board_config_serialization_test src/onhost_tests/board_config_serialization_test.cpp)
dai_set_test_labels(board_config_serialization_test onhost ci)

# Odometry and BasaltVIOProperties round trips, which need neither Basalt nor RTAB-Map
dai_add_test(vio_serialization_test src/onhost_tests/vio_serialization_test.cpp)
dai_set_test_labels(vio_serialization_test onhost ci)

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
dai_set_test_labels(gpu_availability_test ondevice rvc4 rvc4ffc)

# Subnode test
dai_add_test(subnode_test src/ondevice_tests/pipeline/subnode_test.cpp)
dai_set_test_labels(subnode_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

dai_add_test(depth_node_test src/ondevice_tests/pipeline/node/depth_node_test.cpp)
dai_set_test_labels(depth_node_test ondevice rvc2_all rvc4 ci noreplayrvc2poe)

# Depth algorithm selection (on-device)
dai_add_test(depth_algorithm_selection_test src/ondevice_tests/pipeline/node/depth_algorithm_selection_test.cpp)
dai_set_test_labels(depth_algorithm_selection_test ondevice rvc2_all rvc4 ci)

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

# Synthetic DetectionParser runtime tests do not require model downloads.
if(DEPTHAI_XTENSOR_SUPPORT)
    dai_add_test(detection_parser_runtime_test src/onhost_tests/detection_parser_runtime_test.cpp)
    dai_set_test_labels(detection_parser_runtime_test onhost ci)
    if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)  # segmentationDecode is compiled into depthai::core only when OpenCV is merged into it
        dai_add_test(detection_parser_segmentation_test src/onhost_tests/detection_parser_segmentation_test.cpp)
        dai_set_test_labels(detection_parser_segmentation_test onhost ci)
    endif()
    dai_add_test(detection_parser_runtime_device_test src/onhost_tests/detection_parser_runtime_test.cpp)
    target_compile_definitions(detection_parser_runtime_device_test PRIVATE DETECTION_PARSER_TEST_DEVICE)
    dai_set_test_labels(detection_parser_runtime_device_test ondevice rvc2_all rvc4 rvc4ffc ci)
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
    dai_set_test_labels(detection_parser_test ondevice rvc4 rvc4ffc ci)
endif()

# SegmentationParser test
dai_add_test(segmentation_parser_test src/ondevice_tests/pipeline/node/segmentation_parser_test.cpp)
dai_set_test_labels(segmentation_parser_test ondevice rvc4 rvc4ffc ci)

# Spatial detection network test
dai_add_test(spatial_detection_network_test src/ondevice_tests/pipeline/node/spatial_detection_network_test.cpp)
dai_set_test_labels(spatial_detection_network_test ondevice rvc2_all rvc4 ci noreplayrvc2)

dai_add_test(neural_network_nnarchive_behavior_test src/ondevice_tests/pipeline/node/neural_network_nnarchive_behavior_test.cpp)
target_link_libraries(neural_network_nnarchive_behavior_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
dai_set_test_labels(neural_network_nnarchive_behavior_test ondevice rvc4 ci)

# NeuralNetwork UDO test
dai_add_test(neural_network_udo_test src/ondevice_tests/pipeline/node/neural_network_udo_test.cpp)
target_link_libraries(neural_network_udo_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
dai_set_test_labels(neural_network_udo_test ondevice rvc4 rvc4ffc ci)

dai_add_test(neural_network_strided_input_test src/ondevice_tests/pipeline/node/neural_network_strided_input_test.cpp)
dai_set_test_labels(neural_network_strided_input_test ondevice rvc4 ci)

# NeuralNetwork node test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(neural_network_node_test src/ondevice_tests/pipeline/node/neural_network_node_test.cpp)
    target_compile_definitions(neural_network_node_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(neural_network_node_test ondevice rvc2_all rvc4 ci noreplayci)
endif()

if(DEPTHAI_XTENSOR_SUPPORT)
    dai_add_test(neural_network_rvc4_test src/ondevice_tests/pipeline/node/neural_network_rvc4_test.cpp)
    dai_set_test_labels(neural_network_rvc4_test ondevice rvc4 ci)
endif()

# ImgTransformations tests
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(img_transformation_test src/ondevice_tests/img_transformation_test.cpp CXX_STANDARD 17)
    dai_test_uses_mcap(img_transformation_test)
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
dai_set_test_labels(regression_message_group_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

# A killed PoE host must not leave queued system logs refreshing the watchdog, and the device must open by name right
# after the exit, while it still answers as booted.
dai_add_test(tcp_host_disconnect_test src/ondevice_tests/regression/tcp_host_disconnect.cpp)
target_include_directories(tcp_host_disconnect_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_compile_definitions(tcp_host_disconnect_test PRIVATE DEPTHAI_TCP_DISCONNECT_TEST_CHILD_PATH="$<TARGET_FILE:tcp_host_disconnect_test_child>")
add_dependencies(tcp_host_disconnect_test tcp_host_disconnect_test_child)
dai_set_test_labels(tcp_host_disconnect_test ondevice rvc2 poe ci noreplayci)
set_tests_properties(tcp_host_disconnect_test PROPERTIES TIMEOUT 240)
# The default search time, not the 30 s of test_env: the reopen right after the host exit must work without configuration.
set_property(TEST tcp_host_disconnect_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_SEARCH_TIMEOUT=10000")

# The same for an RVC4, whose gate reports the old session for a few seconds after the host dies.
dai_add_test(tcp_host_disconnect_rvc4_test src/ondevice_tests/regression/tcp_host_disconnect_rvc4.cpp)
target_include_directories(tcp_host_disconnect_rvc4_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_compile_definitions(tcp_host_disconnect_rvc4_test PRIVATE DEPTHAI_TCP_DISCONNECT_TEST_CHILD_PATH="$<TARGET_FILE:tcp_host_disconnect_test_child>")
add_dependencies(tcp_host_disconnect_rvc4_test tcp_host_disconnect_test_child)
dai_set_test_labels(tcp_host_disconnect_rvc4_test ondevice rvc4 rvc4ffc ci noreplayci nousb)
set_tests_properties(tcp_host_disconnect_rvc4_test PROPERTIES TIMEOUT 150)
set_property(TEST tcp_host_disconnect_rvc4_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_SEARCH_TIMEOUT=10000")

dai_add_test(regression_boot_test src/ondevice_tests/regression/boot.cpp)
dai_set_test_labels(regression_boot_test ondevice rvc2 rvc4 rvc4ffc usb ci noreplayci)

# Sync test
dai_add_test(sync_test src/ondevice_tests/pipeline/node/sync_test.cpp)
dai_set_test_labels(sync_test ondevice rvc2_all rvc4 ci)

# Sync runtime config (SyncConfig on inputConfig): the same source runs the node on the host and on the device
dai_add_test(sync_config_test src/ondevice_tests/pipeline/node/sync_config_test.cpp)
dai_set_test_labels(sync_config_test onhost ci)
dai_add_test(sync_config_device_test src/ondevice_tests/pipeline/node/sync_config_test.cpp)
target_compile_definitions(sync_config_device_test PRIVATE SYNC_CONFIG_TEST_DEVICE)
dai_set_test_labels(sync_config_device_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)  # No cameras: synthetic buffers only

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
dai_set_test_labels(bridge_large_messages ondevice rvc4 rvc4ffc rvc4rgb ci)
# ImageAlign test
dai_add_test(image_align_node_test src/ondevice_tests/image_align_node_test.cpp)
target_include_directories(image_align_node_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
dai_set_test_labels(image_align_node_test ondevice rvc2_all rvc4 ci noreplayrvc2poe)
dai_add_test(image_align_rvc4_test src/ondevice_tests/image_align_rvc4_test.cpp)
dai_set_test_labels(image_align_rvc4_test ondevice rvc4 ci)
# Serialization and depth-helper cases need no OpenCV; host pipeline runs and the fused CPU helpers do.
set(image_align_host_test_filter "ImageAlign axial depth*,ImageAlign backend preferences*")
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    string(PREPEND image_align_host_test_filter
           "ImageAlign synthetic depth comparison across host backend preferences,ImageAlign synthetic 3D point projections on host,Align synthetic 3D point projections on host,ImageAlign refreshes stride and static-depth caches on host,ImageAlign keeps the colors of NV12 and YUV420p images on host,Align rebuilds depth maps after a non-frame message changes the transformation on host,Fused ImageAlign*,")
endif()
add_test(NAME image_align_host_test COMMAND image_align_node_test "${image_align_host_test_filter}")
set_tests_properties(image_align_host_test PROPERTIES LABELS "onhost;ci" ENVIRONMENT "${test_env}")

# MDK hardware warp regression tests (camera-independent synthetic frames)
dai_add_test(warp_node_test src/ondevice_tests/warp_node_test.cpp)
dai_set_test_labels(warp_node_test ondevice rvc2_all ci noreplayci)
dai_add_test(warp_node_interpolation_test src/ondevice_tests/warp_node_interpolation_test.cpp)
dai_set_test_labels(warp_node_interpolation_test ondevice rvc2_all rvc4 ci noreplayci)

# Align test
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(align_group_test src/onhost_tests/align_group_test.cpp)
    dai_set_test_labels(align_group_test onhost ci)
endif()
dai_add_test(align_node_test src/ondevice_tests/align_node_test.cpp)
dai_set_test_labels(align_node_test ondevice rvc4 ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    # Shared ImageAlign/Align bounds checks and synthetic rotated depth coverage.
    dai_add_test(align_node_onhost_test src/onhost_tests/align_node_onhost_test.cpp)
    target_include_directories(align_node_onhost_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../src)
    dai_set_test_labels(align_node_onhost_test onhost ci)
    dai_add_test(align_node_rvc4_test src/ondevice_tests/align_node_rvc4_test.cpp)
    dai_set_test_labels(align_node_rvc4_test ondevice rvc4 ci)  # RVC2 runs Align on the host
endif()

# Align device execution test (device-side Align is only available on RVC4)
dai_add_test(align_node_device_test src/ondevice_tests/align_node_device_test.cpp)
dai_set_test_labels(align_node_device_test ondevice rvc4 ci)

# Common Script node test
dai_add_test(script_node_test src/ondevice_tests/script_node_test.cpp)
dai_set_test_labels(script_node_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

# RVC4 specific Script node test
dai_add_test(script_node_rvc4_test src/ondevice_tests/script_node_rvc4_test.cpp)
dai_set_test_labels(script_node_rvc4_test ondevice rvc4 rvc4ffc rvc4rgb ci)

# StereoDepth test
dai_add_test(stereo_depth_node_test src/ondevice_tests/stereo_depth_node_test.cpp)
dai_set_test_labels(stereo_depth_node_test ondevice rvc2_all rvc4 ci)

# Pixel geometry regression: synthetic inputs through on-device stereo and alignment.
dai_add_test(stereo_depth_alignment_test src/ondevice_tests/stereo_depth_alignment_test.cpp)
dai_set_test_labels(stereo_depth_alignment_test ondevice rvc2_all rvc4 ci noreplayci)  # A replayed camera starts no sensor to flip

# Distortion refinement math and CalibrationHandler API
dai_add_test(distortion_refinement_test src/onhost_tests/distortion_refinement_test.cpp)
dai_set_test_labels(distortion_refinement_test onhost ci)
dai_add_test(distortion_refinement_device_test src/ondevice_tests/distortion_refinement_device_test.cpp)
dai_set_test_labels(distortion_refinement_device_test ondevice rvc2_all rvc4 ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rectification_distortion_refinement_test src/onhost_tests/rectification_distortion_refinement_test.cpp)
    dai_set_test_labels(rectification_distortion_refinement_test onhost ci)
endif()

# GPU undistortion mesh of the RVC4 ImageManip, built from the firmware sources
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rvc4_undistort_mesh_test src/onhost_tests/rvc4_undistort_mesh_test.cpp)
    target_include_directories(rvc4_undistort_mesh_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(rvc4_undistort_mesh_test onhost ci)
endif()

# Pipeline-wide distortion refinement in StereoDepth, and the start-up checks of the switch
dai_add_test(stereo_depth_distortion_refinement_test src/ondevice_tests/stereo_depth_distortion_refinement_test.cpp)
dai_set_test_labels(stereo_depth_distortion_refinement_test ondevice rvc2_all rvc4 ci)
dai_add_test(camera_distortion_refinement_test src/ondevice_tests/camera_distortion_refinement_test.cpp)
dai_set_test_labels(camera_distortion_refinement_test ondevice rvc2_all rvc4 ci noreplayci)

# RVC4 firmware distortion refinement store (POSIX), on a temporary directory.
if(NOT WIN32)
    dai_add_test(distortion_refinement_store_test src/onhost_tests/distortion_refinement_store_test.cpp)
    target_sources(distortion_refinement_store_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/DistortionRefinementStore.cpp)
    target_include_directories(distortion_refinement_store_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(distortion_refinement_store_test onhost ci nowindows)
endif()

dai_add_test(stereo_depth_with_network_test src/ondevice_tests/stereo_depth_with_network_test.cpp)
dai_set_test_labels(stereo_depth_with_network_test ondevice rvc2_all rvc4 ci)

# Shared color-conversion implementation, including RVC4's CPU fallback.
dai_add_test(image_manip_mono_color_test src/onhost_tests/image_manip_mono_color_test.cpp)
dai_set_test_labels(image_manip_mono_color_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(image_manip_regression_test src/onhost_tests/image_manip_regression_test.cpp)
    dai_set_test_labels(image_manip_regression_test onhost ci)

    dai_add_test(image_manip_undistort_crop_test src/onhost_tests/image_manip_undistort_crop_test.cpp)
    dai_set_test_labels(image_manip_undistort_crop_test onhost ci)
endif()

# ImageManip test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(image_manip_node_test src/ondevice_tests/pipeline/node/image_manip_test.cpp)
    target_compile_definitions(image_manip_node_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(image_manip_node_test ondevice rvc2_all rvc4 rvc4rgb ci)

    dai_add_test(image_manip_optimization_test src/ondevice_tests/pipeline/node/image_manip_optimization_test.cpp)
    target_compile_definitions(image_manip_optimization_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(image_manip_optimization_test ondevice rvc4 rvc4rgb ci)
endif()

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(imgframe_host_frames_test src/ondevice_tests/imgframe_host_frames_test.cpp)
    dai_set_test_labels(imgframe_host_frames_test ondevice rvc2_all rvc4 ci)
endif()

# Benchmark tests
dai_add_test(benchmark_test src/ondevice_tests/pipeline/node/benchmark_test.cpp)
dai_set_test_labels(benchmark_test ondevice rvc2_all rvc4 rvc4rgb ci noreplayci)

# SystemLogger test
dai_add_test(system_logger_test src/ondevice_tests/pipeline/node/system_logger_test.cpp)
dai_set_test_labels(system_logger_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

# Manual focus test
dai_add_test(manual_focus_test src/ondevice_tests/manual_focus_test.cpp)
dai_set_test_labels(manual_focus_test rvc2_all rvc4 rvc4ffc rvc4rgb ci noreplayci)

# IMU tests
dai_add_test(imu_test src/ondevice_tests/pipeline/node/imu_test.cpp)
dai_set_test_labels(imu_test ondevice rvc4 rvc4rgb ci noreplayci) # Many RVC2 devices do not have an IMU which supports the whole test suite; replayed IMU data skips the runtime calibration
dai_add_test(connected_imu_test src/ondevice_tests/connected_imu_test.cpp)
dai_set_test_labels(connected_imu_test ondevice rvc2_all rvc4 ci)
if(DEPTHAI_FETCH_ARTIFACTS)
    target_compile_definitions(connected_imu_test PRIVATE HOLISTIC_RECORDING_PATH="${holistic_recording}")
endif()
dai_add_test(imu_camera_startup_test src/ondevice_tests/pipeline/node/imu_camera_startup_test.cpp)
dai_set_test_labels(imu_camera_startup_test ondevice rvc2_all ci noreplayci) # Skips on devices without an IMU; replay has no IMU startup
set_tests_properties(imu_camera_startup_test PROPERTIES TIMEOUT 600)

# ObjectTracker tests
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(object_tracker_host_test src/onhost_tests/pipeline/node/object_tracker_test.cpp)
    target_include_directories(object_tracker_host_test PRIVATE ${PROJECT_SOURCE_DIR}/src ${PROJECT_SOURCE_DIR}/include/depthai)
    dai_set_test_labels(object_tracker_host_test onhost ci)

    dai_add_test(record_video_host_test src/onhost_tests/pipeline/node/record_video_test.cpp)
    dai_set_test_labels(record_video_host_test onhost ci)
endif()
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(object_tracker_test src/ondevice_tests/pipeline/node/object_tracker_test.cpp)
    dai_set_test_labels(object_tracker_test ondevice rvc2 rvc4 ci)
    target_compile_definitions(object_tracker_test PRIVATE VIDEO_PATH="${construction_vest}")
endif()

# Record & Replay tests
dai_add_test(device_rpc_test src/onhost_tests/device_rpc_test.cpp)
dai_set_test_labels(device_rpc_test onhost ci)
target_include_directories(device_rpc_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
if(DEPTHAI_ENABLE_MP4V2)
    dai_add_test(encoded_video_recorder_test src/onhost_tests/encoded_video_recorder_test.cpp)
    dai_set_test_labels(encoded_video_recorder_test onhost ci)
    target_include_directories(encoded_video_recorder_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
    target_link_libraries(encoded_video_recorder_test PRIVATE mp4v2::mp4v2)
endif()
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(record_replay_test src/ondevice_tests/pipeline/node/record_replay_test.cpp)
    dai_set_test_labels(record_replay_test ondevice rvc2_all rvc4 rvc4ffc) # TODO(Morato) add to CI once the test is stable
    target_compile_definitions(record_replay_test PRIVATE RECORDING_PATH="${recording_path}")
    dai_add_test(replay_test src/onhost_tests/replay_test.cpp)
    dai_test_uses_mcap(replay_test)
    dai_set_test_labels(replay_test onhost ci)
    target_compile_definitions(replay_test PRIVATE RECORDING_PATH="${recording_path}")
    target_include_directories(replay_test PRIVATE ${PROJECT_SOURCE_DIR}/src ${PROJECT_SOURCE_DIR}/include/depthai)
endif()

dai_add_test(replay_node_test src/onhost_tests/replay_node_test.cpp)
dai_set_test_labels(replay_node_test onhost ci)
target_include_directories(replay_node_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
if(NOT WIN32)
    add_executable(replay_node_test_child src/onhost_tests/replay_node_test_child.cpp)
    add_default_flags(replay_node_test_child LEAN)
    target_include_directories(replay_node_test_child PRIVATE ${PROJECT_SOURCE_DIR}/src)
    target_link_libraries(replay_node_test_child PRIVATE ${PROJECT_NAME}::core)
    target_compile_definitions(replay_node_test PRIVATE DEPTHAI_REPLAY_NODE_TEST_CHILD_PATH="$<TARGET_FILE:replay_node_test_child>")
    add_dependencies(replay_node_test replay_node_test_child)
endif()
dai_add_test(replay_pacing_test src/onhost_tests/replay_pacing_test.cpp)
dai_set_test_labels(replay_pacing_test onhost ci)
target_include_directories(replay_pacing_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(replay_node_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
dai_add_test(replay_archive_test src/onhost_tests/replay_archive_test.cpp)
dai_set_test_labels(replay_archive_test onhost ci)
target_include_directories(replay_archive_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(replay_archive_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    if(DEPTHAI_ENABLE_PROTOBUF)
        dai_add_test(replay_directory_device_test src/ondevice_tests/replay_directory_device_test.cpp)
        dai_set_test_labels(replay_directory_device_test ondevice rvc4)
        set_tests_properties(replay_directory_device_test PROPERTIES RESOURCE_LOCK device)
        target_include_directories(replay_directory_device_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
        dai_test_uses_mcap(replay_directory_device_test)
        target_link_libraries(replay_directory_device_test PRIVATE messages)
        dai_add_test(replay_completion_device_test src/ondevice_tests/replay_completion_device_test.cpp)
        dai_set_test_labels(replay_completion_device_test ondevice rvc4)
        set_tests_properties(replay_completion_device_test PROPERTIES RESOURCE_LOCK device)
        target_include_directories(replay_completion_device_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
        dai_test_uses_mcap(replay_completion_device_test)
        target_link_libraries(replay_completion_device_test PRIVATE messages)
        dai_add_test(replay_spec_quick_test src/ondevice_tests/replay_spec_quick_test.cpp)
        dai_set_test_labels(replay_spec_quick_test ondevice rvc4)
        set_tests_properties(replay_spec_quick_test PROPERTIES RESOURCE_LOCK device)
        target_include_directories(replay_spec_quick_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
        dai_test_uses_mcap(replay_spec_quick_test)
        target_link_libraries(replay_spec_quick_test PRIVATE messages LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
    endif()
endif()

if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_ENABLE_PROTOBUF)
    find_program(FFMPEG_EXECUTABLE ffmpeg)
    find_program(PYTHON3_EXECUTABLE python3)
    set(record_test_data "${CMAKE_CURRENT_BINARY_DIR}/record_test_data")
    set(replay_test_data "${CMAKE_CURRENT_BINARY_DIR}/replay_test_data")
    if(FFMPEG_EXECUTABLE AND PYTHON3_EXECUTABLE)
        execute_process(
            COMMAND ${PYTHON3_EXECUTABLE} -I -c "import cv2, numpy"
            RESULT_VARIABLE record_replay_python_deps
            OUTPUT_QUIET
            ERROR_QUIET)
        if(record_replay_python_deps EQUAL 0)
            add_custom_command(OUTPUT "${record_test_data}/.done"
                COMMAND ${PYTHON3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_record_test_data.py "${record_test_data}"
                DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_record_test_data.py)
            add_custom_target(record_test_data_gen DEPENDS "${record_test_data}/.done")
            add_custom_command(OUTPUT "${replay_test_data}/.done"
                COMMAND ${PYTHON3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_replay_test_data.py "${replay_test_data}"
                DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_replay_test_data.py)
            add_custom_target(replay_test_data_gen DEPENDS "${replay_test_data}/.done")
        endif()
    endif()

    dai_add_test(record_node_host_test src/onhost_tests/pipeline/node/record_node_host_test.cpp)
    dai_add_test(record_node_catalog_device_test src/ondevice_tests/pipeline/node/record_node_device_test.cpp)
    dai_add_test(replay_node_host_test src/onhost_tests/pipeline/node/replay_node_host_test.cpp)
    dai_add_test(replay_node_catalog_device_test src/ondevice_tests/pipeline/node/replay_node_device_test.cpp)
    dai_add_test(replay_prepare_timeout_device_test src/ondevice_tests/pipeline/node/replay_prepare_timeout_device_test.cpp)

    foreach(t record_node_host_test record_node_catalog_device_test)
        target_include_directories(${t} PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include/depthai ${CMAKE_CURRENT_SOURCE_DIR}/src/helpers)
        target_link_libraries(${t} PRIVATE messages)
        dai_test_uses_mcap(${t})
        target_compile_definitions(${t} PRIVATE RECORD_TEST_DATA="${record_test_data}")
        if(TARGET record_test_data_gen)
            add_dependencies(${t} record_test_data_gen)
            target_compile_definitions(${t} PRIVATE RECORD_TEST_DATA_AVAILABLE=1)
        endif()
    endforeach()
    foreach(t replay_node_host_test replay_node_catalog_device_test replay_prepare_timeout_device_test)
        target_include_directories(${t} PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include/depthai ${CMAKE_CURRENT_SOURCE_DIR}/src/helpers)
        target_link_libraries(${t} PRIVATE messages LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
        dai_test_uses_mcap(${t})
        target_compile_definitions(${t} PRIVATE REPLAY_TEST_DATA="${replay_test_data}")
        if(TARGET replay_test_data_gen)
            add_dependencies(${t} replay_test_data_gen)
            target_compile_definitions(${t} PRIVATE REPLAY_TEST_DATA_AVAILABLE=1)
        endif()
    endforeach()
    dai_set_test_labels(record_node_host_test onhost ci)
    dai_set_test_labels(record_node_catalog_device_test ondevice rvc4 ci noreplayci)
    dai_set_test_labels(replay_node_host_test onhost ci)
    dai_set_test_labels(replay_node_catalog_device_test ondevice rvc4 ci noreplayci)
    dai_set_test_labels(replay_prepare_timeout_device_test ondevice rvc4 ci noreplayci)
    set_tests_properties(record_node_catalog_device_test replay_node_catalog_device_test replay_prepare_timeout_device_test PROPERTIES RESOURCE_LOCK device)
endif()

# Camera tests
dai_add_test(camera_test src/ondevice_tests/pipeline/node/camera_test.cpp)
dai_set_test_labels(camera_test ondevice rvc2_all rvc4 ci noreplayci)

dai_add_test(camera_test_rvc4 src/ondevice_tests/pipeline/node/camera_test_rvc4.cpp)
dai_set_test_labels(camera_test_rvc4 ondevice rvc4 ci noreplayci)

dai_add_test(camera_sensor_geometry_test src/ondevice_tests/pipeline/node/camera_sensor_geometry_test.cpp)
dai_set_test_labels(camera_sensor_geometry_test ondevice rvc2_all ci noreplayci)
set_property(TEST camera_sensor_geometry_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_AUTOCALIBRATION=OFF")

dai_add_test(camera_orientation_transformation_test src/ondevice_tests/pipeline/node/camera_orientation_transformation_test.cpp)
dai_set_test_labels(camera_orientation_transformation_test ondevice rvc2_all ci noreplayci)
set_property(TEST camera_orientation_transformation_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_AUTOCALIBRATION=OFF")

# Extended sensor coverage is a nightly opt-in, sharing the same executable.
add_test(NAME camera_sensor_geometry_extended_test COMMAND camera_sensor_geometry_test)
dai_set_test_labels(camera_sensor_geometry_extended_test ondevice rvc2_all ci_nightly noreplayci)
set_tests_properties(camera_sensor_geometry_extended_test PROPERTIES
    ENVIRONMENT "${test_env};DEPTHAI_AUTOCALIBRATION=OFF;DEPTHAI_GEOMETRY_EXTENDED=1"
    SKIP_RETURN_CODE 4)

if(DEPTHAI_ENABLE_PROTOBUF AND DEPTHAI_OPENCV_SUPPORT)
    dai_add_test(camera_replay_geometry_test src/ondevice_tests/pipeline/node/camera_replay_geometry_test.cpp)
    dai_test_uses_mcap(camera_replay_geometry_test)
    dai_set_test_labels(camera_replay_geometry_test ondevice rvc2_all rvc4 ci noreplayci)
    target_include_directories(camera_replay_geometry_test PRIVATE ${PROJECT_SOURCE_DIR}/src ${PROJECT_SOURCE_DIR}/include/depthai)
    set_property(TEST camera_replay_geometry_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_AUTOCALIBRATION=OFF")
endif()

dai_add_test(camera_fps_config_test src/ondevice_tests/pipeline/node/camera_fps_config_test.cpp)
dai_set_test_labels(camera_fps_config_test ondevice rvc2_all rvc4 ci_nightly noreplayci)
set_property(TEST camera_fps_config_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_AUTOCALIBRATION=OFF")

# VideoEncoder test
if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(video_encoder_test src/ondevice_tests/video_encoder_test.cpp)
    dai_set_test_labels(video_encoder_test ondevice rvc2 usb rvc4 rvc4ffc rvc4rgb ci)
    target_compile_definitions(video_encoder_test PRIVATE VIDEO_PATH="${construction_vest}")
endif()

dai_add_test(video_encoder_latency_test src/ondevice_tests/video_encoder_latency_test.cpp)
dai_set_test_labels(video_encoder_latency_test ondevice rvc4 rvc4ffc rvc4rgb ci noreplayci)

# XLinkIn test
dai_add_test(xlink_test src/ondevice_tests/xlink_test.cpp)
dai_set_test_labels(xlink_test ondevice rvc2_all rvc4 rvc4rgb ci)
# RVC2: host messages larger than the LeonOS heap, and messages that fit in no device memory
dai_add_test(xlink_rx_memory_test src/ondevice_tests/xlink_rx_memory_test.cpp)
dai_set_test_labels(xlink_rx_memory_test ondevice rvc2_all ci)

# runtime_calibration_test test
dai_add_test(runtime_calibration_test src/ondevice_tests/runtime_calibration_test.cpp)
dai_set_test_labels(runtime_calibration_test ondevice rvc2_all rvc4 rvc4rgb ci)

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
dai_set_test_labels(neural_assisted_stereo_node_test ondevice rvc4 ci)

# Gate tests
dai_add_test(gate_node_test src/ondevice_tests/pipeline/node/gate_node_tests.cpp)
dai_set_test_labels(gate_node_test ondevice rvc4 rvc2_all ci noreplayci)

# AutoCalibration test
dai_add_test(auto_calibration_test src/ondevice_tests/pipeline/node/auto_calibration_test.cpp)
dai_set_test_labels(auto_calibration_test ondevice rvc4 rvc2_all ci)
dai_add_test(auto_calibration_stall_test src/ondevice_tests/pipeline/node/auto_calibration_stall_test.cpp)
dai_set_test_labels(auto_calibration_stall_test ondevice rvc4 rvc2_all ci noreplayci)  # replayed cameras bypass the ISP pool that this test drains

# Crashdump test
dai_add_test(crashdump_test src/ondevice_tests/crashdump_test.cpp)
dai_set_test_labels(crashdump_test ondevice rvc2_all rvc4 ci noreplayci)
# RVC2 PoE opened by name: close() after a crash and a failed reconnect
dai_add_test(device_close_after_failed_reconnect_test src/ondevice_tests/device_close_after_failed_reconnect_test.cpp)
dai_set_test_labels(device_close_after_failed_reconnect_test ondevice rvc2 poe ci noreplayci nousb)

set(FILTER_TEST_DIR src/onhost_tests/pipeline/node)
dai_add_test(img_detections_filter_helpers_test ${FILTER_TEST_DIR}/img_detections_filter_helpers_test.cpp)
dai_set_test_labels(img_detections_filter_helpers_test onhost ci)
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
dai_set_test_labels(img_detections_filter_device_test ondevice rvc2_all rvc4 rvc4ffc ci)
set_tests_properties(img_detections_filter_device_test PROPERTIES FIXTURES_REQUIRED img_detections_filter_fixtures)

# Explicit Align interpolation on host and on RVC4
dai_add_test(align_interpolation_test src/ondevice_tests/align_interpolation_test.cpp)
dai_set_test_labels(align_interpolation_test ondevice rvc4 rvc4ffc ci)

# Link drop during the asset storage transfer (RVC4 over TCP/IP, local proxy uses POSIX sockets)
if(UNIX)
    dai_add_test(asset_storage_link_drop_test src/ondevice_tests/asset_storage_link_drop_test.cpp)
    dai_set_test_labels(asset_storage_link_drop_test ondevice rvc4 rvc4ffc ci noreplayci nousb)
endif()

# PoE link reset: the host must close its XLink socket (RVC2 PoE and RVC4 over TCP/IP, connect(AF_UNSPEC) resets a TCP socket only on Linux)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    dai_add_test(poe_link_reset_test src/ondevice_tests/poe_link_reset_test.cpp)
    dai_set_test_labels(poe_link_reset_test ondevice rvc2 poe rvc4 rvc4ffc ci noreplayci nousb)
endif()

# Device OS version cache: the reconnect case drops the link
dai_add_test(device_os_version_test src/ondevice_tests/device_os_version_test.cpp)
dai_set_test_labels(device_os_version_test ondevice rvc2_all rvc4 ci noreplayci)

foreach(t replay_test replay_node_test replay_node_host_test record_node_host_test record_video_host_test record_replay_test
          replay_node_catalog_device_test record_node_catalog_device_test replay_prepare_timeout_device_test replay_directory_device_test
          replay_completion_device_test replay_spec_quick_test camera_replay_geometry_test)
    if(TEST ${t})
        set_property(TEST ${t} APPEND PROPERTY ENVIRONMENT "DEPTHAI_REPLAY_CACHE=${CMAKE_CURRENT_BINARY_DIR}/replay_cache/${t}")
    endif()
endforeach()
