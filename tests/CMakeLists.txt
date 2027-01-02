include(CTest)
enable_testing()

find_package(Catch2 CONFIG REQUIRED)

include(FetchContent)
FetchContent_Declare(
    trompeloeil
    GIT_REPOSITORY https://github.com/rollbear/trompeloeil.git
    GIT_TAG        v44
)
FetchContent_MakeAvailable(trompeloeil)

message(STATUS "Catch2_FOUND: ${Catch2_FOUND}")
message(STATUS "Catch2_VERSION: ${Catch2_VERSION}")
message(STATUS "Catch2_INCLUDE_DIRS: ${Catch2_INCLUDE_DIRS}")
message(STATUS "Catch2_LIBRARIES: ${Catch2_LIBRARIES}")

if(DEPTHAI_FETCH_ARTIFACTS)
    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/mobilenet-ssd_openvino_2021.2_8shave.blob"
        SHA1 "3329bb8f3a9c881ef9756d232055f9d6f38aa07b"
        FILE "mobilenet-ssd_openvino_2021.2_8shave.blob"
        LOCATION mobilenet_blob
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/yolo-v4-tiny-tf_openvino_2021.4_4shave.blob"
        SHA1 "7da2f96f7300e3828940557e6a86ac6f243eef7e"
        FILE "yolo-v4-tiny-tf_openvino_2021.4_4shave.blob"
        LOCATION tiny_yolo_v4_2021-4_4shave_blob
    )

    private_data(
        URL "https://artifacts.luxonis.com/artifactory/luxonis-depthai-data-local/network/person-reidentification-retail-0277_openvino_2022.1_8shave.superblob"
        SHA1 "6f14e3a5388946d6de849ff4f6432702601b1003"
        FILE "person-reidentification-retail-0277_openvino_2022.1_8shave.superblob"
        LOCATION superblob_path
    )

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
    "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1"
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

if(NOT MSVC)
    add_compile_options(-ffp-contract=off)
endif()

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

function(dai_add_test test_name test_src)
    cmake_parse_arguments(DAT "CONFORMING" "CXX_STANDARD" "" ${ARGN})

    add_executable(${test_name} ${test_src})
    add_default_flags(${test_name} LEAN)
    if(DEPTHAI_TESTS_PCH AND (NOT DAT_CXX_STANDARD OR DAT_CXX_STANDARD STREQUAL "17") AND NOT DAT_CONFORMING)
        target_precompile_headers(${test_name} REUSE_FROM ${DEPTHAI_TESTS_PCH_TARGET})
    endif()

    if(DAT_CXX_STANDARD)
        target_compile_features(${test_name} PRIVATE cxx_std_${DAT_CXX_STANDARD})
    endif()

    if(MSVC AND DAT_CONFORMING)
        if(MSVC_VERSION LESS 1925)
            target_compile_options(${test_name} PRIVATE "/experimental:preprocessor")
        else()
            target_compile_options(${test_name} PRIVATE "/Zc:preprocessor")
        endif()
    endif()

    if(COMMAND target_clangformat_setup)
        target_clangformat_setup(${test_name} "")
    endif()

    set(DEPTHAI_TARGET ${PROJECT_NAME}::core)
    if(NOT DEPTHAI_MERGED_TARGET AND TARGET ${PROJECT_NAME}::opencv)
        set(DEPTHAI_TARGET ${PROJECT_NAME}::opencv)
    endif()
    target_link_libraries(${test_name} PRIVATE ${DEPTHAI_TARGET} ${OpenCV_LIBS} Catch2::Catch2WithMain Threads::Threads spdlog::spdlog trompeloeil)

    if(COMMAND add_sanitizers)
        add_sanitizers(${test_name})
    endif()

    add_test(NAME ${test_name} COMMAND ${test_name})
    set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "${test_env}")
    # Catch2 returns 4 when every selected test case is skipped. Preserve that
    # result in CTest without hiding assertion failures or empty selections.
    set_tests_properties(${test_name} PROPERTIES SKIP_RETURN_CODE 4)

    if(WIN32)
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

dai_add_test(catch2_skip_test src/onhost_tests/catch2_skip_test.cpp)
dai_set_test_labels(catch2_skip_test onhost ci)

if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(openvino_test src/onhost_tests/openvino/openvino_test.cpp)
    target_compile_definitions(openvino_test PRIVATE SUPERBLOB_PATH="${superblob_path}")
    dai_set_test_labels(openvino_test onhost ci)
endif()

dai_add_test(calibration_handler_test src/onhost_tests/calibration_handler_test.cpp)
dai_set_test_labels(calibration_handler_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name calibration_storage_law_test calibration_values_law_test extrinsics_law_test intrinsics_law_test)
        dai_add_test(${name} src/onhost_tests/laws/calibration/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
    if(DEPTHAI_BUILD_BETA)
        dai_add_test(multi_device_graph_law_test src/onhost_tests/laws/calibration/multi_device_graph_law_test.cpp)
        dai_set_test_labels(multi_device_graph_law_test onhost ci)
    endif()
    if(DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
        dai_add_test(world_constraints_law_test src/onhost_tests/laws/calibration/world_constraints_law_test.cpp)
        dai_set_test_labels(world_constraints_law_test onhost ci)
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        dai_add_test(stereo_pairs_law_test src/onhost_tests/laws/calibration/stereo_pairs_law_test.cpp)
        dai_set_test_labels(stereo_pairs_law_test onhost ci)
        set_property(TEST stereo_pairs_law_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/stereo_pairs_law_test")
        set_tests_properties(stereo_pairs_law_test PROPERTIES PROCESSOR_AFFINITY ON)
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_BUILD_BETA AND DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT AND DEPTHAI_MERGED_TARGET)
        dai_add_test(multi_device_calibration_law_test src/onhost_tests/laws/calibration/multi_device_calibration_law_test.cpp)
        dai_set_test_labels(multi_device_calibration_law_test onhost ci)
        set_property(TEST multi_device_calibration_law_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/multi_device_calibration_law_test")
    endif()
endif()

dai_add_test(board_imu_rotation_test src/onhost_tests/board_imu_rotation_test.cpp)
target_compile_definitions(board_imu_rotation_test PRIVATE DEPTHAI_BOARDS_PATH="${PROJECT_SOURCE_DIR}/shared/depthai_boards/boards")
dai_set_test_labels(board_imu_rotation_test onhost ci)

dai_add_test(stereo_pair_board_compatibility_test src/onhost_tests/stereo_pair_board_compatibility_test.cpp)
target_compile_definitions(stereo_pair_board_compatibility_test PRIVATE DEPTHAI_BOARDS_PATH="${PROJECT_SOURCE_DIR}/shared/depthai_boards/boards")
dai_set_test_labels(stereo_pair_board_compatibility_test onhost ci)

dai_add_test(xlink_in_host_test src/onhost_tests/pipeline/node/internal/XLinkInHostTest.cpp)
dai_set_test_labels(xlink_in_host_test onhost ci)

dai_add_test(multi_device_pipeline_test src/onhost_tests/pipeline/multi_device_pipeline_test.cpp)
dai_set_test_labels(multi_device_pipeline_test onhost ci)

dai_add_test(stop_pipeline_test src/onhost_tests/pipeline/stop_pipeline_test.cpp)
dai_set_test_labels(stop_pipeline_test onhost ci)

dai_add_test(nn_archive_head_test src/onhost_tests/nn_archive/head_test.cpp)
dai_set_test_labels(nn_archive_head_test onhost ci)

dai_add_test(nn_archive_runtime_dependencies_test src/onhost_tests/nn_archive/runtime_dependencies_test.cpp)
target_link_libraries(nn_archive_runtime_dependencies_test PRIVATE LibArchive::LibArchive liblzma::liblzma)
dai_set_test_labels(nn_archive_runtime_dependencies_test onhost ci)

dai_add_test(naming_test src/onhost_tests/naming_test.cpp)
dai_set_test_labels(naming_test onhost ci)

dai_add_test(warp_mesh_validation_test src/onhost_tests/warp_mesh_validation_test.cpp)
dai_set_test_labels(warp_mesh_validation_test onhost ci)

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

dai_add_test(matrix_ops_tests src/onhost_tests/matrix_ops_tests.cpp)
dai_set_test_labels(matrix_ops_tests onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name camera_model_law_test coordinate_system_law_test matrix_law_test outer_rect_law_test two_cameras_law_test)
        dai_add_test(${name} src/onhost_tests/laws/transformations/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
endif()

file(GLOB _imgproc_tests CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/src/onhost_tests/imgproc/*_test.cpp")
foreach(_imgproc_test_src IN LISTS _imgproc_tests)
    get_filename_component(_imgproc_test "${_imgproc_test_src}" NAME_WE)
    dai_add_test(imgproc_${_imgproc_test} "${_imgproc_test_src}")
    target_compile_definitions(imgproc_${_imgproc_test} PRIVATE DAI_IMGPROC_TEST_DATA_DIR="${CMAKE_CURRENT_LIST_DIR}/src/onhost_tests/imgproc/data")
    dai_set_test_labels(imgproc_${_imgproc_test} onhost ci)
endforeach()

dai_add_test(units_law_test src/onhost_tests/laws/rectification/units_law_test.cpp)
dai_set_test_labels(units_law_test onhost ci)
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(box_remap_law_test src/onhost_tests/laws/rectification/box_remap_law_test.cpp)
    dai_set_test_labels(box_remap_law_test onhost ci)
endif()

dai_add_test(message_queue_test src/onhost_tests/message_queue_test.cpp)
dai_set_test_labels(message_queue_test onhost ci)

dai_add_test(pipeline_stop_full_queue_test src/onhost_tests/pipeline/pipeline_stop_full_queue_test.cpp)
dai_set_test_labels(pipeline_stop_full_queue_test onhost ci)

dai_add_test(pipeline_schema_running_test src/onhost_tests/pipeline/pipeline_schema_running_test.cpp)
dai_set_test_labels(pipeline_schema_running_test onhost ci)

# Rule tests of the message queues and the pipeline (src/helpers/law_test.hpp)
# The test beds switch pipeline debugging on for all tests. It adds nodes to each pipeline, and these tests compare the exact graph
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name device_info_law_test initial_config_thread_law_test message_group_law_test message_queue_law_test pipeline_assets_law_test
                 pipeline_graph_law_test pipeline_life_cycle_law_test stream_packet_law_test)
        if(NOT name STREQUAL "stream_packet_law_test" OR DEPTHAI_BUILD_BETA)
            dai_add_test(${name} src/onhost_tests/laws/pipeline/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
            set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}" "DEPTHAI_PIPELINE_DEBUGGING=0")
        endif()
    endforeach()
    if(DEPTHAI_BUILD_BETA)
        target_include_directories(stream_packet_law_test PRIVATE "$<TARGET_PROPERTY:XLink,INCLUDE_DIRECTORIES>")
        target_link_libraries(stream_packet_law_test PRIVATE XLink)
    endif()
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_ENABLE_PROTOBUF AND DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    foreach(name pipeline_auto_calibration_law_test pipeline_camera_life_law_test pipeline_camera_loss_law_test pipeline_device_law_test
                 pipeline_environment_law_test pipeline_recordings_law_test)
        if(NOT name STREQUAL "pipeline_recordings_law_test" OR DEPTHAI_MERGED_TARGET)  # depthai::core copies recordings only when OpenCV is merged into it
            dai_add_test(${name} src/onhost_tests/laws/pipeline/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
            set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}" "DEPTHAI_PIPELINE_DEBUGGING=0")
        endif()
    endforeach()
    if(DEPTHAI_ENABLE_BACKWARD)
        target_compile_definitions(pipeline_environment_law_test PRIVATE DEPTHAI_ENABLE_BACKWARD)
    endif()
endif()

dai_add_test(stream_message_parser_test src/onhost_tests/stream_message_parser_test.cpp)
# The allocator test uses XLink's private headers, including platform compatibility headers.
target_include_directories(stream_message_parser_test PRIVATE "$<TARGET_PROPERTY:XLink,INCLUDE_DIRECTORIES>")
# It also calls XLinkPlatformAllocateData. A shared libdepthai-core does not export the XLink symbols.
target_link_libraries(stream_message_parser_test PRIVATE XLink)
dai_set_test_labels(stream_message_parser_test onhost ci)

dai_add_test(datatype_enum_test src/onhost_tests/pipeline/datatype/datatype_enum_test.cpp)
dai_set_test_labels(datatype_enum_test onhost ci)

dai_add_test(crash_dump_serialization_test src/onhost_tests/crash_dump_serialization_test.cpp)
dai_set_test_labels(crash_dump_serialization_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name bootloader_config_law_test version_law_test)
        dai_add_test(${name} src/onhost_tests/laws/device/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
endif()

dai_add_test(external_frame_sync_role_test src/onhost_tests/external_frame_sync_role_test.cpp)
dai_set_test_labels(external_frame_sync_role_test onhost ci)

# Frame sync role rules of the RVC4 firmware, built from its sources (FsyncRole.hpp needs pid_t)
if(NOT WIN32)
    dai_add_test(rvc4_fsync_role_test src/onhost_tests/rvc4_fsync_role_test.cpp)
    target_sources(rvc4_fsync_role_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/utilities/FsyncRole.cpp)
    target_include_directories(rvc4_fsync_role_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(rvc4_fsync_role_test onhost ci)

    dai_add_test(fsync_role_law_test src/onhost_tests/laws/timing/fsync_role_law_test.cpp)
    target_sources(fsync_role_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/utilities/FsyncRole.cpp)
    target_include_directories(fsync_role_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(fsync_role_law_test onhost ci)
endif()

dai_add_test(rvc4_isp_route_allocator_test src/onhost_tests/rvc4_isp_route_allocator_test.cpp)
target_sources(rvc4_isp_route_allocator_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/camera/IspRouteAllocator.cpp)
target_include_directories(rvc4_isp_route_allocator_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_isp_route_allocator_test onhost ci)

if(NOT WIN32 AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rvc4_median_filter_test src/onhost_tests/rvc4_median_filter_test.cpp)
    target_sources(rvc4_median_filter_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/pipeline/node/StereoDepth/MedianFilter/MedianFilter.cpp)
    target_include_directories(rvc4_median_filter_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(rvc4_median_filter_test onhost ci)
endif()

dai_add_test(rvc4_frame_rate_slots_test src/onhost_tests/rvc4_frame_rate_slots_test.cpp)
target_include_directories(rvc4_frame_rate_slots_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_frame_rate_slots_test onhost ci)

dai_add_test(rvc4_worker_scope_test src/onhost_tests/rvc4_worker_scope_test.cpp)
target_sources(rvc4_worker_scope_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/utilities/FpsRegulator.cpp)
target_include_directories(rvc4_worker_scope_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(rvc4_worker_scope_test onhost ci)

dai_add_test(encoder_time_law_test src/onhost_tests/laws/timing/encoder_time_law_test.cpp)
target_sources(encoder_time_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/pipeline/node/rvc4/VideoEncoderPts.cpp)
target_include_directories(encoder_time_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
dai_set_test_labels(encoder_time_law_test onhost ci)

dai_add_test(env_test src/onhost_tests/utility/env_test.cpp)
dai_set_test_labels(env_test onhost ci)

dai_add_test(log_callback_test src/onhost_tests/utility/log_callback_test.cpp)
dai_set_test_labels(log_callback_test onhost ci)
dai_add_test(log_callback_exit_test src/onhost_tests/utility/log_callback_exit_test.cpp)
dai_set_test_labels(log_callback_exit_test onhost ci)

dai_add_test(device_discovery_timeout_test src/onhost_tests/device_discovery_timeout_test.cpp)
dai_set_test_labels(device_discovery_timeout_test onhost ci)
set_property(TEST device_discovery_timeout_test APPEND PROPERTY ENVIRONMENT
    "DEPTHAI_PROTOCOL=tcpip" "DEPTHAI_DEVICE_ID_LIST=discovery-timeout-test-no-matching-device" "DEPTHAI_DEVICE_NAME_LIST=")

# XLINK_LEVEL parsing test: it reads XLink's log level, which a shared libdepthai-core exports only when it keeps
# the symbols of its static libraries (not on Windows, not with DEPTHAI_EXCLUDE_ARCHIVE_LIBS_SYMBOLS)
if(NOT (BUILD_SHARED_LIBS AND (WIN32 OR DEPTHAI_EXCLUDE_ARCHIVE_LIBS_SYMBOLS)))
    dai_add_test(xlink_level_test src/onhost_tests/utility/xlink_level_test.cpp)
    dai_set_test_labels(xlink_level_test onhost ci)
    set_property(TEST xlink_level_test APPEND PROPERTY ENVIRONMENT "XLINK_LEVEL=INFO")
endif()

add_executable(fslock_dummy src/onhost_tests/utility/fslock_dummy.cpp)
add_default_flags(fslock_dummy LEAN)
target_link_libraries(fslock_dummy PRIVATE ${PROJECT_NAME}::core)

dai_add_test(platform_test src/onhost_tests/utility/platform_test.cpp)
dai_set_test_labels(platform_test onhost ci)
target_compile_definitions(platform_test PRIVATE FSLOCK_DUMMY_PATH="$<TARGET_FILE:fslock_dummy>")
add_dependencies(platform_test fslock_dummy)

if(DEPTHAI_ENABLE_CURL)
    dai_add_test(startup_notifications_test src/onhost_tests/utility/startup_notifications_test.cpp)
    target_link_libraries(startup_notifications_test PRIVATE httplib::httplib)
    target_compile_definitions(startup_notifications_test PRIVATE DEPTHAI_ENABLE_CURL)
    dai_set_test_labels(startup_notifications_test onhost ci)
endif()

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
if(DEPTHAI_ENABLE_DEVICE_FW AND DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW AND DEPTHAI_BINARIES_RESOURCE_COMPILE)
    dai_add_test(firmware_memory_test src/onhost_tests/utility/firmware_memory_test.cpp)
    dai_set_test_labels(firmware_memory_test onhost ci)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        dai_add_test(firmware_memory_device_test src/ondevice_tests/firmware_memory_test.cpp)
        dai_set_test_labels(firmware_memory_device_test ondevice rvc2_all ci)
    endif()
endif()

if(DEPTHAI_ENABLE_CURL AND NOT WIN32)
    add_executable(telemetry_exit_test_child src/onhost_tests/utility/telemetry_exit_test_child.cpp)
    add_default_flags(telemetry_exit_test_child LEAN)
    target_link_libraries(telemetry_exit_test_child PRIVATE ${PROJECT_NAME}::core)
    dai_add_test(telemetry_exit_test src/onhost_tests/utility/telemetry_exit_test.cpp)
    target_link_libraries(telemetry_exit_test PRIVATE httplib::httplib)
    target_compile_definitions(telemetry_exit_test PRIVATE DEPTHAI_TELEMETRY_EXIT_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_exit_test_child>")
    add_dependencies(telemetry_exit_test telemetry_exit_test_child)
    dai_set_test_labels(telemetry_exit_test onhost ci nowindows)
endif()

dai_add_test(archive_util_test src/onhost_tests/utility/archive_util_test.cpp)
target_include_directories(archive_util_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(archive_util_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
dai_set_test_labels(archive_util_test onhost ci)

dai_add_test(imu_failure_telemetry_test src/onhost_tests/utility/imu_failure_telemetry_test.cpp)
dai_set_test_labels(imu_failure_telemetry_test onhost ci)

dai_add_test(circular_buffer_test src/onhost_tests/utility/circular_buffer_test.cpp)
dai_set_test_labels(circular_buffer_test onhost ci)

dai_add_test(serialization_macros_test src/onhost_tests/utility/serialization_macros_test.cpp)
dai_set_test_labels(serialization_macros_test onhost ci)
if(MSVC)
    dai_add_test(serialization_macros_conforming_test src/onhost_tests/utility/serialization_macros_test.cpp CONFORMING)
    dai_set_test_labels(serialization_macros_conforming_test onhost ci)
endif()

if(DEPTHAI_ENABLE_EVENTS_MANAGER)
    dai_add_test(events_manager_law_test src/onhost_tests/laws/device/events_manager_law_test.cpp)
    target_link_libraries(events_manager_law_test PRIVATE httplib::httplib messages)
    dai_set_test_labels(events_manager_law_test onhost ci)
    set_property(TEST events_manager_law_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/events_manager_law_test")
endif()

dai_add_test(pipeline_debugging_host_test src/onhost_tests/pipeline_debugging_host_test.cpp)
dai_set_test_labels(pipeline_debugging_host_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name benchmark_law_test pipeline_events_law_test)
        dai_add_test(${name} src/onhost_tests/laws/timing/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
    if(DEPTHAI_FETCH_ARTIFACTS)
        dai_add_test(utf8_paths_law_test src/onhost_tests/laws/timing/utf8_paths_law_test.cpp)
        target_compile_definitions(utf8_paths_law_test PRIVATE BLOB_PATH="${mobilenet_blob}")
        dai_set_test_labels(utf8_paths_law_test onhost ci)
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        dai_add_test(sync_camera_law_test src/onhost_tests/laws/timing/sync_camera_law_test.cpp)
        dai_set_test_labels(sync_camera_law_test onhost ci)
        set_property(TEST sync_camera_law_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/sync_camera_law_test")
    endif()
endif()

dai_add_test(nndata_test src/onhost_tests/pipeline/datatype/nndata_test.cpp)
dai_set_test_labels(nndata_test onhost ci)

dai_add_test(transform_data_test src/onhost_tests/pipeline/datatype/transform_data_test.cpp)
dai_set_test_labels(transform_data_test onhost ci)

if(DEPTHAI_XTENSOR_SUPPORT)
    dai_add_test(nndata_strides_device_test src/ondevice_tests/nndata_strides_device_test.cpp)
    dai_set_test_labels(nndata_strides_device_test ondevice rvc2_all rvc4 ci)
endif()

if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)  # Some of these nodes need OpenCV in depthai::core
    foreach(name detection_archive_law_test detections_filter_law_test object_tracker_law_test segmentation_parser_law_test spatial_location_law_test)
        dai_add_test(${name} src/onhost_tests/laws/detections/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
    if(DEPTHAI_FETCH_ARTIFACTS)
        target_compile_definitions(detection_archive_law_test PRIVATE
            BLOB_ARCHIVE_PATH="${yolo_blob_nnarchive_path}"
            SUPERBLOB_ARCHIVE_PATH="${yolo_superblob_nnarchive_path}"
            ONNX_ARCHIVE_PATH="${yolo_onnx_nnarchive_path}"
        )
    endif()
    if(DEPTHAI_ENABLE_PROTOBUF)
        foreach(name detections_law_test segmentation_mask_law_test)
            dai_add_test(${name} src/onhost_tests/laws/detections/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
        endforeach()
    endif()
    if(DEPTHAI_XTENSOR_SUPPORT)
        dai_add_test(detection_parser_law_test src/onhost_tests/laws/detections/detection_parser_law_test.cpp)
        dai_set_test_labels(detection_parser_law_test onhost ci)
    endif()
endif()

dai_add_test(imgframe_test src/onhost_tests/pipeline/datatype/imgframe_test.cpp)
dai_set_test_labels(imgframe_test onhost ci)
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name colorize_depth_law_test imgframe_metadata_law_test imgframe_storage_law_test)
        dai_add_test(${name} src/onhost_tests/laws/imgframe/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
endif()

dai_add_test(encoded_frame_type_test src/onhost_tests/pipeline/datatype/encoded_frame_type_test.cpp)
dai_set_test_labels(encoded_frame_type_test onhost ci)

dai_add_test(tofconfig_device_test src/ondevice_tests/tofconfig_device_test.cpp)
dai_set_test_labels(tofconfig_device_test ondevice rvc2_all rvc4 ci)

dai_add_test(thermalconfig_device_test src/ondevice_tests/thermalconfig_device_test.cpp)
dai_set_test_labels(thermalconfig_device_test ondevice rvc2_all rvc4 ci)

dai_add_test(camera_control_test src/onhost_tests/pipeline/datatype/camera_control_test.cpp)
dai_set_test_labels(camera_control_test onhost ci)
dai_add_test(camera_control_device_test src/ondevice_tests/camera_control_device_test.cpp)
dai_set_test_labels(camera_control_device_test ondevice rvc2_all rvc4 ci)
dai_add_test(camera_control_effect_test src/ondevice_tests/camera_control_effect_test.cpp)
dai_set_test_labels(camera_control_effect_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci noreplayci)

dai_add_test(apriltag_config_device_test src/ondevice_tests/apriltag_config_device_test.cpp)
dai_set_test_labels(apriltag_config_device_test ondevice rvc2_all rvc4 ci)

if(DEPTHAI_HAS_APRIL_TAG)
    dai_add_test(apriltag_node_test src/onhost_tests/pipeline/node/apriltag_node_test.cpp)
    dai_set_test_labels(apriltag_node_test onhost ci)
endif()

dai_add_test(initial_config_thread_test src/onhost_tests/pipeline/node/initial_config_thread_test.cpp)
dai_set_test_labels(initial_config_thread_test onhost ci)

dai_add_test(spatial_detection_network_config_test src/onhost_tests/pipeline/node/spatial_detection_network_config_test.cpp)
dai_set_test_labels(spatial_detection_network_config_test onhost ci)

dai_add_test(pointclouddata_test src/onhost_tests/pipeline/datatype/pointclouddata_test.cpp)
dai_set_test_labels(pointclouddata_test onhost ci)

dai_add_test(point_cloud_test src/onhost_tests/point_cloud_test.cpp)
dai_set_test_labels(point_cloud_test onhost ci)

dai_add_test(point_cloud_multi_stream_test src/onhost_tests/pipeline/node/point_cloud_multi_stream_test.cpp)
dai_set_test_labels(point_cloud_multi_stream_test onhost ci)

dai_add_test(rgbd_host_test src/onhost_tests/pipeline/node/rgbd_node_test.cpp)
dai_set_test_labels(rgbd_host_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name point_cloud_law_test point_cloud_data_law_test point_cloud_node_law_test)
        dai_add_test(${name} src/onhost_tests/laws/point_cloud/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        dai_add_test(point_cloud_device_law_test src/onhost_tests/laws/point_cloud/point_cloud_device_law_test.cpp)
        dai_set_test_labels(point_cloud_device_law_test onhost ci)
        set_property(TEST point_cloud_device_law_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/point_cloud_device_law_test" "DEPTHAI_PIPELINE_DEBUGGING=0")
    endif()
endif()

dai_add_test(model_zoo_settings_test src/onhost_tests/model_zoo_settings_test.cpp)
dai_set_test_labels(model_zoo_settings_test onhost ci)
if(DEPTHAI_ENABLE_CURL)
    dai_add_test(model_zoo_download_test src/onhost_tests/model_zoo_download_test.cpp)
    target_link_libraries(model_zoo_download_test PRIVATE httplib::httplib)
    dai_set_test_labels(model_zoo_download_test onhost ci)
    set_property(TEST model_zoo_download_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_ZOO_INTERNET_CHECK_TIMEOUT=10000")
    set_tests_properties(model_zoo_download_test PROPERTIES FAIL_REGULAR_EXPRESSION "\\[warning\\]")
endif()

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name model_slug_law_test nn_archive_config_law_test tensor_round_trip_law_test)
        if(NOT name STREQUAL "tensor_round_trip_law_test" OR DEPTHAI_XTENSOR_SUPPORT)
            dai_add_test(${name} src/onhost_tests/laws/neural_network/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
        endif()
    endforeach()
    target_link_libraries(nn_archive_config_law_test PRIVATE LibArchive::LibArchive liblzma::liblzma)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_ENABLE_CURL)
        foreach(name model_zoo_cache_law_test network_build_law_test)
            if(NOT name STREQUAL "network_build_law_test" OR DEPTHAI_MERGED_TARGET)
                dai_add_test(${name} src/onhost_tests/laws/neural_network/${name}.cpp)
                target_link_libraries(${name} PRIVATE httplib::httplib LibArchive::LibArchive liblzma::liblzma)
                dai_set_test_labels(${name} onhost ci)
                set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}")
            endif()
        endforeach()
    endif()
endif()

dai_add_test(gpu_stereo_node_test src/onhost_tests/pipeline/node/gpu_stereo_node_test.cpp)
dai_set_test_labels(gpu_stereo_node_test onhost ci)

dai_add_test(rectification_host_test src/onhost_tests/pipeline/node/rectification_node_test.cpp)
dai_set_test_labels(rectification_host_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(image_manip_colormap_test src/onhost_tests/pipeline/node/image_manip_colormap_test.cpp)
    dai_set_test_labels(image_manip_colormap_test onhost ci)

    dai_add_test(image_filters_test src/onhost_tests/pipeline/node/image_filters_test.cpp)
    dai_set_test_labels(image_filters_test onhost ci)
endif()

dai_add_test(stitching_device_node_test src/onhost_tests/pipeline/node/stitching_device_node_test.cpp)
dai_set_test_labels(stitching_device_node_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(stitching_node_test src/onhost_tests/pipeline/node/stitching_node_test.cpp)
    target_compile_definitions(stitching_node_test PRIVATE KITCHEN_IMAGE_PATH="${kitchen_image}")
    dai_set_test_labels(stitching_node_test onhost ci)
endif()

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(planar_stitching_node_test src/onhost_tests/pipeline/node/planar_stitching_node_test.cpp)
    dai_set_test_labels(planar_stitching_node_test onhost ci)
    foreach(name stitching_canvas_law_test stitching_formats_law_test stitching_groups_law_test stitching_pixels_law_test stitching_planar_law_test)
        dai_add_test(${name} src/onhost_tests/laws/stitching/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
endif()
dai_add_test(fixed_blender_test src/onhost_tests/pipeline/utilities/fixed_blender_test.cpp)
dai_set_test_labels(fixed_blender_test onhost ci)
dai_add_test(spatial_utils_test src/onhost_tests/pipeline/utilities/spatial_utils_test.cpp)
dai_set_test_labels(spatial_utils_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(image_align_cpu_test src/onhost_tests/pipeline/utilities/image_align_cpu_test.cpp)
    dai_set_test_labels(image_align_cpu_test onhost ci)
endif()

if(DEPTHAI_ENABLE_REMOTE_CONNECTION)
    dai_add_test(remote_connection_test src/onhost_tests/remote_connection_test.cpp)
    dai_set_test_labels(remote_connection_test onhost ci nowindows)
endif()

dai_add_test(cba_eeprom_access_test src/ondevice_tests/cba_eeprom_access_test.cpp)
dai_set_test_labels(cba_eeprom_access_test ondevice rvc2 usb ci cba_eeprom noreplayci)

dai_add_test(stress_test src/ondevice_tests/stress_test.cpp)
dai_set_test_labels(stress_test ondevice rvc2_all rvc4 rvc4rgb ci_nightly noreplayci)
set_tests_properties(stress_test PROPERTIES TIMEOUT 600)

dai_add_test(rvc4_camera_undistortion_buffers_test src/ondevice_tests/rvc4_camera_undistortion_buffers_test.cpp)
dai_set_test_labels(rvc4_camera_undistortion_buffers_test ondevice rvc4 rvc4rgb ci noreplayci)  # Replayed frames come from the host and are uploaded

dai_add_test(camera_stream_restart_test src/ondevice_tests/camera_stream_restart_test.cpp)
dai_set_test_labels(camera_stream_restart_test ondevice rvc2_all rvc4 rvc4rgb ci noreplayci)

dai_add_test(logging_test src/ondevice_tests/logging_test.cpp)
dai_set_test_labels(logging_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

dai_add_test(telemetry_test src/ondevice_tests/telemetry_test.cpp)
target_include_directories(telemetry_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_link_libraries(telemetry_test PRIVATE httplib::httplib)
target_compile_definitions(telemetry_test PRIVATE DEPTHAI_TELEMETRY_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_test_child>")
add_dependencies(telemetry_test telemetry_test_child)
dai_set_test_labels(telemetry_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci noreplayci)  # A replayed camera starts no sensor, so no sensor-mode event

dai_add_test(telemetry_multi_device_test src/ondevice_tests/telemetry_multi_device_test.cpp)
target_include_directories(telemetry_multi_device_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_link_libraries(telemetry_multi_device_test PRIVATE httplib::httplib)
target_compile_definitions(telemetry_multi_device_test PRIVATE
    DEPTHAI_TELEMETRY_MULTI_DEVICE_TEST_CHILD_PATH="$<TARGET_FILE:telemetry_multi_device_test_child>")
add_dependencies(telemetry_multi_device_test telemetry_multi_device_test_child)
dai_set_test_labels(telemetry_multi_device_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci noreplayci)

dai_add_test(vpp_test src/ondevice_tests/vpp_test.cpp)
dai_set_test_labels(vpp_test ondevice rvc4 ci)
if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(vpp_inputs_law_test src/onhost_tests/laws/align/vpp_inputs_law_test.cpp)
    dai_set_test_labels(vpp_inputs_law_test onhost ci)
endif()

# VIO regression tests. CI runs them on RVC4 only: no RVC2 job selects them without `usb` or `poe`
if(DEPTHAI_HAVE_BASALT_SUPPORT AND DEPTHAI_HAVE_RTABMAP_SUPPORT)
    dai_add_test(vio_regression_test src/ondevice_tests/pipeline/node/vio_regression_test.cpp)
    if(NOT DEPTHAI_MERGED_TARGET)
        target_link_libraries(vio_regression_test PRIVATE ${PROJECT_NAME}::${TARGET_BASALT_ALIAS} ${PROJECT_NAME}::${TARGET_RTABMAP_ALIAS})
    endif()
    dai_set_test_labels(vio_regression_test ondevice rvc2 rvc4 vio ci)
endif()

dai_add_test(gpu_stereo_device_test src/ondevice_tests/gpu_stereo_node_test.cpp)
dai_set_test_labels(gpu_stereo_device_test ondevice rvc4 ci)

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
dai_set_test_labels(dynamic_calibration_onhost_test onhost ci)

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

    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)
        dai_add_test(marker_detection_law_test src/onhost_tests/laws/calibration/marker_detection_law_test.cpp)
        target_link_libraries(marker_detection_law_test PRIVATE dynamic_calibration_imported)
        dai_set_test_labels(marker_detection_law_test onhost ci)
        set_property(TEST marker_detection_law_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/marker_detection_law_test" "DEPTHAI_PIPELINE_DEBUGGING=0")
    endif()

    dai_add_test(dynamic_calibration_cheirality_test src/onhost_tests/dynamic_calibration_cheirality_test.cpp)
    target_link_libraries(dynamic_calibration_cheirality_test PRIVATE dynamic_calibration_imported)
    dai_set_test_labels(dynamic_calibration_cheirality_test onhost ci)

    dai_add_test(dynamic_calibration_utils_test src/onhost_tests/dynamic_calibration_utils_test.cpp)
    target_link_libraries(dynamic_calibration_utils_test PRIVATE dynamic_calibration_imported)
    dai_set_test_labels(dynamic_calibration_utils_test onhost ci)

    dai_add_test(dynamic_calibration_distortion_refinement_test src/onhost_tests/dynamic_calibration_distortion_refinement_test.cpp)
    target_link_libraries(dynamic_calibration_distortion_refinement_test PRIVATE dynamic_calibration_imported)
    dai_set_test_labels(dynamic_calibration_distortion_refinement_test onhost ci)
endif()

# Rule tests of dynamic calibration, auto calibration and distortion refinement (src/helpers/law_test.hpp)
# The test beds switch pipeline debugging on for all tests. It adds nodes to each pipeline, and these tests compare the exact graph
if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)  # Some of these nodes need OpenCV in depthai::core
    foreach(name assembled_calibration_law_test distortion_refinement_law_test refinement_nodes_law_test)
        dai_add_test(${name} src/onhost_tests/laws/dynamic_calibration/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
        set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_PIPELINE_DEBUGGING=0")
    endforeach()
    if(NOT WIN32)
        dai_add_test(refinement_store_law_test src/onhost_tests/laws/dynamic_calibration/refinement_store_law_test.cpp)
        dai_set_test_labels(refinement_store_law_test onhost ci nowindows)
        target_sources(refinement_store_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/DistortionRefinementStore.cpp)
        target_include_directories(refinement_store_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
        foreach(name auto_calibration_law_test calibration_commands_law_test dynamic_calibration_law_test marker_constraints_law_test)
            dai_add_test(${name} src/onhost_tests/laws/dynamic_calibration/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
            set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}" "DEPTHAI_PIPELINE_DEBUGGING=0")
        endforeach()
    endif()
endif()

dai_add_test(flash_eeprom_fields_test src/ondevice_tests/flash_eeprom_fields_test.cpp)
dai_set_test_labels(flash_eeprom_fields_test ondevice rvc2_all rvc4 ci_nightly)

if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(neural_network_test src/ondevice_tests/neural_network_test.cpp)
    target_compile_definitions(neural_network_test PRIVATE BLOB_PATH="${mobilenet_blob}")
    dai_set_test_labels(neural_network_test ondevice rvc2_all ci)
endif()

dai_add_test(spatial_location_calculator_test src/ondevice_tests/pipeline/node/spatial_location_calculator_test.cpp)
dai_set_test_labels(spatial_location_calculator_test ondevice rvc2_all rvc4 ci)

dai_add_test(pipeline_debugging_rvc4_test src/ondevice_tests/pipeline_debugging_rvc4_test.cpp)
dai_set_test_labels(pipeline_debugging_rvc4_test rvc4 ci)
target_compile_definitions(pipeline_debugging_rvc4_test PRIVATE VIDEO_PATH="${construction_vest}")
dai_add_test(pipeline_debugging_rvc2_test src/ondevice_tests/pipeline_debugging_rvc2_test.cpp)
dai_set_test_labels(pipeline_debugging_rvc2_test rvc2 ci)
target_compile_definitions(pipeline_debugging_rvc2_test PRIVATE VIDEO_PATH="${construction_vest}")

dai_add_test(device_usbspeed_test src/ondevice_tests/device_usbspeed_test.cpp)
dai_set_test_labels(device_usbspeed_test ondevice rvc2 usb ci)

dai_add_test(bootloader_user_test src/ondevice_tests/bootloader_user_test.cpp)
dai_set_test_labels(bootloader_user_test ondevice rvc2_all ci)

dai_add_test(device_properties_test src/ondevice_tests/device_properties_test.cpp)
dai_set_test_labels(device_properties_test ondevice rvc2_all rvc4 ci)

dai_add_test(bootloader_watchdog_env_test src/ondevice_tests/bootloader_watchdog_env_test.cpp)
dai_set_test_labels(bootloader_watchdog_env_test ondevice rvc2 usb ci)
dai_add_test(bootloader_watchdog_disabled_test src/ondevice_tests/bootloader_watchdog_disabled_test.cpp)  # Own process: getEnvAs caches DEPTHAI_WATCHDOG
dai_set_test_labels(bootloader_watchdog_disabled_test ondevice rvc2 usb ci)

dai_add_test(encoded_frame_test src/ondevice_tests/encoded_frame_test.cpp CXX_STANDARD 17)
dai_set_test_labels(encoded_frame_test ondevice rvc2_all rvc4 rvc4rgb ci)

dai_add_test(message_group_test src/ondevice_tests/message_group_test.cpp CXX_STANDARD 17)
dai_set_test_labels(message_group_test ondevice rvc2_all rvc4 ci noreplayrvc2poe)

dai_add_test(rectification_node_test src/ondevice_tests/rectification_node_test.cpp)
dai_set_test_labels(rectification_node_test ondevice rvc2_all rvc4 ci)

dai_add_test(pointcloud_test src/ondevice_tests/pointcloud_test.cpp)
dai_set_test_labels(pointcloud_test ondevice rvc2_all rvc4 ci)
dai_add_test(pointcloudconfig_device_test src/ondevice_tests/pointcloudconfig_device_test.cpp)
dai_set_test_labels(pointcloudconfig_device_test ondevice rvc2_all rvc4 ci)
dai_add_test(pointcloud_gpu_test src/ondevice_tests/pointcloud_gpu_test.cpp)
dai_set_test_labels(pointcloud_gpu_test ondevice rvc4 ci_nightly)
dai_add_test(pointcloud_multi_stream_device_test src/ondevice_tests/pointcloud_multi_stream_device_test.cpp)
dai_set_test_labels(pointcloud_multi_stream_device_test ondevice rvc4 rvc4ffc ci)
dai_add_test(pointcloud_stop_test src/ondevice_tests/pointcloud_stop_test.cpp)
dai_set_test_labels(pointcloud_stop_test ondevice rvc2_all rvc4 ci)
set_tests_properties(pointcloud_stop_test PROPERTIES FAIL_REGULAR_EXPRESSION "Node threw exception")

dai_add_test(rgbd_test src/ondevice_tests/rgbd_test.cpp)
dai_set_test_labels(rgbd_test ondevice rvc2_all rvc4 ci noreplayrvc2poe)

dai_add_test(production_network_config_test src/ondevice_tests/production_network_config_test.cpp)
dai_set_test_labels(production_network_config_test ondevice rvc2 poe ci noreplayci nousb)

dai_add_test(board_config_serialization_test src/onhost_tests/board_config_serialization_test.cpp)
dai_set_test_labels(board_config_serialization_test onhost ci)

dai_add_test(optional_serialization_test src/onhost_tests/optional_serialization_test.cpp)
dai_set_test_labels(optional_serialization_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name assets_law_test max_disparity_law_test)
        dai_add_test(${name} src/onhost_tests/laws/serialization/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
        set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}")
    endforeach()
    if(DEPTHAI_BUILD_BETA AND DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
        foreach(name datatype_hierarchy_law_test every_field_law_test)
            dai_add_test(${name} src/onhost_tests/laws/serialization/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
            target_compile_options(${name} PRIVATE "$<$<CXX_COMPILER_ID:MSVC>:/bigobj>")
        endforeach()
        set(LIBNOP_ENUM_READ_IS_WRONG_WITH_OPTIMIZATION -O0)
        target_compile_options(every_field_law_test PRIVATE "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:${LIBNOP_ENUM_READ_IS_WRONG_WITH_OPTIMIZATION}>")
        set_target_properties(every_field_law_test PROPERTIES DISABLE_PRECOMPILE_HEADERS ON)
    endif()
    if(DEPTHAI_ENABLE_PROTOBUF)
        foreach(name released_files_law_test save_load_law_test)
            dai_add_test(${name} src/onhost_tests/laws/serialization/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
            set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}")
            target_link_libraries(${name} PRIVATE messages)
        endforeach()
    endif()
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        dai_add_test(environment_law_test src/onhost_tests/laws/serialization/environment_law_test.cpp)
        dai_set_test_labels(environment_law_test onhost ci)
        set_property(TEST environment_law_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/environment_law_test")
    endif()
endif()

if(DEPTHAI_BUILD_BETA)
    dai_add_test(multi_device_calibration_result_test src/onhost_tests/multi_device_calibration_result_test.cpp)
    dai_set_test_labels(multi_device_calibration_result_test onhost ci)

    dai_add_test(multi_device_calibration_origin_test src/ondevice_tests/multi_device_calibration_origin_test.cpp)
    dai_set_test_labels(multi_device_calibration_origin_test ondevice rvc2_all ci noreplayci)  # Replayed frames keep their recorded extrinsics

    dai_add_test(beta_parser_properties_test src/onhost_tests/beta_parser_properties_test.cpp)
    dai_set_test_labels(beta_parser_properties_test onhost ci)

    dai_add_test(beta_parser_test src/onhost_tests/beta_parser_test.cpp)
    dai_set_test_labels(beta_parser_test onhost ci)
    target_compile_definitions(beta_parser_test PRIVATE
        BETA_PARSER_TEST_DATA_PATH="${beta_parser_test_nndata}"
    )
endif()

if(DEPTHAI_BUILD_BETA AND DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET AND DEPTHAI_XTENSOR_SUPPORT)  # Some parsers need OpenCV in depthai::core
    foreach(name beta_boxes_law_test beta_dense_law_test beta_masks_law_test beta_messages_law_test beta_points_law_test beta_runtime_config_law_test
                 beta_settings_law_test beta_xfeat_law_test)
        dai_add_test(${name} src/onhost_tests/laws/beta_parsers/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_ENABLE_CURL)  # The fake camera is only for Linux, the local model zoo needs curl
        dai_add_test(beta_nodes_camera_law_test src/onhost_tests/laws/beta_parsers/beta_nodes_camera_law_test.cpp)
        target_link_libraries(beta_nodes_camera_law_test PRIVATE httplib::httplib)
        dai_set_test_labels(beta_nodes_camera_law_test onhost ci)
        set_property(TEST beta_nodes_camera_law_test APPEND PROPERTY ENVIRONMENT
                     "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/beta_nodes_camera_law_test")
    endif()
endif()

dai_add_test(subnode_test src/ondevice_tests/pipeline/subnode_test.cpp)
dai_set_test_labels(subnode_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

dai_add_test(pipeline_stop_device_test src/ondevice_tests/pipeline/pipeline_stop_device_test.cpp)
dai_set_test_labels(pipeline_stop_device_test ondevice rvc2_all rvc4 ci)

dai_add_test(depth_node_test src/ondevice_tests/pipeline/node/depth_node_test.cpp)
dai_set_test_labels(depth_node_test ondevice rvc2_all rvc4 ci noreplayrvc2poe)

# Rule tests of the depth nodes and the camera nodes (src/helpers/law_test.hpp)
# The test beds switch pipeline debugging on for all tests. It adds nodes to each pipeline, and these tests compare the exact graph
if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)  # Some of these nodes need OpenCV in depthai::core
    foreach(name color_camera_law_test host_node_law_test isp_route_law_test)
        dai_add_test(${name} src/onhost_tests/laws/depth/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
    target_sources(isp_route_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/camera/IspRouteAllocator.cpp)
    target_include_directories(isp_route_law_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    if(DEPTHAI_HAS_APRIL_TAG)
        dai_add_test(apriltag_law_test src/onhost_tests/laws/depth/apriltag_law_test.cpp)
        dai_set_test_labels(apriltag_law_test onhost ci)
    endif()
    # With a fake camera (src/helpers/fake_camera.hpp). Only Linux has a local address for each camera
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        foreach(name camera_nodes_law_test depth_law_test)
            dai_add_test(${name} src/onhost_tests/laws/depth/${name}.cpp)
            dai_set_test_labels(${name} onhost ci)
            set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}" "DEPTHAI_PIPELINE_DEBUGGING=0")
            # The host and the camera take turns. On one CPU a call is up to 7 times faster in a virtual machine
            set_tests_properties(${name} PROPERTIES PROCESSOR_AFFINITY ON)
        endforeach()
    endif()
endif()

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

dai_add_test(segmentation_parser_test src/ondevice_tests/pipeline/node/segmentation_parser_test.cpp)
dai_set_test_labels(segmentation_parser_test ondevice rvc4 rvc4ffc ci)
dai_add_test(segmentation_parser_utils_test src/onhost_tests/segmentation_parser_utils_test.cpp)
dai_set_test_labels(segmentation_parser_utils_test onhost ci)

dai_add_test(spatial_detection_network_test src/ondevice_tests/pipeline/node/spatial_detection_network_test.cpp)
dai_set_test_labels(spatial_detection_network_test ondevice rvc2_all rvc4 ci noreplayrvc2)

dai_add_test(neural_network_nnarchive_behavior_test src/ondevice_tests/pipeline/node/neural_network_nnarchive_behavior_test.cpp)
target_link_libraries(neural_network_nnarchive_behavior_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
dai_set_test_labels(neural_network_nnarchive_behavior_test ondevice rvc4 ci)

dai_add_test(neural_network_udo_test src/ondevice_tests/pipeline/node/neural_network_udo_test.cpp)
target_link_libraries(neural_network_udo_test PRIVATE LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
dai_set_test_labels(neural_network_udo_test ondevice rvc4 rvc4ffc ci)

dai_add_test(neural_network_strided_input_test src/ondevice_tests/pipeline/node/neural_network_strided_input_test.cpp)
dai_set_test_labels(neural_network_strided_input_test ondevice rvc4 ci)

if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(neural_network_node_test src/ondevice_tests/pipeline/node/neural_network_node_test.cpp)
    target_compile_definitions(neural_network_node_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(neural_network_node_test ondevice rvc2_all rvc4 ci noreplayci)
endif()

if(DEPTHAI_XTENSOR_SUPPORT)
    dai_add_test(neural_network_rvc4_test src/ondevice_tests/pipeline/node/neural_network_rvc4_test.cpp)
    dai_set_test_labels(neural_network_rvc4_test ondevice rvc4 ci)
endif()

if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(img_transformation_test src/ondevice_tests/img_transformation_test.cpp CXX_STANDARD 17)
    dai_test_uses_mcap(img_transformation_test)
    target_compile_definitions(img_transformation_test PRIVATE TRANSFORMATION_TEST_DATA="${img_transformations_test_data}")
    dai_set_test_labels(img_transformation_test ondevice rvc2_all rvc4 ci noreplayci)
endif()

dai_add_test(eeprom_undistortion_test src/ondevice_tests/eeprom_undistortion_test.cpp)
dai_set_test_labels(eeprom_undistortion_test ondevice rvc2_all ci)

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

dai_add_test(tcp_host_disconnect_rvc4_test src/ondevice_tests/regression/tcp_host_disconnect_rvc4.cpp)
target_include_directories(tcp_host_disconnect_rvc4_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/subprocess)
target_compile_definitions(tcp_host_disconnect_rvc4_test PRIVATE DEPTHAI_TCP_DISCONNECT_TEST_CHILD_PATH="$<TARGET_FILE:tcp_host_disconnect_test_child>")
add_dependencies(tcp_host_disconnect_rvc4_test tcp_host_disconnect_test_child)
dai_set_test_labels(tcp_host_disconnect_rvc4_test ondevice rvc4 rvc4ffc ci noreplayci nousb)
set_tests_properties(tcp_host_disconnect_rvc4_test PROPERTIES TIMEOUT 150)
set_property(TEST tcp_host_disconnect_rvc4_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_SEARCH_TIMEOUT=10000")

dai_add_test(regression_boot_test src/ondevice_tests/regression/boot.cpp)
dai_set_test_labels(regression_boot_test ondevice rvc2 rvc4 rvc4ffc usb ci noreplayci)

dai_add_test(sync_test src/ondevice_tests/pipeline/node/sync_test.cpp)
dai_set_test_labels(sync_test ondevice rvc2_all rvc4 ci)

dai_add_test(sync_config_test src/ondevice_tests/pipeline/node/sync_config_test.cpp)
dai_set_test_labels(sync_config_test onhost ci)
dai_add_test(sync_config_device_test src/ondevice_tests/pipeline/node/sync_config_test.cpp)
target_compile_definitions(sync_config_device_test PRIVATE SYNC_CONFIG_TEST_DEVICE)
dai_set_test_labels(sync_config_device_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

dai_add_test(fsync_test src/ondevice_tests/pipeline/node/fsync_test.cpp)
dai_set_test_labels(fsync_test ondevice rvc2 usb rvc4 ci noreplayci)

dai_add_test(multi_device_fsync_test src/ondevice_tests/multi_device_fsync_test.cpp)
target_include_directories(multi_device_fsync_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_sources(multi_device_fsync_test PRIVATE src/ondevice_tests/utility/fsync_ptp_test_utils.cpp)
dai_set_test_labels(multi_device_fsync_test ondevice rvc4fsync ci noreplayci)

dai_add_test(multi_device_ptp_test src/ondevice_tests/multi_device_ptp_test.cpp)
target_include_directories(multi_device_ptp_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_sources(multi_device_ptp_test PRIVATE src/ondevice_tests/utility/fsync_ptp_test_utils.cpp)
dai_set_test_labels(multi_device_ptp_test ondevice rvc4ptp ci noreplayci)

dai_add_test(bridge_large_messages src/ondevice_tests/bridge_large_messages.cpp)
# Only test on RVC4, as RVC2 is not yet supported to auto-increase the max stream capacity
dai_set_test_labels(bridge_large_messages ondevice rvc4 rvc4ffc rvc4rgb ci)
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

dai_add_test(warp_node_test src/ondevice_tests/warp_node_test.cpp)
dai_set_test_labels(warp_node_test ondevice rvc2_all ci noreplayci)
dai_add_test(warp_node_interpolation_test src/ondevice_tests/warp_node_interpolation_test.cpp)
dai_set_test_labels(warp_node_interpolation_test ondevice rvc2_all rvc4 ci noreplayci)
dai_add_test(warp_node_law_test src/ondevice_tests/warp_node_law_test.cpp)
dai_set_test_labels(warp_node_law_test ondevice rvc2_all rvc4 ci noreplayci)
dai_add_test(warp_node_onhost_test src/onhost_tests/warp_node_onhost_test.cpp)
dai_set_test_labels(warp_node_onhost_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(align_group_test src/onhost_tests/align_group_test.cpp)
    dai_set_test_labels(align_group_test onhost ci)
    foreach(name align_group_law_test align_message_law_test)
        dai_add_test(${name} src/onhost_tests/laws/align/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
endif()
dai_add_test(align_node_test src/ondevice_tests/align_node_test.cpp)
dai_set_test_labels(align_node_test ondevice rvc4 ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(align_node_onhost_test src/onhost_tests/align_node_onhost_test.cpp)
    target_include_directories(align_node_onhost_test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../src)
    dai_set_test_labels(align_node_onhost_test onhost ci)
    dai_add_test(align_node_rvc4_test src/ondevice_tests/align_node_rvc4_test.cpp)
    dai_set_test_labels(align_node_rvc4_test ondevice rvc4 ci)  # RVC2 runs Align on the host
endif()

dai_add_test(script_node_test src/ondevice_tests/script_node_test.cpp)
dai_set_test_labels(script_node_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

dai_add_test(script_node_rvc4_test src/ondevice_tests/script_node_rvc4_test.cpp)
dai_set_test_labels(script_node_rvc4_test ondevice rvc4 rvc4ffc rvc4rgb ci)

dai_add_test(stereo_depth_node_test src/ondevice_tests/stereo_depth_node_test.cpp)
dai_set_test_labels(stereo_depth_node_test ondevice rvc2_all rvc4 ci)

dai_add_test(stereo_depth_alignment_test src/ondevice_tests/stereo_depth_alignment_test.cpp)
dai_set_test_labels(stereo_depth_alignment_test ondevice rvc2_all rvc4 ci noreplayci)  # A replayed camera starts no sensor to flip

dai_add_test(distortion_refinement_test src/onhost_tests/distortion_refinement_test.cpp)
dai_set_test_labels(distortion_refinement_test onhost ci)
dai_add_test(distortion_refinement_device_test src/ondevice_tests/distortion_refinement_device_test.cpp)
dai_set_test_labels(distortion_refinement_device_test ondevice rvc2_all rvc4 ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(rectification_distortion_refinement_test src/onhost_tests/rectification_distortion_refinement_test.cpp)
    dai_set_test_labels(rectification_distortion_refinement_test onhost ci)
endif()

dai_add_test(stereo_depth_distortion_refinement_test src/ondevice_tests/stereo_depth_distortion_refinement_test.cpp)
dai_set_test_labels(stereo_depth_distortion_refinement_test ondevice rvc2_all rvc4 ci)
dai_add_test(camera_distortion_refinement_test src/ondevice_tests/camera_distortion_refinement_test.cpp)
dai_set_test_labels(camera_distortion_refinement_test ondevice rvc2_all rvc4 ci noreplayci)
dai_add_test(camera_undistort_rvc4_test src/ondevice_tests/camera_undistort_rvc4_test.cpp)
dai_set_test_labels(camera_undistort_rvc4_test ondevice rvc4 ci noreplayci)

if(NOT WIN32)
    dai_add_test(distortion_refinement_store_test src/onhost_tests/distortion_refinement_store_test.cpp)
    target_sources(distortion_refinement_store_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src/DistortionRefinementStore.cpp)
    target_include_directories(distortion_refinement_store_test PRIVATE ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    dai_set_test_labels(distortion_refinement_store_test onhost ci nowindows)
endif()

dai_add_test(stereo_depth_with_network_test src/ondevice_tests/stereo_depth_with_network_test.cpp)
dai_set_test_labels(stereo_depth_with_network_test ondevice rvc2_all rvc4 ci)

dai_add_test(image_manip_mono_color_test src/onhost_tests/image_manip_mono_color_test.cpp)
dai_set_test_labels(image_manip_mono_color_test onhost ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(image_manip_regression_test src/onhost_tests/image_manip_regression_test.cpp)
    dai_set_test_labels(image_manip_regression_test onhost ci)

    dai_add_test(image_manip_undistort_crop_test src/onhost_tests/image_manip_undistort_crop_test.cpp)
    dai_set_test_labels(image_manip_undistort_crop_test onhost ci)
    foreach(name image_filters_law_test image_manip_color_law_test image_manip_config_law_test image_manip_runtime_law_test)
        dai_add_test(${name} src/onhost_tests/laws/image_manip/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
endif()

if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(image_manip_node_test src/ondevice_tests/pipeline/node/image_manip_test.cpp)
    target_compile_definitions(image_manip_node_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(image_manip_node_test ondevice rvc2_all rvc4 rvc4rgb ci)

    dai_add_test(image_manip_optimization_test src/ondevice_tests/pipeline/node/image_manip_optimization_test.cpp)
    target_compile_definitions(image_manip_optimization_test PRIVATE LENNA_PATH="${lenna_png}")
    dai_set_test_labels(image_manip_optimization_test ondevice rvc4 rvc4rgb ci)
endif()

dai_add_test(image_manip_hw_rvc4_test src/ondevice_tests/pipeline/node/image_manip_hw_rvc4_test.cpp)
dai_set_test_labels(image_manip_hw_rvc4_test ondevice rvc4 rvc4rgb ci)

dai_add_test(image_manip_history_rvc4_test src/ondevice_tests/pipeline/node/image_manip_history_rvc4_test.cpp)
dai_set_test_labels(image_manip_history_rvc4_test ondevice rvc4 rvc4rgb ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(imgframe_host_frames_test src/ondevice_tests/imgframe_host_frames_test.cpp)
    dai_set_test_labels(imgframe_host_frames_test ondevice rvc2_all rvc4 ci)
endif()

dai_add_test(benchmark_test src/ondevice_tests/pipeline/node/benchmark_test.cpp)
dai_set_test_labels(benchmark_test ondevice rvc2_all rvc4 rvc4rgb ci noreplayci)

dai_add_test(system_logger_test src/ondevice_tests/pipeline/node/system_logger_test.cpp)
dai_set_test_labels(system_logger_test ondevice rvc2_all rvc4 rvc4ffc rvc4rgb ci)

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

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(object_tracker_host_test src/onhost_tests/pipeline/node/object_tracker_test.cpp)
    target_include_directories(object_tracker_host_test PRIVATE ${PROJECT_SOURCE_DIR}/src ${PROJECT_SOURCE_DIR}/include/depthai)
    dai_set_test_labels(object_tracker_host_test onhost ci)

    dai_add_test(record_video_host_test src/onhost_tests/pipeline/node/record_video_test.cpp)
    dai_set_test_labels(record_video_host_test onhost ci)
endif()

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
        dai_set_test_labels(replay_directory_device_test ondevice rvc4 ci)
        set_tests_properties(replay_directory_device_test PROPERTIES RESOURCE_LOCK device)
        target_include_directories(replay_directory_device_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
        dai_test_uses_mcap(replay_directory_device_test)
        target_link_libraries(replay_directory_device_test PRIVATE messages)
        dai_add_test(replay_completion_device_test src/ondevice_tests/replay_completion_device_test.cpp)
        dai_set_test_labels(replay_completion_device_test ondevice rvc4 ci)
        set_tests_properties(replay_completion_device_test PROPERTIES RESOURCE_LOCK device)
        target_include_directories(replay_completion_device_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
        dai_test_uses_mcap(replay_completion_device_test)
        target_link_libraries(replay_completion_device_test PRIVATE messages)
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

if(DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_ENABLE_PROTOBUF)
    foreach(name recorder_law_test replay_cache_law_test replay_camera_law_test replay_playback_law_test replay_round_trip_law_test replay_sources_law_test)
        if(name STREQUAL "replay_camera_law_test" AND NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_MERGED_TARGET))
            continue()
        endif()
        dai_add_test(${name} src/onhost_tests/laws/replay/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
        dai_test_uses_mcap(${name})
        target_link_libraries(${name} PRIVATE messages LibArchive::LibArchive liblzma::liblzma BZip2::BZip2)
        set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}")
    endforeach()
    if(TEST replay_camera_law_test)
        set_tests_properties(replay_camera_law_test PROPERTIES PROCESSOR_AFFINITY ON)
    endif()
endif()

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

if(DEPTHAI_FETCH_ARTIFACTS)
    dai_add_test(video_encoder_test src/ondevice_tests/video_encoder_test.cpp)
    dai_set_test_labels(video_encoder_test ondevice rvc2 usb rvc4 rvc4ffc rvc4rgb ci)
    target_compile_definitions(video_encoder_test PRIVATE VIDEO_PATH="${construction_vest}")
endif()

dai_add_test(video_encoder_latency_test src/ondevice_tests/video_encoder_latency_test.cpp)
dai_set_test_labels(video_encoder_latency_test ondevice rvc4 rvc4ffc rvc4rgb ci noreplayci)

dai_add_test(xlink_test src/ondevice_tests/xlink_test.cpp)
dai_set_test_labels(xlink_test ondevice rvc2_all rvc4 rvc4rgb ci)
dai_add_test(xlink_rx_memory_test src/ondevice_tests/xlink_rx_memory_test.cpp)
dai_set_test_labels(xlink_rx_memory_test ondevice rvc2_all ci)

dai_add_test(runtime_calibration_test src/ondevice_tests/runtime_calibration_test.cpp)
dai_set_test_labels(runtime_calibration_test ondevice rvc2_all rvc4 rvc4rgb ci)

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

dai_add_test(neural_assisted_stereo_node_test src/ondevice_tests/pipeline/node/neural_assisted_stereo_node_test.cpp)
dai_set_test_labels(neural_assisted_stereo_node_test ondevice rvc4 ci)

dai_add_test(gate_node_test src/ondevice_tests/pipeline/node/gate_node_tests.cpp)
dai_set_test_labels(gate_node_test ondevice rvc4 rvc2_all ci noreplayci)

dai_add_test(auto_calibration_test src/ondevice_tests/pipeline/node/auto_calibration_test.cpp)
dai_set_test_labels(auto_calibration_test ondevice rvc4 rvc2_all ci)
dai_add_test(auto_calibration_stall_test src/ondevice_tests/pipeline/node/auto_calibration_stall_test.cpp)
dai_set_test_labels(auto_calibration_stall_test ondevice rvc4 rvc2_all ci noreplayci)  # replayed cameras bypass the ISP pool that this test drains

dai_add_test(crashdump_test src/ondevice_tests/crashdump_test.cpp)
dai_set_test_labels(crashdump_test ondevice rvc2_all rvc4 ci noreplayci)
dai_add_test(device_close_after_failed_reconnect_test src/ondevice_tests/device_close_after_failed_reconnect_test.cpp)
dai_set_test_labels(device_close_after_failed_reconnect_test ondevice rvc2 poe ci noreplayci nousb)

set(FILTER_TEST_DIR src/onhost_tests/pipeline/node)
foreach(name img_detections_filter_test img_detections_filter_panorama_test img_detections_filter_errors_test)
    dai_add_test(${name} ${FILTER_TEST_DIR}/${name}.cpp)
    dai_set_test_labels(${name} onhost ci)
endforeach()

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    dai_add_test(img_detections_filter_stitching_test ${FILTER_TEST_DIR}/img_detections_filter_stitching_test.cpp)
    dai_set_test_labels(img_detections_filter_stitching_test onhost ci)
endif()

dai_add_test(img_detections_filter_device_test src/ondevice_tests/pipeline/node/img_detections_filter_device_test.cpp)
dai_set_test_labels(img_detections_filter_device_test ondevice rvc2_all rvc4 rvc4ffc ci)

if(DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name filter_model_law_test filter_node_law_test filter_panorama_law_test filter_stitching_law_test)
        dai_add_test(${name} src/onhost_tests/laws/detections_filter/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
    endforeach()
endif()

set(LAW_TEST_DIR src/onhost_tests/laws)

# The device code of the library with a fake camera (src/helpers/fake_camera.hpp). Only Linux has a local address for each camera
# The test beds switch pipeline debugging on for all tests. It adds nodes to each pipeline, and these tests compare the exact graph
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND DEPTHAI_HAVE_OPENCV_SUPPORT)
    foreach(name bootloader_law_test connection_law_test crash_law_test device_calls_law_test device_eeprom_law_test device_files_law_test
                 device_life_law_test device_open_law_test device_streams_law_test gate_law_test health_check_law_test pipeline_law_test)
        dai_add_test(${name} ${LAW_TEST_DIR}/device/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
        set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT "DEPTHAI_CACHE_DIR=${CMAKE_CURRENT_BINARY_DIR}/law_cache/${name}" "DEPTHAI_PIPELINE_DEBUGGING=0")
    endforeach()
    target_link_libraries(gate_law_test PRIVATE httplib::httplib)
endif()

if(UNIX AND DEPTHAI_HAVE_OPENCV_SUPPORT AND DEPTHAI_MERGED_TARGET)
    set(RVC4_FIRMWARE_DIR ${PROJECT_SOURCE_DIR}/device/rvc4/src)
    foreach(name feature_tracker_law_test recording_store_law_test time_sync_law_test tof_bleeding_filter_law_test)
        dai_add_test(${name} ${LAW_TEST_DIR}/firmware/${name}.cpp)
        dai_set_test_labels(${name} onhost ci)
        target_include_directories(${name} PRIVATE ${RVC4_FIRMWARE_DIR})
    endforeach()
    target_sources(feature_tracker_law_test PRIVATE ${RVC4_FIRMWARE_DIR}/pipeline/node/FeatureTracker/FeatureTrackerRvc4.cpp)
    target_sources(recording_store_law_test PRIVATE ${RVC4_FIRMWARE_DIR}/utilities/RecordingStoreDevice.cpp)
    target_sources(time_sync_law_test PRIVATE ${RVC4_FIRMWARE_DIR}/Timesync.cpp)
    set_source_files_properties(${RVC4_FIRMWARE_DIR}/Timesync.cpp PROPERTIES COMPILE_DEFINITIONS
        "XLinkOpenStream=fakeOpenStream;XLinkWriteData=fakeWriteData;XLinkReadData=fakeReadData;XLinkReleaseData=fakeReleaseData")
    target_sources(tof_bleeding_filter_law_test PRIVATE ${RVC4_FIRMWARE_DIR}/pipeline/node/ToF/BleedingFilter.cpp)
    find_package(TBB CONFIG QUIET)
    if(TARGET TBB::tbb AND NOT SANITIZE_THREAD)
        dai_add_test(vpp_law_test ${LAW_TEST_DIR}/firmware/vpp_law_test.cpp)
        dai_set_test_labels(vpp_law_test onhost ci)
        target_include_directories(vpp_law_test PRIVATE ${RVC4_FIRMWARE_DIR})
        target_sources(vpp_law_test PRIVATE ${RVC4_FIRMWARE_DIR}/pipeline/node/Vpp/VppImpl.cpp)
        target_link_libraries(vpp_law_test PRIVATE TBB::tbb)
    else()
        message(STATUS "vpp_law_test is not built: it needs TBB, and TBB gives false reports with the thread sanitizer")
    endif()
endif()

dai_add_test(align_interpolation_test src/ondevice_tests/align_interpolation_test.cpp)
dai_set_test_labels(align_interpolation_test ondevice rvc4 rvc4ffc ci)

if(UNIX)
    dai_add_test(asset_storage_link_drop_test src/ondevice_tests/asset_storage_link_drop_test.cpp)
    dai_set_test_labels(asset_storage_link_drop_test ondevice rvc4 rvc4ffc ci noreplayci nousb)
endif()

# PoE link reset: the host must close its XLink socket (RVC2 PoE and RVC4 over TCP/IP, connect(AF_UNSPEC) resets a TCP socket only on Linux)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    dai_add_test(poe_link_reset_test src/ondevice_tests/poe_link_reset_test.cpp)
    dai_set_test_labels(poe_link_reset_test ondevice rvc2 poe rvc4 rvc4ffc ci noreplayci nousb)
endif()

dai_add_test(device_os_version_test src/ondevice_tests/device_os_version_test.cpp)
dai_set_test_labels(device_os_version_test ondevice rvc2_all rvc4 ci noreplayci)

foreach(t replay_test replay_node_test replay_node_host_test record_node_host_test record_video_host_test
          replay_node_catalog_device_test record_node_catalog_device_test replay_prepare_timeout_device_test replay_directory_device_test
          replay_completion_device_test camera_replay_geometry_test)
    if(TEST ${t})
        set_property(TEST ${t} APPEND PROPERTY ENVIRONMENT "DEPTHAI_REPLAY_CACHE=${CMAKE_CURRENT_BINARY_DIR}/replay_cache/${t}")
    endif()
endforeach()
