# Prevent from being configured
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    message(FATAL_ERROR "Use projects root CMakeLists.txt to configure")
endif()

# Add options
option(DEPTHAI_PYTHON_TEST_EXAMPLES "Test examples - examples will be ran as a part of the test suite" OFF)
option(DEPTHAI_PYTHON_INSTALL_EXAMPLE_REQUIREMENTS "Install Python example dependencies and download all models during builds" ON)

# Specify path separator
set(SYS_PATH_SEPARATOR ";")
if(UNIX)
    set(SYS_PATH_SEPARATOR ":")
endif()

set(TARGET_NAME "depthai")
set(DEPTHAI_PYTHON_EXAMPLE_RUNNER "${CMAKE_CURRENT_LIST_DIR}/../../bindings/python/tests/run_example.py")
set(DEPTHAI_PYTHON_EXAMPLE_RUNNER_ARGS "")
if(DEPTHAI_PYTHON_TEST_SKIP_MISSING_DEPENDENCIES)
    list(APPEND DEPTHAI_PYTHON_EXAMPLE_RUNNER_ARGS --skip-missing-dependencies)
endif()

# Regexes for example test failure
set(STRICT_EXAMPLE_TEST_FAIL_REGEX "\\[warning\\];\\[error\\];\\[critical\\]")
set(NO_DEVICE_SKIP_REGEX "No device found after .* skipping test")
set(RELAXED_EXAMPLE_TEST_FAIL_REGEX "\\[error\\];\\[critical\\]")

# Add a target to install_requirements (added to ALL)
# For windows we don't install open3d-cpu
if(NOT DEPTHAI_PYTHON_INSTALL_EXAMPLE_REQUIREMENTS)
    add_custom_target(install_requirements)
elseif(WIN32)
    add_custom_target(install_requirements ALL
        COMMAND ${PYTHON_EXECUTABLE} "${CMAKE_CURRENT_LIST_DIR}/install_requirements.py" "--skip_depthai"
        DEPENDS ${TARGET_NAME}
        VERBATIM
        COMMAND_EXPAND_LISTS
    )
else()
    add_custom_target(install_requirements ALL
        COMMAND ${PYTHON_EXECUTABLE} "${CMAKE_CURRENT_LIST_DIR}/install_requirements.py" "--skip_depthai" "--install_rerun" "--install_open3d_cpu"
        DEPENDS ${TARGET_NAME}
        VERBATIM
        COMMAND_EXPAND_LISTS
    )
endif()

# Function for adding new python test
function(add_python_example example_name python_script_path)
    # Modify example name to signify that its Python based
    set(example_name "py_${example_name}")

    # parse the rest of the arguments
    set(arguments ${ARGV})
    list(REMOVE_AT arguments 0 1)

    # Creates a target (python my_test [args])
    add_custom_target(${example_name}
        ${CMAKE_COMMAND} -E env
        # Environment variables
        # PATH (dlls)
        "PATH=${HUNTER_INSTALL_PREFIX}/bin${SYS_PATH_SEPARATOR}$ENV{PATH}"
        # Python path (to find compiled module)
        "PYTHONPATH=$<TARGET_FILE_DIR:${TARGET_NAME}>${SYS_PATH_SEPARATOR}${DEPTHAI_PYTHON_TEST_EXTRA_PATH}${SYS_PATH_SEPARATOR}$ENV{PYTHONPATH}"
        "DEPTHAI_SEARCH_TIMEOUT=20000"
        "DEPTHAI_CONNECT_TIMEOUT=10000"
        "DEPTHAI_RECONNECT_TIMEOUT=0"
        # ASAN in case of sanitizers
        "${ASAN_ENVIRONMENT_VARS}"
        ${DEPTHAI_PYTHON_TEST_ENVIRONMENT}
        # Example
        ${PYTHON_EXECUTABLE} ${DEPTHAI_PYTHON_EXAMPLE_RUNNER} ${DEPTHAI_PYTHON_EXAMPLE_RUNNER_ARGS}
        ${CMAKE_CURRENT_LIST_DIR}/${python_script_path} ${ARGN}
        DEPENDS ${TARGET_NAME} install_requirements
        VERBATIM
        COMMAND_EXPAND_LISTS
    )

    if(DEPTHAI_PYTHON_TEST_EXAMPLES)

        set(_python_sanitizer_cmd "")
        set(_outer_sanitizer_env ${ASAN_ENVIRONMENT_VARS})
        if(UNIX AND ASAN_ENVIRONMENT_VARS)
            # Apply sanitizer preload directly to Python via POSIX `env` (which execs in-place so
            # test_wrapper's SIGINT reaches Python) instead of wrapping `cmake -P`, which deadlocks under TSan.
            set(_python_sanitizer_cmd env ${ASAN_ENVIRONMENT_VARS})
            set(_outer_sanitizer_env "")
        endif()

        # Adds test with 5 seconds timeout and bumps all python warnings to errors
        add_test(NAME ${example_name} COMMAND
            ${CMAKE_COMMAND} -E env
            "PATH=${HUNTER_INSTALL_PREFIX}/bin${SYS_PATH_SEPARATOR}$ENV{PATH}"
            "PYTHONPATH=$<TARGET_FILE_DIR:${TARGET_NAME}>${SYS_PATH_SEPARATOR}${DEPTHAI_PYTHON_TEST_EXTRA_PATH}${SYS_PATH_SEPARATOR}$ENV{PYTHONPATH}"
            "DEPTHAI_SEARCH_TIMEOUT=20000"
            "DEPTHAI_CONNECT_TIMEOUT=10000"
            "DEPTHAI_RECONNECT_TIMEOUT=0"
            ${_outer_sanitizer_env}
            ${DEPTHAI_PYTHON_TEST_ENVIRONMENT}

            ${CMAKE_COMMAND}
            -DFORCE_TIMEOUT_SECONDS=300
            -P ${CMAKE_CURRENT_LIST_DIR}/../cpp/cmake/ExecuteTestTimeout.cmake
            --
            $<TARGET_FILE:test_wrapper>
            40 # A timeout to terminate the test when sucessful
            ${_python_sanitizer_cmd}
            ${PYTHON_EXECUTABLE}
            -Werror
            ${DEPTHAI_PYTHON_EXAMPLE_RUNNER}
            ${DEPTHAI_PYTHON_EXAMPLE_RUNNER_ARGS}
            "${CMAKE_CURRENT_LIST_DIR}/${python_script_path}"
            ${arguments}
        )

        add_dependencies(${example_name} test_wrapper)

        # Sets a regex catching any logged warnings, errors or critical (coming either from device or host)
        set_tests_properties (${example_name} PROPERTIES FAIL_REGULAR_EXPRESSION "${STRICT_EXAMPLE_TEST_FAIL_REGEX}")

        set_tests_properties (${example_name} PROPERTIES
            SKIP_REGULAR_EXPRESSION "${NO_DEVICE_SKIP_REGEX};SKIP: optional Python dependency"
            LABELS "python_example"
            TIMEOUT 310
        )

    endif()

endfunction()


# Function for setting test labels, including label shortcuts
function(dai_set_example_test_labels example_name)
    # If not testing examples, return
    if(NOT DEPTHAI_PYTHON_TEST_EXAMPLES)
        return()
    endif()

    # Modify example name to match the one created by add_python_example
    set(example_name "py_${example_name}")
    set(expanded_labels "")
    foreach(label IN LISTS ARGN)
        if(label STREQUAL "rvc2_all")
            list(APPEND expanded_labels "rvc2" "poe" "usb")
        else()
            list(APPEND expanded_labels ${label})
        endif()
    endforeach()
    # Add "cpp_example" label
    list(APPEND expanded_labels "python_example")
    set_tests_properties(${example_name} PROPERTIES LABELS "${expanded_labels}")
endfunction()

if(DEPTHAI_PYTHON_TEST_EXAMPLES AND DEPTHAI_PYTHON_INSTALL_EXAMPLE_REQUIREMENTS)

    set(_install_req_sanitizer_cmd "")
    set(_install_req_outer_sanitizer_env ${ASAN_ENVIRONMENT_VARS})
    if(UNIX AND ASAN_ENVIRONMENT_VARS)
        set(_install_req_sanitizer_cmd env ${ASAN_ENVIRONMENT_VARS})
        set(_install_req_outer_sanitizer_env "")
    endif()

    # Adds install requirements test with 5 minute timeout
    add_test(NAME install_requirements COMMAND
        ${CMAKE_COMMAND} -E env
        # PATH (dlls)
        "PATH=${HUNTER_INSTALL_PREFIX}/bin${SYS_PATH_SEPARATOR}$ENV{PATH}"
        # Python path (to find compiled module)
        "PYTHONPATH=$<TARGET_FILE_DIR:${TARGET_NAME}>${SYS_PATH_SEPARATOR}$ENV{PYTHONPATH}"
        # Sanitizer env vars (applied directly to Python on Unix to avoid wrapping cmake -P)
        ${_install_req_outer_sanitizer_env}
        ${CMAKE_COMMAND} -DFORCE_TIMEOUT_SECONDS=300 -P ${CMAKE_CURRENT_LIST_DIR}/../cpp/cmake/ExecuteTestTimeout.cmake --

        # Actual script to run
        ${_install_req_sanitizer_cmd}
        ${PYTHON_EXECUTABLE} "${CMAKE_CURRENT_LIST_DIR}/install_requirements.py" "--skip_depthai"
    )

    # Sets a regex catching any logged warnings, errors or critical (coming either from device or host)
    set_tests_properties (install_requirements PROPERTIES FAIL_REGULAR_EXPRESSION "${STRICT_EXAMPLE_TEST_FAIL_REGEX}")

endif()

function(dai_example_test_relax_fail_regex example_name)
    set(example_name "py_${example_name}")
    if(DEPTHAI_PYTHON_TEST_EXAMPLES AND TEST ${example_name})
        set_tests_properties(${example_name} PROPERTIES FAIL_REGULAR_EXPRESSION "${RELAXED_EXAMPLE_TEST_FAIL_REGEX}")
    endif()
endfunction()

if(DEPTHAI_BUILD_BETA)
    add_python_example(beta_classification_parser Beta/classification_parser.py)
    add_python_example(beta_classification_sequence_parser Beta/classification_sequence_parser.py)
    add_python_example(beta_embeddings_parser Beta/embeddings_parser.py)
    add_python_example(beta_fastsam_parser Beta/fastsam_parser.py)
    add_python_example(beta_hrnet_parser Beta/hrnet_parser.py)
    add_python_example(beta_image_output_parser Beta/image_output_parser.py)
    add_python_example(beta_keypoint_parser Beta/keypoint_parser.py)
    add_python_example(beta_lane_detection_parser Beta/lane_detection_parser.py)
    add_python_example(beta_map_output_parser Beta/map_output_parser.py)
    add_python_example(beta_mlsd_parser Beta/mlsd_parser.py)
    add_python_example(beta_mp_palm_detection_parser Beta/mp_palm_detection_parser.py)
    add_python_example(beta_pp_text_detection_parser Beta/pp_text_detection_parser.py)
    add_python_example(beta_scrfd_parser Beta/scrfd_parser.py)
    add_python_example(beta_superanimal_parser Beta/superanimal_parser.py)
    add_python_example(beta_yunet_parser Beta/yunet_parser.py)
endif()


## Camera output
add_python_example(camera_output Camera/camera_output.py)
dai_set_example_test_labels(camera_output ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(camera_all Camera/camera_all.py)
dai_set_example_test_labels(camera_all ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(camera_multiple_outputs Camera/camera_multiple_outputs.py 640 480 0 30 CAM_A 300 300 0 30 CAM_A 300 300 1 30 CAM_A)
dai_set_example_test_labels(camera_multiple_outputs ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(camera_raw Camera/camera_raw.py)
dai_set_example_test_labels(camera_raw ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(camera_roi_exposure_focus Camera/camera_roi_exposure_focus.py)
dai_set_example_test_labels(camera_roi_exposure_focus ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(camera_still_max_res Camera/camera_still_max_res.py)
dai_set_example_test_labels(camera_still_max_res ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(camera_max_resolution Camera/camera_max_resolution.py)
dai_set_example_test_labels(camera_max_resolution ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(camera_undistortion Camera/camera_undistortion.py)
dai_set_example_test_labels(camera_undistortion ondevice rvc2_all rvc4 ci)

add_python_example(camera_hdr Camera/camera_hdr.py)
dai_set_example_test_labels(camera_hdr ondevice rvc4 rvc4rgb ci)

## GPUStereo
add_python_example(gpu_stereo_rvc4 RVC4/GPUStereo/gpu_stereo.py)
dai_set_example_test_labels(gpu_stereo_rvc4 ondevice rvc4 ci nowindows)

add_python_example(gpu_stereo_support_rvc4 RVC4/GPUStereo/check_gpu_stereo_support.py)
dai_set_example_test_labels(gpu_stereo_support_rvc4 ondevice rvc4 ci nowindows)

## AprilTags
add_python_example(april_tags_12mp AprilTags/april_tags_12mp.py)
dai_set_example_test_labels(april_tags_12mp ondevice rvc2_all rvc4 rvc4rgb ci nowindows)

add_python_example(april_tags AprilTags/april_tags.py)
dai_set_example_test_labels(april_tags ondevice rvc2_all rvc4 rvc4rgb ci nowindows)

add_python_example(april_tags_replay AprilTags/april_tags_replay.py)
dai_set_example_test_labels(april_tags_replay ondevice rvc2_all rvc4 rvc4rgb ci nowindows)

## Detection network
add_python_example(detection_network DetectionNetwork/detection_network.py)
dai_set_example_test_labels(detection_network ondevice rvc2_all rvc4 rvc4rgb ci)
add_python_example(detection_network_remap DetectionNetwork/detection_network_remap.py)
dai_set_example_test_labels(detection_network ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(detection_network_replay_rvc4 DetectionNetwork/detection_network_replay.py --webSocketPort 8761 --httpPort 8071)
dai_set_example_test_labels(detection_network_replay_rvc4 ondevice rvc4 rvc4rgb ci)

add_python_example(detection_network_replay_rvc2 DetectionNetwork/detection_network_replay.py --webSocketPort 8762 --httpPort 8072)
dai_set_example_test_labels(detection_network_replay_rvc2 ondevice rvc2 usb rvc4rgb ci)

## Host nodes
add_python_example(display HostNodes/display.py)
dai_set_example_test_labels(display ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(threaded_host_nodes HostNodes/threaded_host_nodes.py)
dai_set_example_test_labels(threaded_host_nodes ondevice rvc2_all rvc4 rvc4rgb ci)

## ImageManip
add_python_example(image_manip_multi_ops ImageManip/image_manip_multi_ops.py)
dai_set_example_test_labels(image_manip_multi_ops ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(image_manip_resize ImageManip/image_manip_resize.py)
dai_set_example_test_labels(image_manip_resize ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(image_manip_remap ImageManip/image_manip_remap.py)
dai_set_example_test_labels(image_manip_remap ondevice rvc2_all rvc4 rvc4rgb ci)

## Misc
add_python_example(reconnect_callback Misc/AutoReconnect/reconnect_callback.py)
dai_set_example_test_labels(reconnect_callback ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(health_check Misc/HealthCheck/health_check.py)
dai_set_example_test_labels(health_check ondevice rvc2_all rvc4 rvc4rgb ci)
# The power supply check drives the IR dot projector and flood light to full intensity. On boards with a combined IR
# power budget (OAK-D Pro PoE), the firmware caps the sum and logs a [warning] for each step. Fail only on host warnings.
if(DEPTHAI_PYTHON_TEST_EXAMPLES AND TEST py_health_check)
    set_tests_properties(py_health_check PROPERTIES
        FAIL_REGULAR_EXPRESSION "\\[(depthai|host)\\] \\[warning\\];AutoCalibration is initialized;${RELAXED_EXAMPLE_TEST_FAIL_REGEX}"
        ENVIRONMENT "DEPTHAI_LEVEL=info")
endif()

add_python_example(runtime_health Misc/HealthCheck/runtime_health.py)
dai_set_example_test_labels(runtime_health ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(get_pipeline_state Misc/PipelineDebugging/get_pipeline_state.py)
dai_set_example_test_labels(get_pipeline_state ondevice rvc2_all rvc4 ci)

add_python_example(node_pipeline_events Misc/PipelineDebugging/node_pipeline_events.py)
dai_set_example_test_labels(node_pipeline_events ondevice rvc4 ci)

## SystemLogger
add_python_example(system_logger Misc/SystemLogger/system_logger.py)
dai_set_example_test_labels(system_logger ondevice rvc2_all rvc4 ci)

## EdgeDetector
add_python_example(edge_detector RVC2/EdgeDetector/edge_detector.py)
dai_set_example_test_labels(edge_detector ondevice rvc2_all ci)

## Vpp
add_python_example(virtual_patern_projection Vpp/virtual_patern_projection.py)
add_python_example(tof_stereo_vpp Vpp/tof_stereo_vpp.py)
dai_set_example_test_labels(virtual_patern_projection ondevice rvc4 ci)

## RGBD
add_python_example(rgbd RGBD/rgbd.py)
dai_set_example_test_labels(rgbd ondevice rvc2_all rvc4 ci nowindows)

add_python_example(visualizer_rgbd RGBD/visualizer_rgbd.py)
dai_set_example_test_labels(visualizer_rgbd ondevice rvc2 usb rvc4 ci nowindows)

add_python_example(visualizer_rgbd_autocreate RGBD/visualizer_rgbd_autocreate.py)
dai_set_example_test_labels(visualizer_rgbd_autocreate ondevice rvc2 usb rvc4 ci nowindows)

add_python_example(rgbd_o3d RGBD/rgbd_o3d.py)
dai_set_example_test_labels(rgbd_o3d ondevice rvc2_all rvc4 ci nowindows)

add_python_example(rgbd_pcl_processing RGBD/rgbd_pcl_processing.py)
dai_set_example_test_labels(rgbd_pcl_processing ondevice rvc2_all rvc4 ci nowindows)

add_python_example(person_crop_out Misc/DigitalZoom/person_crop_out.py)
dai_set_example_test_labels(person_crop_out ondevice rvc2_all rvc4 rvc4rgb ci)

## NeuralNetwork
add_python_example(neural_network NeuralNetwork/neural_network.py)
dai_set_example_test_labels(neural_network ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(neural_network_multi_input_combined NeuralNetwork/neural_network_multi_input_combined.py)
dai_set_example_test_labels(neural_network_multi_input_combined ondevice rvc2_all rvc4 rvc4rgb ci)

add_python_example(neural_network_multi_input NeuralNetwork/neural_network_multi_input.py)
dai_set_example_test_labels(neural_network_multi_input ondevice rvc2_all rvc4 rvc4rgb ci)

## Spatial detection network
add_python_example(spatial_detection SpatialDetectionNetwork/spatial_detection.py)
dai_set_example_test_labels(spatial_detection ondevice rvc2_all rvc4 ci)

## StereoDepth
add_python_example(stereo StereoDepth/stereo.py)
dai_set_example_test_labels(stereo ondevice rvc2_all rvc4 ci)

add_python_example(stereo_depth_from_host StereoDepth/stereo_depth_from_host.py)
dai_set_example_test_labels(stereo_depth_from_host ondevice rvc2_all rvc4 ci)

## Depth (dai.node.Depth composite)
add_python_example(unified_depth Depth/unified_depth.py)
dai_set_example_test_labels(unified_depth ondevice rvc2_all rvc4 ci)

add_python_example(depth_rgb_align Depth/depth_rgb_align.py)
dai_set_example_test_labels(depth_rgb_align ondevice rvc2_all rvc4 ci)

## VideoEncoder
add_python_example(video_encoder VideoEncoder/video_encode.py)
dai_set_example_test_labels(video_encoder ondevice rvc2_all rvc4 rvc4rgb ci)

## SpatialLocationCalculator
add_python_example(spatial_location_calculator SpatialLocationCalculator/spatial_location_calculator.py)
dai_set_example_test_labels(spatial_location_calculator ondevice rvc2_all rvc4 ci)

## ImageAlign
add_python_example(depth_align ImageAlign/depth_align.py)
dai_set_example_test_labels(depth_align ondevice rvc2_all rvc4 ci)

## Align
add_python_example(img_detections_align Align/img_detections_align.py)
dai_set_example_test_labels(img_detections_align ondevice rvc4 ci)
add_python_example(custom_message_align Align/custom_message_align.py)
dai_set_example_test_labels(custom_message_align ondevice rvc2_all rvc4 ci)
add_python_example(depth_image_align Align/depth_image_align.py)
dai_set_example_test_labels(depth_image_align ondevice rvc2_all rvc4 ci)

## Visualizer

# Split into two examples for RVC2 and RVC4 since the tests are run concurrently, to avoid port conflicts
# Skip windows, since it asks for user input for the firewall
add_python_example(visualizer_rvc4 Visualizer/visualizer_yolo.py --webSocketPort 8765 --httpPort 8082)
dai_set_example_test_labels(visualizer_rvc4 ondevice rvc4 rvc4rgb ci nowindows)

add_python_example(visualizer_encoded_rvc4 Visualizer/visualizer_encoded.py --webSocketPort 8765 --httpPort 8082)
dai_set_example_test_labels(visualizer_encoded_rvc4 ondevice rvc4 rvc4rgb ci nowindows)

add_python_example(visualizer_rvc2 Visualizer/visualizer_yolo.py --webSocketPort 8766 --httpPort 8081)
dai_set_example_test_labels(visualizer_rvc2 ondevice rvc2 usb ci nowindows)

add_python_example(visualizer_encoded_rvc2 Visualizer/visualizer_encoded.py --webSocketPort 8766 --httpPort 8081)
dai_set_example_test_labels(visualizer_encoded_rvc2 ondevice rvc2 usb ci nowindows)

add_python_example(custom_services Visualizer/custom_services.py)
dai_set_example_test_labels(custom_services ondevice rvc2_all rvc4 rvc4rgb ci nowindows) # Host-only test


## Script node
add_python_example(script_simple Script/script_simple.py)
dai_set_example_test_labels(script_simple ondevice rvc2_all rvc4 rvc4rgb ci)
dai_example_test_relax_fail_regex(script_simple)

add_python_example(script_all_cameras Script/script_switch_all_cameras.py)
dai_set_example_test_labels(script_all_cameras ondevice rvc2_all rvc4 rvc4rgb ci)

## Sync node
add_python_example(sync_runtime_config Sync/sync_runtime_config.py)
dai_set_example_test_labels(sync_runtime_config ondevice rvc2_all rvc4 ci)

## Benchmark node
add_python_example(benchmark_node Benchmark/benchmark_simple.py)
dai_set_example_test_labels(benchmark_node ondevice rvc2_all rvc4 rvc4rgb ci)
dai_example_test_relax_fail_regex(benchmark_node)

add_python_example(benchmark_cameras Benchmark/benchmark_camera.py)
dai_set_example_test_labels(benchmark_cameras ondevice rvc2_all rvc4 rvc4rgb ci)
dai_example_test_relax_fail_regex(benchmark_cameras)

add_python_example(benchmark_nn Benchmark/benchmark_nn.py)
dai_set_example_test_labels(benchmark_nn ondevice rvc2_all rvc4 rvc4rgb ci)

# IMU node
add_python_example(imu_gyroscope_accelerometer IMU/imu_gyroscope_accelerometer.py)
dai_set_example_test_labels(imu_gyroscope_accelerometer rvc2_all rvc4 rvc4rgb ci)
# On slow hosts the examples warns that batch size is too small
dai_example_test_relax_fail_regex(imu_gyroscope_accelerometer)

add_python_example(imu_rotation_vector IMU/imu_rotation_vector.py)
dai_set_example_test_labels(imu_rotation_vector ondevice rvc2_all rvc4 rvc4rgb ci)

## Rectification
add_python_example(rectification Rectification/rectification.py)
dai_set_example_test_labels(rectification ondevice rvc2_all rvc4 ci)

# Warp node
add_python_example(warp_mesh Warp/warp_mesh.py)
dai_set_example_test_labels(warp_mesh rvc2_all rvc4 rvc4rgb ci)

# Feature tracker
add_python_example(feature_tracker FeatureTracker/feature_tracker.py)
dai_set_example_test_labels(feature_tracker rvc2_all rvc4 rvc4rgb ci)

# Object tracker
add_python_example(object_tracker ObjectTracker/object_tracker.py)
dai_set_example_test_labels(object_tracker ondevice rvc2_all rvc4 ci)
add_python_example(object_tracker_replay ObjectTracker/object_tracker_replay.py)
dai_set_example_test_labels(object_tracker_replay ondevice rvc2_all rvc4 ci)
add_python_example(object_tracker_remap ObjectTracker/object_tracker_remap.py)
dai_set_example_test_labels(object_tracker_remap ondevice rvc2_all rvc4 ci)

# ImageFilters
add_python_example(image_filters StereoDepth/stereo_depth_filters.py)
dai_set_example_test_labels(image_filters rvc2_all rvc4 ci)

# DynamicCalibration
if(DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    add_python_example(calibration_integration DynamicCalibration/calibration_integration.py)
    dai_set_example_test_labels(calibration_integration ondevice rvc2_all rvc4 ci)

    add_python_example(calibration_quality_dynamic DynamicCalibration/calibration_quality_dynamic.py)
    dai_set_example_test_labels(calibration_quality_dynamic ondevice rvc2_all rvc4 ci)

    add_python_example(calibration_dynamic DynamicCalibration/calibration_dynamic.py)
    dai_set_example_test_labels(calibration_dynamic ondevice rvc2_all rvc4 ci)
endif()

## NeuralAssistedStereo
add_python_example(neural_assisted_stereo NeuralAssistedStereo/neural_assisted_stereo.py)
dai_set_example_test_labels(neural_assisted_stereo ondevice rvc4 ci)

# Ips output
add_python_example(camera_isp Camera/camera_isp.py)
dai_set_example_test_labels(camera_isp rvc2_all rvc4 ci)

## PointCloud
add_python_example(pointcloud PointCloud/point_cloud.py)
dai_set_example_test_labels(pointcloud ondevice rvc4 ci)

add_python_example(pointcloud_showcase PointCloud/point_cloud_showcase.py)
dai_set_example_test_labels(pointcloud_showcase ondevice rvc4 ci)

add_python_example(pointcloud_visualizer PointCloud/point_cloud_visualizer.py)
dai_set_example_test_labels(pointcloud_visualizer ondevice rvc4 ci nowindows)

# Needs at least two devices and a multi-device calibration: registered without labels so it never runs in CI
if(DEPTHAI_BUILD_BETA)
    add_python_example(multi_device_point_cloud PointCloud/multi_device_point_cloud.py)
endif()

# Replay examples. No CI labels: replay_on_camera needs a device and a recording,
# and replay_to_processing needs a recording path.
add_python_example(replay_on_camera RecordReplay/replay_on_camera.py)
add_python_example(replay_to_processing RecordReplay/replay_to_processing.py)

# Multi-device examples: registered without labels so they never run in CI
# (they need at least two devices; the CI test wrapper pins to a single device)
add_python_example(multi_device_cam_sync MultiDevice/multi_device_cam_sync.py)
add_python_example(multi_device_frame_sync MultiDevice/multi_device_frame_sync.py --ptp-sync)
add_python_example(multi_device_stream MultiDevice/multi_device_stream.py)
add_python_example(device_to_device_relay MultiDevice/device_to_device_relay.py)

# Multi-device calibration examples: also multi-device, so no CI labels
if(DEPTHAI_BUILD_BETA AND DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT)
    add_python_example(multi_device_calibration MultiDeviceCalibration/multi_device_calibration.py)
    add_python_example(multi_device_calibration_constraints MultiDeviceCalibration/multi_device_calibration_constraints.py)
endif()
