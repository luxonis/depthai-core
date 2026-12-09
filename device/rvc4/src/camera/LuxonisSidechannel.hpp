#pragma once

#include <cstdint>
#include <iostream>
#include <mutex>
#include <optional>
#include <thread>
#include <type_traits>

#include "luxonis_sidechannel_data.h"

using lux_sc_sensor_get_fsync_falling_edge_fn = int32_t (*)(const uint32_t depthai_socket);  // 1 falling, 0 rising, -1 no sensor
#ifdef LUX_SC_SENSOR_GET_FSYNC_FALLING_EDGE_SYMBOL
static_assert(std::is_same_v<lux_sc_sensor_get_fsync_falling_edge_fn, lux_sc_sensor_get_fsync_falling_edge_cb_t>);
#endif
using lux_sc_sensor_get_fsync_slave_supported_fn = int32_t (*)(const uint32_t depthai_socket);  // 1 supported, 0 not, -1 no sensor
#ifdef LUX_SC_SENSOR_GET_FSYNC_SLAVE_SUPPORTED_SYMBOL
static_assert(std::is_same_v<lux_sc_sensor_get_fsync_slave_supported_fn, lux_sc_sensor_get_fsync_slave_supported_cb_t>);
#endif
using lux_sc_sensor_get_temperature_supported_fn = int32_t (*)(const uint32_t depthai_socket);  // 1 supported, 0 not, -1 no sensor
#ifdef LUX_SC_SENSOR_GET_TEMPERATURE_SUPPORTED_SYMBOL
static_assert(std::is_same_v<lux_sc_sensor_get_temperature_supported_fn, lux_sc_sensor_get_temperature_supported_cb_t>);
#endif
#include "utilities/ErrorMacros.hpp"
#include "camera/CameraSingleton.hpp"

class LuxonisSidechannel {
   public:
    struct operations {  // Members can be NULL on old sidechannel versions: check before calling
        lux_sc_camera_mode_set_cb_t camera_mode_set;
        lux_sc_camera_mode_set_v2_cb_t camera_mode_set_v2;
        lux_sc_camera_sockets_config_cb_t camera_sockets_config;
        lux_sc_camera_lens_pos_set_cb_t camera_lens_pos_set;
        lux_sc_sensor_register_control_cb_t sensor_register_control;
        lux_sc_camera_tuning_update_cb_t camera_tuning_update;
        lux_sc_camera_socket_for_csi_get_cb_t camera_socket_for_csi_get;
        lux_sc_sensors_get_cb_t sensors_get;
        lux_sc_sensor_get_error_gpio_cb_t sensor_get_error_gpio;
        lux_sc_sensor_err_cb_add_t sensor_err_cb_add;
        lux_sc_sensor_err_cb_rm_t sensor_err_cb_rm;
        lux_sc_camera_brightness_set_cb_t camera_brightness_set;
        lux_sc_sensor_get_fsync_falling_edge_fn sensor_get_fsync_falling_edge;        // NULL on a CamX without it
        lux_sc_sensor_get_fsync_slave_supported_fn sensor_get_fsync_slave_supported;  // NULL on a CamX without it
        lux_sc_sensor_get_temperature_supported_fn sensor_get_temperature_supported;  // NULL on a CamX without it
    };

    operations ops{};

    static void earlyInit();  // Call exactly once, before initialize() and before dlopen() of the camera HAL; not thread safe

    static void initialize(void* camxDlopenHandle);  // Call exactly once before getInstance(); not thread safe

    static LuxonisSidechannel& getInstance() {
        (void)CameraSingleton::getInstance();  // Creates the sidechannel instance as a side effect
        DAI_CHECK_IN(instance);
        return *instance;
    }

    static LuxonisSidechannel* tryGetInstance() {
        return instance.get();
    }

    bool isV1();

    LuxonisSidechannel(void* camxDlopenHandle);

    ~LuxonisSidechannel();

    void setCameraMode(lux_sc_camera_mode_set_t cameraMode);

    template <typename T>
    void sendMessage(const T& data) {
        initializeFifo();
        std::cout << "Sending message type: " << data.type << "\n" << std::flush;
        writeToPipe(&data, sizeof(data));
    }

    std::optional<lux_sc_version_result_t> const& getProtocolVersion() {
        return protocolVersion;
    }

    void handleExposureUpdate(const lux_sc_exposure_update_t& msg);

   private:
    static std::unique_ptr<LuxonisSidechannel> instance;

    std::thread sidechannelThread;
    std::optional<int> fifoFd;
    std::mutex fifoFdLock;

    std::optional<lux_sc_version_result_t> protocolVersion;
    lux_sc_exposure_update_listen_t scExposureUpdateListen;
    void* camxDlopenHandle{nullptr};

    void listenToLuxonisSidechannel();
    void initializeFifo();
    void writeToPipe(const void* data, size_t dataLength);
};
