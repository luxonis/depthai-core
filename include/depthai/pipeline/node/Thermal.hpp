#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/properties/ThermalProperties.hpp>
#include <fstream>

#include "depthai/pipeline/datatype/ThermalConfig.hpp"

namespace dai {
namespace node {

/**
 * @brief Thermal node: temperature and color images of a thermal camera.
 *
 * Supported sensors: Tiny1-C on OAK-T (RVC2), and Seek Eagle on OAK4 devices (RVC4) with Luxonis OS 1.50.0 or later. With an older
 * OS the Seek Eagle is not detected, and build() fails with "Camera socket not found on the connected device".
 * The first start of a Seek Eagle core on a device first reads the core's calibration, in about 15 seconds; if it has to be read over
 * I2C, it takes up to about 15 minutes, and the device log says so. Later starts take a few seconds.
 */
class Thermal : public DeviceNodeCRTP<DeviceNode, Thermal, ThermalProperties> {
   public:
    constexpr static const char* NAME = "Thermal";
    using DeviceNodeCRTP::DeviceNodeCRTP;

   protected:
    Properties& getProperties();

   public:
    Thermal() = default;
    Thermal(std::unique_ptr<Properties> props);

    /**
     * Initial config to use for thermal sensor.
     */
    std::shared_ptr<ThermalConfig> initialConfig = std::make_shared<ThermalConfig>();

    /**
     * Input ThermalConfig message with ability to modify parameters in runtime.
     * Default queue is non-blocking with size 4.
     */
    Input inputConfig{*this,
                      {"inputConfig", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::ThermalConfig, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};

    /**
     * Outputs FP16 (degC) thermal image.
     */
    Output temperature{*this, {"temperature", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs the thermal image: grayscale YUV422i on RVC2; NV12 colored with `imageParams.colorPalette` on RVC4.
     */
    Output color{*this, {"color", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs RAW16 sensor counts after the non-uniformity correction, before the AGC: 320x240 on the Seek Eagle.
     * RVC4 only.
     */
    Output raw{*this, {"raw", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Build with a specific board socket and fps. The fps is RVC2 only: the Seek Eagle on RVC4 runs at its own frame rate.
     */
    std::shared_ptr<Thermal> build(dai::CameraBoardSocket boardSocket = dai::CameraBoardSocket::AUTO, float fps = 25);

    /**
     * Retrieves which board socket to use
     * @returns Board socket to use
     */
    CameraBoardSocket getBoardSocket() const;

    /**
     * Set the sensor fps. RVC2 only: the Seek Eagle on RVC4 runs at its own frame rate.
     */
    void setFps(float fps);

    void buildStage1() override;

   private:
    bool isBuilt = false;
};

}  // namespace node
}  // namespace dai
