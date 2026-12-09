#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "depthai/common/DeviceModelZoo.hpp"
#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * One file of a device model, as it is stored on the device
 */
struct DeviceModelAsset {
    /**
     * Path of the file on the device. Most models are files of the device OS, with an absolute path. A model that comes
     * with the firmware package (for example TOF_NEURAL_FUSION_672X804) has a path relative to the folder of the firmware.
     */
    std::string path;
    /**
     * Size of the file in bytes
     */
    std::uint64_t size = 0;
    /**
     * SHA-256 of the file bytes, as 64 lowercase hex characters (the same value as `sha256sum <path>` on the device)
     */
    std::string sha256;
};

/**
 * Identity of a device zoo model: the files that the device loads for it
 */
struct DeviceModelInfo {
    /**
     * The device zoo model. The default value is only a placeholder of a default-constructed (empty) DeviceModelInfo.
     */
    DeviceModelZoo model = DeviceModelZoo::NEURAL_DEPTH_1248X780;
    /**
     * The model file first, then the other files that the model needs (for example custom operation libraries)
     */
    std::vector<DeviceModelAsset> assets;
};

DEPTHAI_SERIALIZE_EXT_DECL(DeviceModelAsset, path, size, sha256);
DEPTHAI_SERIALIZE_EXT_DECL(DeviceModelInfo, model, assets);

}  // namespace dai
