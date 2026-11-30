#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dai {
namespace gate {
namespace tof {

/*
 * Modulation frequencies of the VD55H1 ToF sensor.
 *
 * The camera HAL takes the register settings of each sensor mode from the sensor module binary
 * (/usr/lib/camera/com.qti.sensormodule.luxonis_vd55h1_cam*.bin) once, when the process loads the HAL. The binary
 * stores the ITOF_CLK_TARGET register values of a mode as consecutive big-endian 32-bit words, and ends with the
 * CRC-32 of the rest of the file, little-endian. To run other frequencies the firmware writes a copy of the binary
 * with other values and bind-mounts it over the original; the next device process loads it. The bind mount stays
 * until a pipeline asks for other frequencies, or until a reboot.
 */

/// ITOF_CLK_TARGET in Hz of the default mode of the ToF node (3 frequencies) in the sensor module binary of Luxonis OS
const std::vector<std::uint32_t>& defaultModulationFrequencies();

/// The CRC-32 (IEEE 802.3, the one of zlib) of data
std::uint32_t crc32(const std::uint8_t* data, std::size_t size);

/// The sensor module binary with the frequencies of the mode with as many frequencies as given (1 to 3). Throws when
/// the binary does not have the default frequencies of that mode exactly once, or when its trailer is no CRC-32.
std::vector<std::uint8_t> patchSensorModule(const std::vector<std::uint8_t>& stockModule, const std::vector<std::uint32_t>& frequenciesHz);

/// Unambiguous range in mm of the phase unwrapping of the depth processing for these frequencies: c / (2 f) for one
/// frequency, else c / (2 fb), with fb the greatest common divisor of the frequencies in MHz in float precision.
float unambiguousRangeMm(const std::vector<std::uint32_t>& frequenciesHz);

/// Makes the sensor module binaries run these frequencies (empty: the default ones) from the next device process on.
/// Returns true when this process runs other frequencies and has to restart. Throws when it cannot apply them.
bool applyModulationFrequencies(const std::vector<std::uint32_t>& frequenciesHz);

/// Text of frequencies for logs, in MHz
std::string frequenciesToString(const std::vector<std::uint32_t>& frequenciesHz);

}  // namespace tof
}  // namespace gate
}  // namespace dai
