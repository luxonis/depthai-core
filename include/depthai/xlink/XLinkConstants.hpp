#pragma once

#include <chrono>
#include <cstdint>

namespace dai {
namespace device {

constexpr static const char* XLINK_CHANNEL_PIPELINE_CONFIG = "__pipeline_config";
constexpr static const char* XLINK_CHANNEL_MAIN_RPC = "__rpc_main";
constexpr static const char* XLINK_CHANNEL_TIMESYNC = "__timesync";
constexpr static const char* XLINK_CHANNEL_LOG = "__log";
constexpr static const char* XLINK_CHANNEL_WATCHDOG = "__watchdog";
constexpr static const char* XLINK_CHANNEL_TELEMETRY = "__telemetry";
constexpr static const char* XLINK_CHANNEL_ASSET_STORAGE = "__stream_asset_storage";

constexpr static const char* XLINK_CHANNELS_INTERNAL[] = {
    XLINK_CHANNEL_MAIN_RPC, XLINK_CHANNEL_TIMESYNC, XLINK_CHANNEL_LOG, XLINK_CHANNEL_WATCHDOG, XLINK_CHANNEL_TELEMETRY, XLINK_CHANNEL_ASSET_STORAGE};

constexpr static std::uint32_t XLINK_USB_BUFFER_MAX_SIZE = 5 * 1024 * 1024;

constexpr static const std::chrono::milliseconds XLINK_USB_WATCHDOG_TIMEOUT{1500};
constexpr static const std::chrono::milliseconds XLINK_TCP_WATCHDOG_TIMEOUT{4000};

constexpr static const int XLINK_MESSAGE_METADATA_MAX_SIZE = 50 * 1024;

}  // namespace device
}  // namespace dai
