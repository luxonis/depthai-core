#pragma once

#include "depthai/xlink/XLinkConstants.hpp"

namespace dai::device {

constexpr const char* XLINK_CHANNEL_ASSET_STORAGE = "__stream_asset_storage";

constexpr const char* XLINK_CHANNELS_INTERNAL[] = {
    XLINK_CHANNEL_MAIN_RPC, XLINK_CHANNEL_TIMESYNC, XLINK_CHANNEL_LOG, XLINK_CHANNEL_WATCHDOG, XLINK_CHANNEL_TELEMETRY, XLINK_CHANNEL_ASSET_STORAGE};

}  // namespace dai::device
