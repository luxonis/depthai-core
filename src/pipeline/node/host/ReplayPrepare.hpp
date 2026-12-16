#pragma once

namespace dai {

class Pipeline;

namespace node {

void releaseEveryReplayPrepare(Pipeline& pipeline);

/// Throws when the host sources of the device replay nodes of one device do not fit the device cache limit together.
void checkDeviceReplayCacheFit(Pipeline& pipeline);

}  // namespace node
}  // namespace dai
