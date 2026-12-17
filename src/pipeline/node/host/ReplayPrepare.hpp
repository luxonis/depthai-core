#pragma once

namespace dai {

class Pipeline;

namespace node {

void releaseEveryReplayPrepare(Pipeline& pipeline);

void checkDeviceReplayCacheFit(Pipeline& pipeline);

}  // namespace node
}  // namespace dai
