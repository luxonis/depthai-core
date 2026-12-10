#pragma once

namespace dai {

class Pipeline;

namespace node {

/** Drops replay-cache holds when pipeline build fails before the nodes start. */
void releaseEveryReplayPrepare(Pipeline& pipeline);

}  // namespace node
}  // namespace dai
