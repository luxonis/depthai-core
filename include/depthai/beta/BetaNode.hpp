#pragma once

#include "depthai/pipeline/DeviceNode.hpp"

namespace dai {
namespace beta {

class BetaNode : public DeviceNode, public HostRunnable {
   public:
    virtual ~BetaNode() = default;

    /**
     * Select whether the node runs on the host or device.
     */
    virtual void setRunOnHost(bool runOnHost);

    /**
     * Returns true when this node runs on the host.
     *
     * Host-only pipelines always run the node on the host.
     */
    bool runOnHost() const override;

   protected:
    using DeviceNode::DeviceNode;

    void buildStage1() override;

    bool runOnHostVar = false;
};

}  // namespace beta
}  // namespace dai
