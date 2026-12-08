#pragma once

#include <chrono>

#include "depthai-shared/properties/SyncProperties.hpp"
#include "depthai/pipeline/Node.hpp"

namespace dai {
namespace node {

class Sync : public NodeCRTP<Node, Sync, SyncProperties> {
   public:
    constexpr static const char* NAME = "Sync";
    Sync(const std::shared_ptr<PipelineImpl>& par, int64_t nodeId);

    Sync(const std::shared_ptr<PipelineImpl>& par, int64_t nodeId, std::unique_ptr<Properties> props);

    /**
     * A map of inputs
     */
    InputMap inputs;

    /**
     * Output message of type MessageGroup
     */
    Output out{*this, "out", Output::Type::MSender, {{DatatypeEnum::MessageGroup, false}}};

    /**
     * Set the maximal interval between messages in the group
     * @param syncThreshold Maximal interval between messages in the group
     */
    void setSyncThreshold(std::chrono::nanoseconds syncThreshold);

    /**
     * Set the number of attempts to get the specified max interval between messages in the group
     * @param syncAttempts Number of attempts to get the specified max interval between messages in the group:
     *   - if syncAttempts = 0 then the node sends a message as soon at the group is filled
     *   - if syncAttempts > 0 then the node will make syncAttemts attempts to synchronize before sending out a message
     *   - if syncAttempts = -1 (default) then the node will only send a message if successfully synchronized
     */
    void setSyncAttempts(int syncAttempts);

    /**
     * Set on which processor the node should run
     * @param type Processor type - Leon CSS or Leon MSS
     */
    void setProcessor(ProcessorType type);

    /**
     * Get on which processor the node should run
     * @returns Processor type - Leon CSS or Leon MSS
     */
    ProcessorType getProcessor() const;

    /**
     * Gets the maximal interval between messages in the group in milliseconds
     */
    std::chrono::nanoseconds getSyncThreshold() const;

    /**
     * Gets the number of sync attempts
     */
    int getSyncAttempts() const;

    /**
     * Turn the permissive mode on or off (default off).
     * On: an input that is linked directly from a camera output is left out of the groups while that camera
     * delivers no frames: from its stall deadline (also before the recovery starts, and during an open incident) or
     * from a stop, until its next frame. An input that is linked from StereoDepth, MessageDemux, Sync or ImageManip
     * follows the cameras upstream of that node: it is left out while one of them delivers no frames, for example the
     * disparity output of StereoDepth while one stereo camera is stalled. Only cameras that the automatic recovery
     * watches qualify; with the recovery off, only a stop leaves the input out. The other inputs are grouped and sent
     * as usual. A group can then have fewer messages than inputs.
     * Off: every group waits for a message on every input.
     */
    void setPermissive(bool permissive);

    /**
     * Gets the permissive mode, see setPermissive()
     */
    bool getPermissive() const;
};

}  // namespace node
}  // namespace dai
