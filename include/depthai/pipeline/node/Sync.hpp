#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/pipeline/datatype/SyncConfig.hpp>
#include <depthai/properties/SyncProperties.hpp>

namespace dai {
namespace node {

/**
 * @brief Sync node. Performs syncing between image frames
 */
class Sync : public DeviceNodeCRTP<DeviceNode, Sync, SyncProperties>, public HostRunnable {
   private:
    bool runOnHostVar = false;
    bool syncThresholdSet = false;

   public:
    constexpr static const char* NAME = "Sync";
    using DeviceNodeCRTP::DeviceNodeCRTP;
    using TimestampSource = SyncProperties::TimestampSource;

    /**
     * A map of inputs. Inputs that exist but are never linked are left out of the synchronization.
     */
    InputMap inputs{*this, "inputs", {"", DEFAULT_GROUP, false, 10, {{{DatatypeEnum::Buffer, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};

    /**
     * Input SyncConfig message that changes the sync threshold and the sync attempts while the pipeline runs.
     * The node applies the received configs before each timestamp comparison. It never waits for a config, also
     * with setWaitForMessage(true). The setters of the node set the values at the start.
     */
    Input inputConfig{*this, {"inputConfig", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::SyncConfig, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};

    /**
     * Output message of type MessageGroup
     */
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::MessageGroup, false}}}}};

   protected:
    virtual TimestampSource getDefaultTimestampSource() const;

   public:
    /**
     * Set the sync threshold: the messages of a group are in sync when their timestamps differ by less than it.
     * Unless set, the pipeline build makes it half the frame period of the fastest camera sensor that feeds the inputs
     * (10 ms without a camera). If cameras feed every linked input, with sync attempts -1 and the default or the host
     * timestamp source, the build also puts the linked inputs in a drop group (see Pipeline::createDropGroup) with that
     * tolerance, unless an input is in a drop group already.
     * @param syncThreshold Sync threshold
     * @note Sets the value at the start. Send a SyncConfig to inputConfig to change it while the pipeline runs. A SyncConfig
     * leaves the drop group as the build made it.
     */
    void setSyncThreshold(std::chrono::nanoseconds syncThreshold);

    /**
     * Set the number of attempts to get the specified max interval between messages in the group
     * @param syncAttempts Number of attempts to get the specified max interval between messages in the group:
     *   - if syncAttempts = 0 then the node sends a message as soon as the group is filled
     *   - if syncAttempts > 0 then the node will make syncAttempts attempts to synchronize before sending out a message
     *   - if syncAttempts = -1 (default) then the node will only send a message if successfully synchronized
     * @note Sets the value at the start. Send a SyncConfig to inputConfig to change it while the pipeline runs.
     */
    void setSyncAttempts(int syncAttempts);

    /**
     * Specify on which processor the node should run. RVC2 only.
     * @param type Processor type - Leon CSS or Leon MSS
     */
    void setProcessor(ProcessorType type);

    /**
     * Get on which processor the node should run
     * @returns Processor type - Leon CSS or Leon MSS
     */
    ProcessorType getProcessor() const;

    /**
     * Specify the timestamp source
     */
    void setTimestampSource(TimestampSource source);

    /**
     * Get the timestamp source
     */
    TimestampSource getTimestampSource() const;

    /**
     * Gets the sync threshold
     * @note Returns the value at the start. A SyncConfig sent to inputConfig does not change it.
     */
    std::chrono::nanoseconds getSyncThreshold() const;

    /**
     * Gets the number of sync attempts
     * @note Returns the value at the start. A SyncConfig sent to inputConfig does not change it.
     */
    int getSyncAttempts() const;

    /**
     * Specify whether to run on host or device
     * By default, the node will run on device.
     */
    void setRunOnHost(bool runOnHost);

    /**
     * Check if the node is set to run on host
     */
    bool runOnHost() const override;

    /**
     * Validates the timestamp source when inputs come from more than one device.
     */
    void buildStage1() override;
    /**
     * Sets the threshold from the cameras that feed the inputs, unless it is set, and makes the drop group of the inputs.
     */
    void buildStage2() override;

    void run() override;
};

}  // namespace node
}  // namespace dai
