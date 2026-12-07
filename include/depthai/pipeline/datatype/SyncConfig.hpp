#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/DatatypeEnum.hpp"

namespace dai {

/**
 * Runtime configuration of the Sync node. Send it to Sync::inputConfig to change how the node
 * synchronizes while the pipeline runs. The node applies every field of the message, so set each
 * field: the defaults are the built-in defaults of the Sync node (10 ms, -1), not the values set with
 * Sync::setSyncThreshold and Sync::setSyncAttempts. The node ignores a config with a threshold of 0 or
 * less or with sync attempts below -1, logs a warning and keeps the previous values.
 */
class SyncConfig : public Buffer {
   public:
    /**
     * The messages of a group are in sync when their timestamps differ by less than this interval, in nanoseconds.
     * Must be positive.
     */
    int64_t syncThresholdNs = 10'000'000;

    /**
     * The number of messages that the node replaces to synchronize a group, before it sends a group that is not in sync:
     *   - 0: the node sends a group as soon as it has a message from each input
     *   - > 0: the node replaces up to syncAttempts messages before it sends the group
     *   - -1 (default): the node sends only groups that are in sync
     * A config that arrives while the node synchronizes a group counts the replacements that the node already made for it.
     */
    int32_t syncAttempts = -1;

    SyncConfig() = default;
    ~SyncConfig() override;

    /**
     * Set the sync threshold: the messages of a group are in sync when their timestamps differ by less than it
     * @param syncThreshold Sync threshold. Must be positive.
     */
    void setSyncThreshold(std::chrono::nanoseconds syncThreshold);

    /**
     * Get the sync threshold
     */
    std::chrono::nanoseconds getSyncThreshold() const;

    /**
     * Set the number of messages that the node replaces to synchronize a group, before it sends a group that is not in sync
     * @param syncAttempts Number of attempts: 0 sends a group as soon as it is filled, > 0 replaces up to that many messages,
     *   -1 sends only groups that are in sync. The node ignores a config with a value below -1.
     */
    void setSyncAttempts(int32_t syncAttempts);

    /**
     * Get the number of attempts to synchronize
     */
    int32_t getSyncAttempts() const;

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::SyncConfig;
    }

    DEPTHAI_SERIALIZE_DECL(SyncConfig, Buffer::sequenceNum, Buffer::ts, Buffer::tsDevice, Buffer::tsSystem, syncThresholdNs, syncAttempts);
};

}  // namespace dai
