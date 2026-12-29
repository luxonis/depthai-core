#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

#include "depthai/common/optional.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/DatatypeEnum.hpp"

namespace dai {

/**
 * Runtime configuration of the Sync node. Send it to Sync::inputConfig to change how the node
 * synchronizes while the pipeline runs. The node changes only the fields that are set: a field that is
 * not set keeps the value in use. The node ignores a config with a threshold of 0 or less or with sync
 * attempts below -1, logs a warning and keeps the previous values.
 */
class SyncConfig : public Buffer {
   public:
    /**
     * The messages of a group are in sync when their timestamps differ by less than this interval, in nanoseconds.
     * Must be positive. Not set (default): the node keeps the threshold in use.
     */
    std::optional<int64_t> syncThresholdNs;

    /**
     * The number of messages that the node replaces to synchronize a group, before it sends a group that is not in sync:
     *   - 0: the node sends a group as soon as it has a message from each input
     *   - > 0: the node replaces up to syncAttempts messages before it sends the group
     *   - -1: the node sends only groups that are in sync
     * Not set (default): the node keeps the value in use.
     * A config that arrives while the node synchronizes a group counts the replacements that the node already made for it.
     */
    std::optional<int32_t> syncAttempts;

    SyncConfig() = default;
    ~SyncConfig() override;

    /**
     * Set the sync threshold: the messages of a group are in sync when their timestamps differ by less than it
     * @param syncThreshold Sync threshold. Must be positive.
     */
    void setSyncThreshold(std::chrono::nanoseconds syncThreshold);

    /**
     * Get the sync threshold
     * @returns Sync threshold, or std::nullopt if the config does not change it
     */
    std::optional<std::chrono::nanoseconds> getSyncThreshold() const;

    /**
     * Set the number of messages that the node replaces to synchronize a group, before it sends a group that is not in sync
     * @param syncAttempts Number of attempts: 0 sends a group as soon as it is filled, > 0 replaces up to that many messages,
     *   -1 sends only groups that are in sync. The node ignores a config with a value below -1.
     */
    void setSyncAttempts(int32_t syncAttempts);

    /**
     * Get the number of attempts to synchronize
     * @returns Number of attempts, or std::nullopt if the config does not change it
     */
    std::optional<int32_t> getSyncAttempts() const;

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::SyncConfig;
    }

    DEPTHAI_SERIALIZE_DECL(SyncConfig, Buffer::sequenceNum, Buffer::ts, Buffer::tsDevice, Buffer::tsSystem, syncThresholdNs, syncAttempts);
};

}  // namespace dai
