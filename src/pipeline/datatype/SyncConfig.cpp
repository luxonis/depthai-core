#include "depthai/pipeline/datatype/SyncConfig.hpp"

namespace dai {

SyncConfig::~SyncConfig() = default;

void SyncConfig::serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const {
    metadata = utility::serialize(*this);
    datatype = DatatypeEnum::SyncConfig;
}

void SyncConfig::setSyncThreshold(std::chrono::nanoseconds syncThreshold) {
    syncThresholdNs = syncThreshold.count();
}

std::optional<std::chrono::nanoseconds> SyncConfig::getSyncThreshold() const {
    if(!syncThresholdNs.has_value()) return std::nullopt;
    return std::chrono::nanoseconds(*syncThresholdNs);
}

void SyncConfig::setSyncAttempts(int32_t syncAttempts) {
    this->syncAttempts = syncAttempts;
}

std::optional<int32_t> SyncConfig::getSyncAttempts() const {
    return syncAttempts;
}

}  // namespace dai
