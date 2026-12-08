#pragma once

#include <sys/types.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <variant>

#include "depthai/common/ExternalFrameSyncRoles.hpp"
#include "utilities/OSUtils.hpp"

namespace dai {
namespace gate {

uint32_t constexpr FSYNC_STM_CONFIG_MASTER_MODE_WITH_INPUT = 0;
uint32_t constexpr FSYNC_STM_CONFIG_MASTER_MODE_WITH_OUTPUT = 1;
uint32_t constexpr FSYNC_STM_CONFIG_SLAVE_MODE = 2;

enum class PinProblem { Busy, ConnectorNotReady, ConnectorFailed };

struct ProcessHolder {
    pid_t pid;
    std::string comm;  // "" when /proc/<pid>/comm cannot be read
};
struct KernelHolder {
    std::string name;
};
struct LineHolder {
    std::string line;
    std::string consumer;  // "" when unknown
};
using Holder = std::variant<ProcessHolder, KernelHolder, LineHolder>;

struct Applied {};
struct PinUnavailable {
    PinProblem problem;
    std::string pinLabel;          // "" when the connector cannot be read
    std::optional<Holder> holder;  // Busy only, empty when the connector shows no holder
};
struct ControllerFailure {
    int err;
};
struct DeviceOpenFailure {
    int err;
};
struct EarlierControllerFailure {};
struct NoExternalFrameSync {};
using SetInfoResult = std::variant<Applied, PinUnavailable, ControllerFailure, DeviceOpenFailure, EarlierControllerFailure, NoExternalFrameSync>;

constexpr const char* FSYNC_ROLE_HINT_PATH = "/sys/bus/platform/devices/aux-connector/fsync_role_hint";
constexpr const char* LEGACY_M8_STATE_PATH = "/run/agentconfd/m8_connector_state";

enum class M8RoleHint { MASTER, SLAVE, STANDALONE };
struct M8HintPending {};
struct M8HintUnavailable {
    std::string reason;
};
using M8HintReading = std::variant<M8RoleHint, M8HintPending, M8HintUnavailable>;

struct DetectedRole {
    ExternalFrameSyncRole role;
    std::optional<std::string> warning;
};

struct RoleState {
    ExternalFrameSyncRole requested;
    ExternalFrameSyncRole resolved;
    SetInfoResult result;
};

M8HintReading parseFsyncRoleHint(const FileRead& read);
M8HintReading parseLegacyM8State(const FileRead& read);
M8HintReading pickM8Hint(const FileRead& hint, const std::function<FileRead()>& readLegacy);
M8HintReading waitWhilePending(const std::function<M8HintReading()>& read,
                               const std::function<std::chrono::steady_clock::time_point()>& now,
                               const std::function<void(std::chrono::milliseconds)>& sleep);
DetectedRole resolveAutoDetect(const M8HintReading& reading, bool boardHasConnector);

// detected comes from resolveAutoDetect(), std::nullopt when the M8 hint was not read
ExternalFrameSyncRole resolveRole(ExternalFrameSyncRole requested, bool supportsExternalSync, std::optional<ExternalFrameSyncRole> detected);
uint32_t configFor(ExternalFrameSyncRole resolved);
ExternalFrameSyncRole effectiveRole(const RoleState& state);
ExternalFrameSyncRole reportedRole(const std::optional<RoleState>& state,
                                   bool supportsExternalSync,
                                   bool boardHasConnector,
                                   const std::function<M8HintReading()>& readHint);
bool externalRoleForced(const RoleState& state);
bool startAppliesAutoDetect(const std::optional<RoleState>& state, bool roleSetSinceStart);

std::optional<PinProblem> classifySetInfoError(int err, bool linked, bool bound, std::optional<uint32_t> config);

std::string pinReason(const PinUnavailable& unavailable);
std::optional<std::string> autoWarning(const RoleState& state);
std::optional<std::string> setRoleError(const RoleState& state);
std::optional<std::string> strobeNeedsPinError(const RoleState& state);

}  // namespace gate
}  // namespace dai
