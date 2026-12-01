#pragma once

#include <sys/types.h>

#include <cstdint>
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

struct RoleState {
    ExternalFrameSyncRole requested;
    ExternalFrameSyncRole resolved;
    SetInfoResult result;
};

ExternalFrameSyncRole resolveRole(ExternalFrameSyncRole requested, bool supportsExternalSync, std::optional<M8ConnectorState> state);
uint32_t configFor(ExternalFrameSyncRole resolved);
ExternalFrameSyncRole effectiveRole(const RoleState& state);
bool externalRoleForced(const RoleState& state);
bool startAppliesAutoDetect(const std::optional<RoleState>& state, bool roleSetSinceStart);

std::optional<PinProblem> classifySetInfoError(int err, bool linked, bool bound, std::optional<uint32_t> config);

std::string holderText(const Holder& holder);
std::string pinReason(const PinUnavailable& unavailable);
std::optional<std::string> autoWarning(const RoleState& state);
std::optional<std::string> setRoleError(const RoleState& state);
std::optional<std::string> strobeNeedsPinError(const RoleState& state);

}  // namespace gate
}  // namespace dai
