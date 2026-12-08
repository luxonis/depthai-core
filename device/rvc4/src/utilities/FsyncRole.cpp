#include "utilities/FsyncRole.hpp"

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>

namespace dai {
namespace gate {

namespace {

constexpr std::chrono::milliseconds M8_HINT_POLL_INTERVAL{100};
constexpr std::chrono::seconds M8_HINT_PENDING_TIMEOUT{8};  // Below the 10 s that the host waits for setExternalFrameSyncRole

std::string errnoText(int err) {
    return std::string(std::strerror(err)) + " (" + std::to_string(err) + ")";
}

std::string withoutNewline(std::string text) {
    if(!text.empty() && text.back() == '\n') {
        text.pop_back();
    }
    return text;
}

M8HintUnavailable unreadable(const char* path, int err) {
    return {"Cannot read " + std::string(path) + ": " + errnoText(err)};
}

M8HintUnavailable unexpected(const char* path, const std::string& value) {
    return {std::string(path) + " reads \"" + value + "\""};
}

}  // namespace

M8HintReading parseFsyncRoleHint(const FileRead& read) {
    if(const int* err = std::get_if<int>(&read)) {
        return unreadable(FSYNC_ROLE_HINT_PATH, *err);
    }
    const std::string value = withoutNewline(std::get<std::string>(read));
    if(value == "master") {
        return M8RoleHint::MASTER;
    }
    if(value == "slave") {
        return M8RoleHint::SLAVE;
    }
    if(value == "standalone") {
        return M8RoleHint::STANDALONE;
    }
    if(value == "pending") {
        return M8HintPending{};
    }
    return unexpected(FSYNC_ROLE_HINT_PATH, value);
}

M8HintReading parseLegacyM8State(const FileRead& read) {
    if(const int* err = std::get_if<int>(&read)) {
        if(*err == ENODATA || *err == EAGAIN) {  // Through the link to the driver's m8_connector_state, a pending hint fails the read
            return M8HintPending{};
        }
        return unreadable(LEGACY_M8_STATE_PATH, *err);
    }
    const std::string value = withoutNewline(std::get<std::string>(read));
    if(value == "0") {
        return M8RoleHint::MASTER;
    }
    if(value == "1") {
        return M8RoleHint::SLAVE;
    }
    return unexpected(LEGACY_M8_STATE_PATH, value);
}

M8HintReading pickM8Hint(const FileRead& hint, const std::function<FileRead()>& readLegacy) {
    const int* err = std::get_if<int>(&hint);
    return err && *err == ENOENT ? parseLegacyM8State(readLegacy()) : parseFsyncRoleHint(hint);  // OS releases before the driver have only agentconfd's file
}

M8HintReading waitWhilePending(const std::function<M8HintReading()>& read,
                               const std::function<std::chrono::steady_clock::time_point()>& now,
                               const std::function<void(std::chrono::milliseconds)>& sleep) {
    const auto deadline = now() + M8_HINT_PENDING_TIMEOUT;
    M8HintReading reading = read();
    while(std::holds_alternative<M8HintPending>(reading) && now() < deadline) {  // The driver does not notify sysfs readers, so poll
        sleep(M8_HINT_POLL_INTERVAL);
        reading = read();
    }
    return reading;
}

DetectedRole resolveAutoDetect(const M8HintReading& reading, bool boardHasConnector) {
    if(const auto* hint = std::get_if<M8RoleHint>(&reading)) {
        switch(*hint) {
            case M8RoleHint::MASTER:
                return {ExternalFrameSyncRole::MASTER, std::nullopt};
            case M8RoleHint::SLAVE:
                return {ExternalFrameSyncRole::SLAVE, std::nullopt};
            case M8RoleHint::STANDALONE:  // The M8 connector carries USB to a host, so there is no FSYNC peer
                return {ExternalFrameSyncRole::ISOLATED, std::nullopt};
        }
        throw std::invalid_argument("Unknown M8 role hint");
    }
    if(std::holds_alternative<M8HintPending>(reading)) {
        return {ExternalFrameSyncRole::MASTER,
                "The aux connector driver did not determine the M8 connector state within " + std::to_string(M8_HINT_PENDING_TIMEOUT.count())
                    + " s, assuming master."};
    }
    if(!boardHasConnector) {
        return {ExternalFrameSyncRole::ISOLATED,
                "This device has no M8 connector, so the external frame sync role is ISOLATED and frame sync stays between the on-board cameras."};
    }
    return {ExternalFrameSyncRole::MASTER,
            "Failed to determine if the device is running as a slave or master, assuming master. " + std::get<M8HintUnavailable>(reading).reason + "."};
}

ExternalFrameSyncRole resolveRole(ExternalFrameSyncRole requested, bool supportsExternalSync, std::optional<ExternalFrameSyncRole> detected) {
    switch(requested) {
        case ExternalFrameSyncRole::AUTO_DETECT:
            return supportsExternalSync && detected ? *detected : ExternalFrameSyncRole::MASTER;
        case ExternalFrameSyncRole::MASTER:
            return ExternalFrameSyncRole::MASTER;
        case ExternalFrameSyncRole::SLAVE:
            return supportsExternalSync ? ExternalFrameSyncRole::SLAVE : ExternalFrameSyncRole::MASTER;
        case ExternalFrameSyncRole::ISOLATED:
            return ExternalFrameSyncRole::ISOLATED;
        default:
            throw std::invalid_argument("Invalid external frame sync role specified.");
    }
}

uint32_t configFor(ExternalFrameSyncRole resolved) {
    switch(resolved) {
        case ExternalFrameSyncRole::MASTER:
            return FSYNC_STM_CONFIG_MASTER_MODE_WITH_OUTPUT;
        case ExternalFrameSyncRole::SLAVE:
            return FSYNC_STM_CONFIG_SLAVE_MODE;
        case ExternalFrameSyncRole::ISOLATED:
            return FSYNC_STM_CONFIG_MASTER_MODE_WITH_INPUT;
        default:
            throw std::invalid_argument("Cannot convert role " + dai::toString(resolved) + " to register value!");
    }
}

ExternalFrameSyncRole effectiveRole(const RoleState& state) {
    return std::holds_alternative<PinUnavailable>(state.result) ? ExternalFrameSyncRole::ISOLATED : state.resolved;
}

ExternalFrameSyncRole reportedRole(const std::optional<RoleState>& state,
                                   bool supportsExternalSync,
                                   bool boardHasConnector,
                                   const std::function<M8HintReading()>& readHint) {
    if(state) {
        return effectiveRole(*state);
    }
    // No wait for a pending hint: the host reads the role before every multi-device start
    return resolveRole(ExternalFrameSyncRole::AUTO_DETECT, supportsExternalSync, resolveAutoDetect(readHint(), boardHasConnector).role);
}

bool externalRoleForced(const RoleState& state) {
    return state.requested == ExternalFrameSyncRole::MASTER || state.requested == ExternalFrameSyncRole::SLAVE;
}

bool startAppliesAutoDetect(const std::optional<RoleState>& state, bool roleSetSinceStart) {
    return !state || (state->requested == ExternalFrameSyncRole::AUTO_DETECT && !roleSetSinceStart);
}

std::optional<PinProblem> classifySetInfoError(int err, bool linked, bool bound, std::optional<uint32_t> config) {
    if(!linked || config != FSYNC_STM_CONFIG_MASTER_MODE_WITH_INPUT) {  // An I2C error can fail SET_INFO after the STM took CONFIG 1 or 2
        return std::nullopt;
    }
    if(bound) {  // Only a bound connector refuses the pin; EAGAIN and EIO then come from I2C or the STM
        return err == EBUSY ? std::optional<PinProblem>(PinProblem::Busy) : std::nullopt;
    }
    switch(err) {  // fsync-stm returns EAGAIN only while the connector driver is not bound
        case EAGAIN:
            return PinProblem::ConnectorNotReady;
        case EIO:
            return PinProblem::ConnectorFailed;
        default:
            return std::nullopt;
    }
}

namespace {

struct HolderText {
    std::string operator()(const ProcessHolder& holder) const {
        std::string text = "is held by process " + std::to_string(holder.pid);
        return holder.comm.empty() ? text : text + " (" + holder.comm + ")";
    }
    std::string operator()(const KernelHolder& holder) const {
        return "is held by kernel driver " + holder.name;
    }
    std::string operator()(const LineHolder& holder) const {
        std::string text = "is in use as GPIO line " + holder.line;
        return holder.consumer.empty() ? text : text + " by \"" + holder.consumer + "\"";
    }
};

}  // namespace

std::string pinReason(const PinUnavailable& unavailable) {
    switch(unavailable.problem) {
        case PinProblem::Busy:
            if(unavailable.pinLabel.empty()) {
                return "the FSYNC pin is busy";
            }
            return "connector pin " + unavailable.pinLabel + " (FSYNC) "
                   + (unavailable.holder ? std::visit(HolderText{}, *unavailable.holder) : "is busy");
        case PinProblem::ConnectorNotReady:
            return "the aux connector driver has not started yet";
        case PinProblem::ConnectorFailed:
            return "the aux connector driver failed to start, see dmesg";
    }
    throw std::invalid_argument("Unknown FSYNC pin problem");
}

std::optional<std::string> autoWarning(const RoleState& state) {
    const auto* unavailable = std::get_if<PinUnavailable>(&state.result);
    if(state.requested != ExternalFrameSyncRole::AUTO_DETECT || !unavailable) {
        return std::nullopt;
    }
    std::string warning = "External frame sync is off for this session: " + pinReason(*unavailable) + ". On-board camera sync stays on.";
    if(unavailable->problem == PinProblem::Busy) {
        warning += " Set the external frame sync role to ISOLATED to leave the FSYNC pin free without this warning.";
    }
    return warning;
}

std::optional<std::string> setRoleError(const RoleState& state) {
    if(state.requested == ExternalFrameSyncRole::AUTO_DETECT) {
        return std::nullopt;
    }
    std::string prefix = "Cannot set external frame sync role " + dai::toString(state.requested) + ": ";
    if(const auto* unavailable = std::get_if<PinUnavailable>(&state.result)) {
        std::string error = prefix + pinReason(*unavailable) + ".";
        if(unavailable->problem == PinProblem::Busy) {
            error += " Free the pin and set the role again, or use ISOLATED.";
        }
        return error;
    }
    if(const auto* failure = std::get_if<ControllerFailure>(&state.result)) {
        return prefix + "fsync-stm SET_INFO failed: " + std::strerror(failure->err) + " (" + std::to_string(failure->err) + ")";
    }
    if(const auto* failure = std::get_if<DeviceOpenFailure>(&state.result)) {
        return prefix + "the fsync-stm device could not be opened: " + std::strerror(failure->err) + " (" + std::to_string(failure->err) + ").";
    }
    if(std::holds_alternative<EarlierControllerFailure>(state.result)) {
        return prefix + "the frame sync controller failed earlier in this session.";
    }
    if(std::holds_alternative<NoExternalFrameSync>(state.result)) {
        return prefix + "this device has no external frame sync.";
    }
    return std::nullopt;
}

std::optional<std::string> strobeNeedsPinError(const RoleState& state) {
    const auto* unavailable = std::get_if<PinUnavailable>(&state.result);
    if(!unavailable) {
        return std::nullopt;
    }
    return "External strobe needs the FSYNC pin: " + pinReason(*unavailable) + ".";
}

}  // namespace gate
}  // namespace dai
