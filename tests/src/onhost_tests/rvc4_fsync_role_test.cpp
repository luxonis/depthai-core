#include <catch2/catch_all.hpp>
#include <cerrno>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "utilities/FsyncRole.hpp"

using dai::ExternalFrameSyncRole;
using namespace dai::gate;

namespace Catch {
template <>
struct StringMaker<ExternalFrameSyncRole> {
    static std::string convert(ExternalFrameSyncRole role) {
        return dai::toString(role);
    }
};
template <>
struct StringMaker<std::optional<PinProblem>> {
    static std::string convert(const std::optional<PinProblem>& problem) {
        if(!problem) {
            return "no pin problem";
        }
        switch(*problem) {
            case PinProblem::Busy:
                return "Busy";
            case PinProblem::ConnectorNotReady:
                return "ConnectorNotReady";
            case PinProblem::ConnectorFailed:
                return "ConnectorFailed";
        }
        return "unknown pin problem";
    }
};
}  // namespace Catch

namespace {

const std::vector<std::optional<M8ConnectorState>> everyM8State = {M8ConnectorState::DISCONNECTED, M8ConnectorState::CONNECTED, std::nullopt};

std::string errnoText(int err) {
    return std::string(std::strerror(err)) + " (" + std::to_string(err) + ")";
}

}  // namespace

TEST_CASE("AUTO_DETECT follows the M8 state", "[rvc4][fsync_role]") {
    CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, true, M8ConnectorState::DISCONNECTED) == ExternalFrameSyncRole::MASTER);
    CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, true, M8ConnectorState::CONNECTED) == ExternalFrameSyncRole::SLAVE);
    CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, true, std::nullopt) == ExternalFrameSyncRole::MASTER);
}

TEST_CASE("Without external sync every external role is MASTER", "[rvc4][fsync_role]") {
    for(auto state : everyM8State) {
        CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, false, state) == ExternalFrameSyncRole::MASTER);
        CHECK(resolveRole(ExternalFrameSyncRole::MASTER, false, state) == ExternalFrameSyncRole::MASTER);
        CHECK(resolveRole(ExternalFrameSyncRole::SLAVE, false, state) == ExternalFrameSyncRole::MASTER);
    }
}

TEST_CASE("Explicit roles ignore the M8 state", "[rvc4][fsync_role]") {
    for(auto state : everyM8State) {
        CHECK(resolveRole(ExternalFrameSyncRole::MASTER, true, state) == ExternalFrameSyncRole::MASTER);
        CHECK(resolveRole(ExternalFrameSyncRole::SLAVE, true, state) == ExternalFrameSyncRole::SLAVE);
    }
}

TEST_CASE("ISOLATED ignores the external sync support and the M8 state", "[rvc4][fsync_role]") {
    for(bool supportsExternalSync : {true, false}) {
        for(auto state : everyM8State) {
            CHECK(resolveRole(ExternalFrameSyncRole::ISOLATED, supportsExternalSync, state) == ExternalFrameSyncRole::ISOLATED);
        }
    }
}

TEST_CASE("An unknown role is rejected", "[rvc4][fsync_role]") {
    const auto unknown = static_cast<ExternalFrameSyncRole>(42);
    for(bool supportsExternalSync : {true, false}) {
        CHECK_THROWS_MATCHES(resolveRole(unknown, supportsExternalSync, M8ConnectorState::CONNECTED),
                             std::invalid_argument,
                             Catch::Matchers::Message("Invalid external frame sync role specified."));
    }
}

TEST_CASE("Each applied role has its CONFIG register value", "[rvc4][fsync_role]") {
    CHECK(configFor(ExternalFrameSyncRole::MASTER) == 1u);
    CHECK(configFor(ExternalFrameSyncRole::SLAVE) == 2u);
    CHECK(configFor(ExternalFrameSyncRole::ISOLATED) == 0u);
}

TEST_CASE("The effective role is the resolved role, also after a failed write", "[rvc4][fsync_role]") {
    CHECK(effectiveRole({ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::SLAVE, Applied{}}) == ExternalFrameSyncRole::SLAVE);
    CHECK(effectiveRole({ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, ControllerFailure{EIO}}) == ExternalFrameSyncRole::MASTER);
}

TEST_CASE("Only MASTER and SLAVE requests are forced", "[rvc4][fsync_role]") {
    CHECK(externalRoleForced({ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, Applied{}}));
    CHECK(externalRoleForced({ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::SLAVE, Applied{}}));
    CHECK(externalRoleForced({ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::MASTER, Applied{}}));
    CHECK(externalRoleForced({ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, ControllerFailure{EIO}}));
    CHECK_FALSE(externalRoleForced({ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::MASTER, Applied{}}));
    CHECK_FALSE(externalRoleForced({ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::SLAVE, Applied{}}));
    CHECK_FALSE(externalRoleForced({ExternalFrameSyncRole::ISOLATED, ExternalFrameSyncRole::ISOLATED, Applied{}}));
}

TEST_CASE("A pipeline start applies AUTO_DETECT unless a role was set since the previous start", "[rvc4][fsync_role]") {
    const RoleState autoSlave{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::SLAVE, Applied{}};
    const RoleState autoBusy{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::Busy}};
    const RoleState master{ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, Applied{}};
    const RoleState slave{ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::SLAVE, Applied{}};
    const RoleState isolated{ExternalFrameSyncRole::ISOLATED, ExternalFrameSyncRole::ISOLATED, Applied{}};
    const auto [state, roleSetSinceStart, applies] = GENERATE_COPY(table<std::optional<RoleState>, bool, bool>({
        {std::nullopt, false, true},
        {autoSlave, false, true},
        {autoSlave, true, false},
        {autoBusy, false, true},
        {autoBusy, true, false},
        {master, false, false},
        {master, true, false},
        {slave, false, false},
        {isolated, false, false},
    }));
    const std::string requested = state ? dai::toString(state->requested) : "no role";
    CAPTURE(requested, roleSetSinceStart);
    CHECK(startAppliesAutoDetect(state, roleSetSinceStart) == applies);
}

TEST_CASE("A failed SET_INFO with CONFIG 0 is a pin problem only when the connector state can cause it", "[rvc4][fsync_role]") {
    const auto [err, bound, expected] = GENERATE(table<int, bool, std::optional<PinProblem>>({
        {EBUSY, true, PinProblem::Busy},
        {EBUSY, false, std::nullopt},
        {EAGAIN, false, PinProblem::ConnectorNotReady},
        {EAGAIN, true, std::nullopt},
        {EIO, false, PinProblem::ConnectorFailed},
        {EIO, true, std::nullopt},
        {ENODEV, false, std::nullopt},
        {ENODEV, true, std::nullopt},
        {ETIMEDOUT, false, std::nullopt},
        {ETIMEDOUT, true, std::nullopt},
    }));
    CAPTURE(err, bound);
    CHECK(classifySetInfoError(err, true, bound, 0u) == expected);
}

TEST_CASE("A failed SET_INFO is a controller failure unless CONFIG reads back 0", "[rvc4][fsync_role]") {
    for(std::optional<uint32_t> config : {std::optional<uint32_t>(1u), std::optional<uint32_t>(2u), std::optional<uint32_t>()}) {
        for(bool bound : {false, true}) {
            for(int err : {EBUSY, EAGAIN, EIO}) {
                CAPTURE(config.value_or(99), bound, err);
                CHECK(classifySetInfoError(err, true, bound, config) == std::nullopt);
            }
        }
    }
}

TEST_CASE("Without the connector link every SET_INFO error is a controller failure", "[rvc4][fsync_role]") {
    for(std::optional<uint32_t> config : {std::optional<uint32_t>(0u), std::optional<uint32_t>(1u), std::optional<uint32_t>()}) {
        for(bool bound : {false, true}) {
            for(int err : {EBUSY, EAGAIN, EIO, ENODEV}) {
                CAPTURE(config.value_or(99), bound, err);
                CHECK(classifySetInfoError(err, false, bound, config) == std::nullopt);
            }
        }
    }
}

TEST_CASE("Applied roles run as resolved without messages", "[rvc4][fsync_role]") {
    for(const RoleState& state : {RoleState{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::MASTER, Applied{}},
                                  RoleState{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::SLAVE, Applied{}},
                                  RoleState{ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, Applied{}},
                                  RoleState{ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::SLAVE, Applied{}},
                                  RoleState{ExternalFrameSyncRole::ISOLATED, ExternalFrameSyncRole::ISOLATED, Applied{}}}) {
        CAPTURE(state.requested, state.resolved);
        CHECK(effectiveRole(state) == state.resolved);
        CHECK(autoWarning(state) == std::nullopt);
        CHECK(setRoleError(state) == std::nullopt);
        CHECK(strobeNeedsPinError(state) == std::nullopt);
    }
}

TEST_CASE("AUTO_DETECT on an unavailable pin runs ISOLATED with a warning", "[rvc4][fsync_role]") {
    const RoleState busy{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::Busy}};
    CHECK(effectiveRole(busy) == ExternalFrameSyncRole::ISOLATED);
    CHECK(autoWarning(busy)
          == "External frame sync is off for this session: the FSYNC pin is busy. On-board camera sync stays on. "
             "Set the external frame sync role to ISOLATED to leave the FSYNC pin free without this warning.");
    CHECK(setRoleError(busy) == std::nullopt);
    CHECK(strobeNeedsPinError(busy) == "External strobe needs the FSYNC pin: the FSYNC pin is busy.");

    const RoleState notReady{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::SLAVE, PinUnavailable{PinProblem::ConnectorNotReady}};
    CHECK(effectiveRole(notReady) == ExternalFrameSyncRole::ISOLATED);
    CHECK(autoWarning(notReady) == "External frame sync is off for this session: the aux connector driver has not started yet. On-board camera sync stays on.");
    CHECK(setRoleError(notReady) == std::nullopt);
    CHECK(strobeNeedsPinError(notReady) == "External strobe needs the FSYNC pin: the aux connector driver has not started yet.");

    const RoleState failed{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::ConnectorFailed}};
    CHECK(effectiveRole(failed) == ExternalFrameSyncRole::ISOLATED);
    CHECK(autoWarning(failed)
          == "External frame sync is off for this session: the aux connector driver failed to start, see dmesg. On-board camera sync stays on.");
    CHECK(setRoleError(failed) == std::nullopt);
    CHECK(strobeNeedsPinError(failed) == "External strobe needs the FSYNC pin: the aux connector driver failed to start, see dmesg.");
}

TEST_CASE("An explicit role on an unavailable pin fails", "[rvc4][fsync_role]") {
    const RoleState busy{ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::Busy}};
    CHECK(effectiveRole(busy) == ExternalFrameSyncRole::ISOLATED);
    CHECK(setRoleError(busy) == "Cannot set external frame sync role MASTER: the FSYNC pin is busy. Free the pin and set the role again, or use ISOLATED.");
    CHECK(autoWarning(busy) == std::nullopt);
    CHECK(strobeNeedsPinError(busy) == "External strobe needs the FSYNC pin: the FSYNC pin is busy.");

    const RoleState notReady{ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::SLAVE, PinUnavailable{PinProblem::ConnectorNotReady}};
    CHECK(effectiveRole(notReady) == ExternalFrameSyncRole::ISOLATED);
    CHECK(setRoleError(notReady) == "Cannot set external frame sync role SLAVE: the aux connector driver has not started yet.");
    CHECK(autoWarning(notReady) == std::nullopt);

    const RoleState failed{ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::ConnectorFailed}};
    CHECK(effectiveRole(failed) == ExternalFrameSyncRole::ISOLATED);
    CHECK(setRoleError(failed) == "Cannot set external frame sync role MASTER: the aux connector driver failed to start, see dmesg.");
    CHECK(autoWarning(failed) == std::nullopt);
}

TEST_CASE("A controller failure keeps the resolved role", "[rvc4][fsync_role]") {
    const RoleState autoFailure{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::SLAVE, ControllerFailure{EIO}};
    CHECK(effectiveRole(autoFailure) == ExternalFrameSyncRole::SLAVE);
    CHECK(setRoleError(autoFailure) == std::nullopt);
    CHECK(autoWarning(autoFailure) == std::nullopt);
    CHECK(strobeNeedsPinError(autoFailure) == std::nullopt);

    const RoleState master{ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, ControllerFailure{EIO}};
    CHECK(effectiveRole(master) == ExternalFrameSyncRole::MASTER);
    CHECK(setRoleError(master) == "Cannot set external frame sync role MASTER: fsync-stm SET_INFO failed: " + errnoText(EIO));
    CHECK(strobeNeedsPinError(master) == std::nullopt);

    const RoleState isolated{ExternalFrameSyncRole::ISOLATED, ExternalFrameSyncRole::ISOLATED, ControllerFailure{ENODEV}};
    CHECK(effectiveRole(isolated) == ExternalFrameSyncRole::ISOLATED);
    CHECK(setRoleError(isolated) == "Cannot set external frame sync role ISOLATED: fsync-stm SET_INFO failed: " + errnoText(ENODEV));
}

TEST_CASE("An unopened fsync-stm device fails an explicit role", "[rvc4][fsync_role]") {
    const RoleState master{ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, DeviceOpenFailure{ENOENT}};
    CHECK(effectiveRole(master) == ExternalFrameSyncRole::MASTER);
    CHECK(setRoleError(master) == "Cannot set external frame sync role MASTER: the fsync-stm device could not be opened: " + errnoText(ENOENT) + ".");
    CHECK(autoWarning(master) == std::nullopt);
    CHECK(strobeNeedsPinError(master) == std::nullopt);

    const RoleState slave{ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::MASTER, DeviceOpenFailure{EACCES}};
    CHECK(effectiveRole(slave) == ExternalFrameSyncRole::MASTER);
    CHECK(setRoleError(slave) == "Cannot set external frame sync role SLAVE: the fsync-stm device could not be opened: " + errnoText(EACCES) + ".");
}

TEST_CASE("An earlier controller failure fails an explicit role", "[rvc4][fsync_role]") {
    const RoleState slave{ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::SLAVE, EarlierControllerFailure{}};
    CHECK(effectiveRole(slave) == ExternalFrameSyncRole::SLAVE);
    CHECK(setRoleError(slave) == "Cannot set external frame sync role SLAVE: the frame sync controller failed earlier in this session.");
    CHECK(autoWarning(slave) == std::nullopt);
    CHECK(strobeNeedsPinError(slave) == std::nullopt);

    const RoleState isolated{ExternalFrameSyncRole::ISOLATED, ExternalFrameSyncRole::ISOLATED, EarlierControllerFailure{}};
    CHECK(setRoleError(isolated) == "Cannot set external frame sync role ISOLATED: the frame sync controller failed earlier in this session.");
}

TEST_CASE("A forced role fails on a device without external frame sync", "[rvc4][fsync_role]") {
    const RoleState master{ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, NoExternalFrameSync{}};
    CHECK(effectiveRole(master) == ExternalFrameSyncRole::MASTER);
    CHECK(setRoleError(master) == "Cannot set external frame sync role MASTER: this device has no external frame sync.");
    CHECK(autoWarning(master) == std::nullopt);
    CHECK(strobeNeedsPinError(master) == std::nullopt);

    const RoleState slave{ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::MASTER, NoExternalFrameSync{}};
    CHECK(effectiveRole(slave) == ExternalFrameSyncRole::MASTER);
    CHECK(setRoleError(slave) == "Cannot set external frame sync role SLAVE: this device has no external frame sync.");
}

TEST_CASE("The busy reason names the holder", "[rvc4][fsync_role]") {
    auto reason = [](const std::string& label, std::optional<Holder> holder) { return pinReason(PinUnavailable{PinProblem::Busy, label, holder}); };
    CHECK(reason("2", ProcessHolder{1234, "python3"}) == "connector pin 2 (FSYNC) is held by process 1234 (python3)");
    CHECK(reason("2", ProcessHolder{1234, ""}) == "connector pin 2 (FSYNC) is held by process 1234");
    CHECK(reason("2", ProcessHolder{871, "oak-agent"}) == "connector pin 2 (FSYNC) is held by process 871 (oak-agent)");
    CHECK(reason("M", KernelHolder{"fsync-stm"}) == "connector pin M (FSYNC) is held by kernel driver fsync-stm");
    CHECK(reason("2", LineHolder{"aux-2", "gpioset"}) == "connector pin 2 (FSYNC) is in use as GPIO line aux-2 by \"gpioset\"");
    CHECK(reason("2", LineHolder{"aux-2", ""}) == "connector pin 2 (FSYNC) is in use as GPIO line aux-2");
    CHECK(reason("2", std::nullopt) == "connector pin 2 (FSYNC) is busy");
    CHECK(reason("", std::nullopt) == "the FSYNC pin is busy");
}

TEST_CASE("The messages name the holder", "[rvc4][fsync_role]") {
    const RoleState autoBusy{
        ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::Busy, "2", ProcessHolder{1234, "python3"}}};
    CHECK(autoWarning(autoBusy)
          == "External frame sync is off for this session: connector pin 2 (FSYNC) is held by process 1234 (python3). On-board camera sync stays on. "
             "Set the external frame sync role to ISOLATED to leave the FSYNC pin free without this warning.");

    const RoleState slaveBusy{ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::SLAVE, PinUnavailable{PinProblem::Busy, "M", KernelHolder{"fsync-stm"}}};
    CHECK(setRoleError(slaveBusy)
          == "Cannot set external frame sync role SLAVE: connector pin M (FSYNC) is held by kernel driver fsync-stm. "
             "Free the pin and set the role again, or use ISOLATED.");

    const RoleState masterBusy{
        ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::Busy, "2", LineHolder{"aux-2", "gpioset"}}};
    CHECK(strobeNeedsPinError(masterBusy) == "External strobe needs the FSYNC pin: connector pin 2 (FSYNC) is in use as GPIO line aux-2 by \"gpioset\".");
}
