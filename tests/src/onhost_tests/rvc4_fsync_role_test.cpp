#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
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

const std::vector<std::optional<ExternalFrameSyncRole>> everyDetectedRole = {
    ExternalFrameSyncRole::MASTER, ExternalFrameSyncRole::SLAVE, ExternalFrameSyncRole::ISOLATED, std::nullopt};

const std::string hintPath = "/sys/bus/platform/devices/aux-connector/fsync_role_hint";
const std::string legacyPath = "/run/agentconfd/m8_connector_state";

std::string errnoText(int err) {
    return std::string(std::strerror(err)) + " (" + std::to_string(err) + ")";
}

FileRead content(const std::string& text) {
    return text;
}

FileRead failure(int err) {
    return err;
}

std::string describe(const M8HintReading& reading) {
    if(const auto* hint = std::get_if<M8RoleHint>(&reading)) {
        switch(*hint) {
            case M8RoleHint::MASTER:
                return "master";
            case M8RoleHint::SLAVE:
                return "slave";
            case M8RoleHint::STANDALONE:
                return "standalone";
        }
        return "unknown hint";
    }
    if(std::holds_alternative<M8HintPending>(reading)) {
        return "pending";
    }
    return "unavailable: " + std::get<M8HintUnavailable>(reading).reason;
}

std::function<FileRead()> legacyFile(FileRead read) {
    return [read] { return read; };
}

std::function<M8HintReading()> hints(std::vector<M8HintReading> readings) {
    auto next = std::make_shared<std::size_t>(0);
    return [readings, next] { return readings[std::min((*next)++, readings.size() - 1)]; };
}

struct FakeClock {
    const std::chrono::steady_clock::time_point start{};
    std::chrono::steady_clock::time_point time = start;
    std::vector<std::chrono::milliseconds> sleeps;

    M8HintReading wait(std::vector<M8HintReading> readings) {
        return waitWhilePending(
            hints(std::move(readings)),
            [this] { return time; },
            [this](std::chrono::milliseconds interval) {
                sleeps.push_back(interval);
                time += interval;
            });
    }
};

}  // namespace

TEST_CASE("The driver's role hint is one word and a newline", "[rvc4][fsync_role]") {
    CHECK(describe(parseFsyncRoleHint(content("master\n"))) == "master");
    CHECK(describe(parseFsyncRoleHint(content("slave\n"))) == "slave");
    CHECK(describe(parseFsyncRoleHint(content("standalone\n"))) == "standalone");
    CHECK(describe(parseFsyncRoleHint(content("pending\n"))) == "pending");
    CHECK(describe(parseFsyncRoleHint(content("bogus\n"))) == "unavailable: " + hintPath + " reads \"bogus\"");
    CHECK(describe(parseFsyncRoleHint(content(""))) == "unavailable: " + hintPath + " reads \"\"");
    CHECK(describe(parseFsyncRoleHint(failure(EACCES))) == "unavailable: Cannot read " + hintPath + ": " + errnoText(EACCES));
}

TEST_CASE("The legacy file holds 0 for master and 1 for slave", "[rvc4][fsync_role]") {
    CHECK(describe(parseLegacyM8State(content("0"))) == "master");
    CHECK(describe(parseLegacyM8State(content("0\n"))) == "master");
    CHECK(describe(parseLegacyM8State(content("1"))) == "slave");
    CHECK(describe(parseLegacyM8State(content("1\n"))) == "slave");
    CHECK(describe(parseLegacyM8State(failure(ENODATA))) == "pending");
    CHECK(describe(parseLegacyM8State(failure(EAGAIN))) == "pending");
    CHECK(describe(parseLegacyM8State(failure(ENOENT))) == "unavailable: Cannot read " + legacyPath + ": " + errnoText(ENOENT));
    CHECK(describe(parseLegacyM8State(content("2"))) == "unavailable: " + legacyPath + " reads \"2\"");
}

TEST_CASE("The driver's role hint comes before the legacy file", "[rvc4][fsync_role]") {
    CHECK(describe(pickM8Hint(content("slave\n"), legacyFile(content("0")))) == "slave");
    CHECK(describe(pickM8Hint(content("master\n"), legacyFile(content("1")))) == "master");
    CHECK(describe(pickM8Hint(content("pending\n"), legacyFile(content("1")))) == "pending");
    CHECK(describe(pickM8Hint(failure(EACCES), legacyFile(content("1")))) == "unavailable: Cannot read " + hintPath + ": " + errnoText(EACCES));
}

TEST_CASE("Without the driver's role hint the legacy file decides", "[rvc4][fsync_role]") {
    CHECK(describe(pickM8Hint(failure(ENOENT), legacyFile(content("0")))) == "master");
    CHECK(describe(pickM8Hint(failure(ENOENT), legacyFile(content("1")))) == "slave");
    CHECK(describe(pickM8Hint(failure(ENOENT), legacyFile(failure(ENODATA)))) == "pending");
    CHECK(describe(pickM8Hint(failure(ENOENT), legacyFile(failure(ENOENT)))) == "unavailable: Cannot read " + legacyPath + ": " + errnoText(ENOENT));
}

TEST_CASE("AUTO_DETECT maps a known hint to a role without a warning", "[rvc4][fsync_role]") {
    for(bool boardHasConnector : {true, false}) {
        CAPTURE(boardHasConnector);
        const DetectedRole master = resolveAutoDetect(M8RoleHint::MASTER, boardHasConnector);
        CHECK(master.role == ExternalFrameSyncRole::MASTER);
        CHECK(master.warning == std::nullopt);
        const DetectedRole slave = resolveAutoDetect(M8RoleHint::SLAVE, boardHasConnector);
        CHECK(slave.role == ExternalFrameSyncRole::SLAVE);
        CHECK(slave.warning == std::nullopt);
        const DetectedRole standalone = resolveAutoDetect(M8RoleHint::STANDALONE, boardHasConnector);
        CHECK(standalone.role == ExternalFrameSyncRole::ISOLATED);
        CHECK(standalone.warning == std::nullopt);
    }
}

TEST_CASE("Without a hint, AUTO_DETECT is MASTER on a board with an aux connector", "[rvc4][fsync_role]") {
    const DetectedRole detected = resolveAutoDetect(M8HintUnavailable{"Cannot read " + legacyPath + ": " + errnoText(ENOENT)}, true);
    CHECK(detected.role == ExternalFrameSyncRole::MASTER);
    CHECK(detected.warning
          == "Failed to determine if the device is running as a slave or master, assuming master. Cannot read " + legacyPath + ": " + errnoText(ENOENT) + ".");
}

TEST_CASE("Without a hint, AUTO_DETECT is ISOLATED on a board without an aux connector", "[rvc4][fsync_role]") {
    const DetectedRole detected = resolveAutoDetect(M8HintUnavailable{"Cannot read " + legacyPath + ": " + errnoText(ENOENT)}, false);
    CHECK(detected.role == ExternalFrameSyncRole::ISOLATED);
    CHECK(detected.warning
          == "This device has no M8 connector, so the external frame sync role is ISOLATED and frame sync stays between the on-board cameras.");
}

TEST_CASE("A pending hint is read again every 100 ms until it is known", "[rvc4][fsync_role]") {
    FakeClock clock;
    CHECK(describe(clock.wait({M8HintPending{}, M8HintPending{}, M8HintPending{}, M8RoleHint::SLAVE})) == "slave");
    CHECK(clock.time - clock.start == std::chrono::milliseconds(300));
    CHECK(clock.sleeps == std::vector<std::chrono::milliseconds>(3, std::chrono::milliseconds(100)));
}

TEST_CASE("A hint still pending after 8 s runs MASTER with a warning", "[rvc4][fsync_role]") {
    FakeClock clock;
    const M8HintReading reading = clock.wait({M8HintPending{}});
    CHECK(describe(reading) == "pending");
    CHECK(clock.time - clock.start == std::chrono::seconds(8));
    for(bool boardHasConnector : {true, false}) {
        CAPTURE(boardHasConnector);
        const DetectedRole detected = resolveAutoDetect(reading, boardHasConnector);
        CHECK(detected.role == ExternalFrameSyncRole::MASTER);
        CHECK(detected.warning == "The aux connector driver did not determine the M8 connector state within 8 s, assuming master.");
    }
}

TEST_CASE("A known or unavailable hint is used without waiting", "[rvc4][fsync_role]") {
    for(const M8HintReading& first : {M8HintReading{M8RoleHint::MASTER},
                                      M8HintReading{M8RoleHint::SLAVE},
                                      M8HintReading{M8RoleHint::STANDALONE},
                                      M8HintReading{M8HintUnavailable{"gone"}}}) {
        FakeClock clock;
        CHECK(describe(clock.wait({first, M8HintPending{}})) == describe(first));
        CHECK(clock.sleeps.empty());
    }
}

TEST_CASE("A role read before any set reports the hint at hand without waiting", "[rvc4][fsync_role]") {
    CHECK(reportedRole(std::nullopt, true, true, hints({M8HintPending{}, M8RoleHint::SLAVE})) == ExternalFrameSyncRole::MASTER);
    CHECK(reportedRole(std::nullopt, true, true, hints({M8RoleHint::SLAVE})) == ExternalFrameSyncRole::SLAVE);
    CHECK(reportedRole(std::nullopt, true, true, hints({M8RoleHint::STANDALONE})) == ExternalFrameSyncRole::ISOLATED);
    CHECK(reportedRole(std::nullopt, true, true, hints({M8HintUnavailable{"gone"}})) == ExternalFrameSyncRole::MASTER);
    CHECK(reportedRole(std::nullopt, true, false, hints({M8HintUnavailable{"gone"}})) == ExternalFrameSyncRole::ISOLATED);
    CHECK(reportedRole(std::nullopt, false, true, hints({M8RoleHint::SLAVE})) == ExternalFrameSyncRole::MASTER);
}

TEST_CASE("A role read after a role is applied reports the applied role", "[rvc4][fsync_role]") {
    const RoleState autoSlave{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::SLAVE, Applied{}};
    CHECK(reportedRole(autoSlave, true, true, hints({M8RoleHint::MASTER})) == ExternalFrameSyncRole::SLAVE);
    const RoleState autoBusy{ExternalFrameSyncRole::AUTO_DETECT, ExternalFrameSyncRole::MASTER, PinUnavailable{PinProblem::Busy, "", std::nullopt}};
    CHECK(reportedRole(autoBusy, true, true, hints({M8RoleHint::MASTER})) == ExternalFrameSyncRole::ISOLATED);
}

TEST_CASE("AUTO_DETECT takes the detected role", "[rvc4][fsync_role]") {
    CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, true, ExternalFrameSyncRole::MASTER) == ExternalFrameSyncRole::MASTER);
    CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, true, ExternalFrameSyncRole::SLAVE) == ExternalFrameSyncRole::SLAVE);
    CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, true, ExternalFrameSyncRole::ISOLATED) == ExternalFrameSyncRole::ISOLATED);
    CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, true, std::nullopt) == ExternalFrameSyncRole::MASTER);
}

TEST_CASE("Without external sync every external role is MASTER", "[rvc4][fsync_role]") {
    for(auto detected : everyDetectedRole) {
        CHECK(resolveRole(ExternalFrameSyncRole::AUTO_DETECT, false, detected) == ExternalFrameSyncRole::MASTER);
        CHECK(resolveRole(ExternalFrameSyncRole::MASTER, false, detected) == ExternalFrameSyncRole::MASTER);
        CHECK(resolveRole(ExternalFrameSyncRole::SLAVE, false, detected) == ExternalFrameSyncRole::MASTER);
    }
}

TEST_CASE("Explicit roles ignore the detected role", "[rvc4][fsync_role]") {
    for(auto detected : everyDetectedRole) {
        CHECK(resolveRole(ExternalFrameSyncRole::MASTER, true, detected) == ExternalFrameSyncRole::MASTER);
        CHECK(resolveRole(ExternalFrameSyncRole::SLAVE, true, detected) == ExternalFrameSyncRole::SLAVE);
    }
}

TEST_CASE("ISOLATED ignores the external sync support and the detected role", "[rvc4][fsync_role]") {
    for(bool supportsExternalSync : {true, false}) {
        for(auto detected : everyDetectedRole) {
            CHECK(resolveRole(ExternalFrameSyncRole::ISOLATED, supportsExternalSync, detected) == ExternalFrameSyncRole::ISOLATED);
        }
    }
}

TEST_CASE("An unknown role is rejected", "[rvc4][fsync_role]") {
    const auto unknown = static_cast<ExternalFrameSyncRole>(42);
    for(bool supportsExternalSync : {true, false}) {
        CHECK_THROWS_MATCHES(resolveRole(unknown, supportsExternalSync, ExternalFrameSyncRole::SLAVE),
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
