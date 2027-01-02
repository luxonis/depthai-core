#include <catch2/catch_all.hpp>
#include <cerrno>
#include <cstring>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "utilities/FsyncRole.hpp"

using namespace dai::gate;
using Role = dai::ExternalFrameSyncRole;

namespace {
struct Request {
    Role role, connected, open;
    bool forced;
};
const std::vector<Request> requests = {{Role::AUTO_DETECT, Role::SLAVE, Role::MASTER, false},
                                       {Role::MASTER, Role::MASTER, Role::MASTER, true},
                                       {Role::SLAVE, Role::SLAVE, Role::SLAVE, true},
                                       {Role::ISOLATED, Role::ISOLATED, Role::ISOLATED, false}};

struct Failure {
    SetInfoResult result;
    std::vector<std::string> reason;
};
std::string errorText(int code) {
    return std::string(std::strerror(code)) + " (" + std::to_string(code) + ")";
}
const std::vector<Failure> failures = {{PinUnavailable{PinProblem::Busy, "", {}}, {"FSYNC pin is busy"}},
                                       {PinUnavailable{PinProblem::Busy, "2", {}}, {"pin 2", "is busy"}},
                                       {PinUnavailable{PinProblem::Busy, "2", ProcessHolder{1234, "python3"}}, {"pin 2", "process 1234", "python3"}},
                                       {PinUnavailable{PinProblem::Busy, "M", KernelHolder{"tlmm"}}, {"pin M", "driver tlmm"}},
                                       {PinUnavailable{PinProblem::Busy, "2", LineHolder{"aux-2", "gpioset"}}, {"pin 2", "line aux-2", "gpioset"}},
                                       {PinUnavailable{PinProblem::ConnectorNotReady, "", {}}, {"connector driver has not started"}},
                                       {PinUnavailable{PinProblem::ConnectorFailed, "", {}}, {"connector driver failed", "see dmesg"}},
                                       {ControllerFailure{EIO}, {"SET_INFO failed", errorText(EIO)}},
                                       {ControllerFailure{ENODEV}, {"SET_INFO failed", errorText(ENODEV)}},
                                       {DeviceOpenFailure{ENOENT}, {"could not be opened", errorText(ENOENT)}},
                                       {EarlierControllerFailure{}, {"failed earlier"}},
                                       {NoExternalFrameSync{}, {"no external frame sync"}}};

void checkSays(const std::optional<std::string>& message, bool expected, const std::vector<std::string>& parts) {
    REQUIRE(message.has_value() == expected);
    for(const auto& part : parts)
        if(expected) CHECK_THAT(*message, Catch::Matchers::ContainsSubstring(part));
}
}  // namespace

TEST_CASE("the frame sync role is the requested one, AUTO_DETECT follows the cable, and without external frame sync no device waits for a signal") {
    for(const auto& request : requests) {
        CAPTURE(dai::toString(request.role));
        CHECK(resolveRole(request.role, true, M8ConnectorState::CONNECTED) == request.connected);
        CHECK(resolveRole(request.role, true, M8ConnectorState::DISCONNECTED) == request.open);
        CHECK(resolveRole(request.role, true, std::nullopt) == request.open);
        for(const std::optional<M8ConnectorState> state : {std::optional(M8ConnectorState::CONNECTED), std::optional(M8ConnectorState::DISCONNECTED), {}})
            CHECK(resolveRole(request.role, false, state) == (request.role == Role::ISOLATED ? Role::ISOLATED : Role::MASTER));
    }
    CHECK_THROWS_AS(resolveRole(Role(42), true, M8ConnectorState::CONNECTED), std::invalid_argument);
}

TEST_CASE("a frame sync message exists exactly when the user must act, and it gives the effect and the reason") {
    CHECK(startAppliesAutoDetect(std::nullopt, false));
    for(const auto& request : requests)
        for(const auto resolved : {Role::MASTER, Role::SLAVE, Role::ISOLATED}) {
            CAPTURE(dai::toString(request.role), dai::toString(resolved));
            const bool isAuto = request.role == Role::AUTO_DETECT;
            const auto checkRequest = [&](const RoleState& state) {
                CHECK(externalRoleForced(state) == request.forced);
                CHECK(startAppliesAutoDetect(state, false) == isAuto);
                CHECK_FALSE(startAppliesAutoDetect(state, true));
            };
            const RoleState applied{request.role, resolved, Applied{}};
            checkRequest(applied);
            CHECK(effectiveRole(applied) == resolved);
            for(const auto& message : {autoWarning(applied), setRoleError(applied), strobeNeedsPinError(applied)}) CHECK_FALSE(message.has_value());
            for(const auto& failure : failures) {
                CAPTURE(failure.reason);
                const RoleState state{request.role, resolved, failure.result};
                const auto* pin = std::get_if<PinUnavailable>(&state.result);
                CHECK(effectiveRole(state) == (pin ? Role::ISOLATED : resolved));
                checkRequest(state);
                const auto warning = autoWarning(state), error = setRoleError(state);
                checkSays(warning, isAuto && pin, failure.reason);
                checkSays(warning, isAuto && pin, {"External frame sync is off for this session", "On-board camera sync stays on"});
                checkSays(error, !isAuto, failure.reason);
                checkSays(error, !isAuto, {"Cannot set external frame sync role " + dai::toString(request.role)});
                checkSays(strobeNeedsPinError(state), pin != nullptr, failure.reason);
                checkSays(strobeNeedsPinError(state), pin != nullptr, {"External strobe needs the FSYNC pin"});
                if(!pin) continue;
                const bool isBusy = pin->problem == PinProblem::Busy;
                if(warning) CHECK((warning->find("to ISOLATED") != std::string::npos) == isBusy);
                if(error) CHECK((error->find("use ISOLATED") != std::string::npos) == isBusy);
            }
        }
}

TEST_CASE("exactly three errors of SET_INFO are problems of the pin") {
    using Row = std::tuple<int, bool, bool, std::optional<uint32_t>>;
    const std::map<Row, PinProblem> pinProblems = {{{EBUSY, true, true, 0}, PinProblem::Busy},
                                                   {{EAGAIN, true, false, 0}, PinProblem::ConnectorNotReady},
                                                   {{EIO, true, false, 0}, PinProblem::ConnectorFailed}};
    for(const int error : {EBUSY, EAGAIN, EIO, ENODEV, ETIMEDOUT})
        for(const bool linked : {false, true})
            for(const bool bound : {false, true})
                for(const auto config : {std::optional<uint32_t>(0), std::optional<uint32_t>(1), std::optional<uint32_t>(2), std::optional<uint32_t>()}) {
                    CAPTURE(error, linked, bound, config.value_or(99));
                    const auto expected = pinProblems.find({error, linked, bound, config});
                    const auto problem = classifySetInfoError(error, linked, bound, config);
                    REQUIRE(problem.has_value() == (expected != pinProblems.end()));
                    if(problem) CHECK(*problem == expected->second);
                }
}
