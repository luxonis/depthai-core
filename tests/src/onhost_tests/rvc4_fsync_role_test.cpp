#include <catch2/catch_all.hpp>
#include <optional>
#include <string>

#include "utilities/FsyncRole.hpp"

using dai::ExternalFrameSyncRole;
using namespace dai::gate;

TEST_CASE("Each applied role has its CONFIG register value", "[rvc4][fsync_role]") {
    CHECK(configFor(ExternalFrameSyncRole::MASTER) == 1u);
    CHECK(configFor(ExternalFrameSyncRole::SLAVE) == 2u);
    CHECK(configFor(ExternalFrameSyncRole::ISOLATED) == 0u);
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
