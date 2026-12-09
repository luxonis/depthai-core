#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "utilities/AuxConnector.hpp"
#include "utilities/FsyncRole.hpp"

using namespace dai::aux;

namespace {

const std::map<pid_t, std::string> runningProcesses = {{1234, "python3"}};
const std::map<uint32_t, std::string> auxLineConsumers = {{2, "gpiomon"}};

}  // namespace

// The holder lookups read /proc and the gpiochips of the device, so the test links these in their place
namespace dai {
namespace aux {

std::string readComm(pid_t pid) {
    auto process = runningProcesses.find(pid);
    return process == runningProcesses.end() ? "" : process->second;
}

std::optional<std::filesystem::path> findChip(const std::string& label) {
    return label == "aux-connector" ? std::optional<std::filesystem::path>("/dev/gpiochip4") : std::nullopt;
}

std::string lineConsumer(const std::filesystem::path& chip, uint32_t offset) {
    auto consumer = auxLineConsumers.find(offset);
    return chip != "/dev/gpiochip4" || consumer == auxLineConsumers.end() ? "" : consumer->second;
}

}  // namespace aux
}  // namespace dai

namespace {

// The units of the functions, as the driver's aux_unit_of() gives them in PIN_INFO
std::vector<uint32_t> unitsOf(const std::vector<uint32_t>& functions) {
    std::vector<uint32_t> units;
    for(uint32_t function : functions) {
        if(function == FUNC_UART_RX || function == FUNC_UART_TX) {
            units.push_back(UNIT_UART);
        } else if(function == FUNC_I2C_SDA || function == FUNC_I2C_SCL) {
            units.push_back(UNIT_I2C);
        }
    }
    return units;
}

Pin fixedPin(uint32_t index, const std::string& label, uint32_t role) {
    return Pin{index, label, role, {}, 0, std::nullopt, {NoOwner{}, false}};
}

Pin configurablePin(uint32_t index, const std::string& label, std::vector<uint32_t> functions) {
    auto units = unitsOf(functions);
    return Pin{index, label, FIXED_NONE, std::move(functions), 0, std::nullopt, {NoOwner{}, false}, std::move(units)};
}

Pin gpioPin(uint32_t index, const std::string& label, std::vector<uint32_t> functions, uint32_t line, uint32_t gpioPullCaps) {
    auto units = unitsOf(functions);
    return Pin{index, label, FIXED_NONE, std::move(functions), gpioPullCaps, GpioLineRef{"aux-connector", line}, {NoOwner{}, false}, std::move(units)};
}

// The pins of the uart unit default to uart, as the device tree of the OAK4-S sets it and as the driver's module parameter uart sets it in the user
// and debug UART modes of OS 1.50.0
std::vector<Pin> uartByDefault(std::vector<Pin> pins) {
    for(Pin& pin : pins) {
        if(std::find(pin.units.begin(), pin.units.end(), UNIT_UART) != pin.units.end()) {
            pin.defaultUnit = UNIT_UART;
        }
    }
    return pins;
}

// OAK4 DevKit R4, kalama-sl3456_r3.dtsi; the OAK4-D R9 has the same pins
const std::vector<Pin> devKit = {
    configurablePin(0, "1", {FUNC_UART_RX, FUNC_I2C_SDA}),
    configurablePin(1, "2", {FUNC_FSYNC}),
    fixedPin(2, "3", FIXED_USB_DP),
    fixedPin(3, "4", FIXED_USB_DN),
    fixedPin(4, "5", FIXED_POWER_OUT),
    configurablePin(5, "6", {FUNC_UART_TX, FUNC_I2C_SCL}),
    gpioPin(6, "7", {FUNC_DETECT, FUNC_GPIO}, 0, PULL_CAP_UP),
    fixedPin(7, "8", FIXED_GND),
};

// OAK4-S R9, kalama-sl3443.dtsi, where pins 1 and 6 default to uart-rx and uart-tx
const std::vector<Pin> oak4S = uartByDefault({
    gpioPin(0, "1", {FUNC_UART_RX, FUNC_I2C_SDA, FUNC_GPIO}, 0, PULL_CAP_UP),
    configurablePin(1, "2", {FUNC_FSYNC}),
    fixedPin(2, "3", FIXED_USB_DP),
    fixedPin(3, "4", FIXED_USB_DN),
    fixedPin(4, "5", FIXED_POWER_OUT),
    gpioPin(5, "6", {FUNC_UART_TX, FUNC_I2C_SCL, FUNC_GPIO}, 1, PULL_CAP_UP),
    gpioPin(6, "7", {FUNC_DETECT, FUNC_GPIO}, 2, PULL_CAP_UP),
    fixedPin(7, "8", FIXED_GND),
});

// kalama-pa9496_r1.dtsi
const std::vector<Pin> pa9496R1 = {
    gpioPin(0, "1", {FUNC_GPIO, FUNC_UART_RX}, 0, PULL_CAP_OFF),
    gpioPin(1, "2", {FUNC_FSYNC, FUNC_GPIO}, 1, PULL_CAP_OFF),
    fixedPin(2, "3", FIXED_USB_DP),
    fixedPin(3, "4", FIXED_USB_DN),
    fixedPin(4, "5", FIXED_POWER_OUT),
    gpioPin(5, "6", {FUNC_GPIO, FUNC_STROBE, FUNC_UART_TX}, 2, PULL_CAP_OFF),
    gpioPin(6, "7", {FUNC_DETECT, FUNC_GPIO}, 3, PULL_CAP_UP),
    fixedPin(7, "8", FIXED_GND),
};

// M16, kalama-ng9495.dtsi
const std::vector<Pin> m16 = {
    fixedPin(0, "A", FIXED_DC_IN),
    fixedPin(1, "B", FIXED_GND),
    fixedPin(2, "C", FIXED_CAN_L),
    fixedPin(3, "D", FIXED_CAN_H),
    gpioPin(4, "E", {FUNC_DETECT, FUNC_GPIO}, 0, PULL_CAP_OFF | PULL_CAP_UP),
    gpioPin(5, "F", {FUNC_GPIO, FUNC_STROBE, FUNC_UART_TX}, 1, PULL_CAP_OFF),
    fixedPin(6, "G", FIXED_USB_DP),
    fixedPin(7, "H", FIXED_USB_DN),
    fixedPin(8, "J", FIXED_IGNITION),
    fixedPin(9, "K", FIXED_POWER_OUT),
    gpioPin(10, "L", {FUNC_UART_RX, FUNC_GPIO}, 2, PULL_CAP_OFF | PULL_CAP_UP),
    gpioPin(11, "M", {FUNC_FSYNC, FUNC_GPIO}, 3, PULL_CAP_OFF),
};

const PinState fsyncStm{KernelOwner{"fsync-stm"}, false};
const PinState python{ProcessOwner{1234}, false};
const PinState exitedProcess{ProcessOwner{4321}, false};
const PinState lineRequested{NoOwner{}, true};

std::vector<Pin> with(std::vector<Pin> pins, const std::string& label, const PinState& state) {
    for(Pin& pin : pins) {
        if(pin.label == label) {
            pin.state = state;
        }
    }
    return pins;
}

std::vector<Pin> without(std::vector<Pin> pins, const std::string& label) {
    pins.erase(std::remove_if(pins.begin(), pins.end(), [&label](const Pin& pin) { return pin.label == label; }), pins.end());
    return pins;
}

Connector connector(const std::vector<Pin>& pins, uint32_t detect = DETECT_1) {
    return Connector{pins, detect};
}

std::string outcome(const std::variant<GpioPlan, std::string>& result) {
    if(const auto* error = std::get_if<std::string>(&result)) {
        return *error;
    }
    const auto& plan = std::get<GpioPlan>(result);
    return "pin " + std::to_string(plan.pin) + ", pull " + std::to_string(plan.pull) + ", line " + plan.line.chip + " " + std::to_string(plan.line.offset);
}

std::string planned(uint32_t pin, uint32_t pull, uint32_t offset) {
    return outcome(GpioPlan{pin, pull, {"aux-connector", offset}});
}

std::string plan(const std::string& name, Bias bias, const std::variant<Connector, int>& read) {
    return outcome(planGpio(name, bias, read));
}

}  // namespace

TEST_CASE("Only aux-<label> names a connector pin", "[rvc4][aux_connector]") {
    for(const std::string name : {"1", "aux-", "AUX-1", "aux", "", "gpio-1"}) {
        CHECK(plan(name, Bias::Disabled, connector(pa9496R1)) == "Cannot set up \"" + name + "\": a connector pin is named \"aux-<label>\", such as \"aux-1\"");
    }
    CHECK(plan("1", Bias::PullDown, ENOENT) == "Cannot set up \"1\": a connector pin is named \"aux-<label>\", such as \"aux-1\"");
}

TEST_CASE("PULL_DOWN is refused on every pin before the connector is read", "[rvc4][aux_connector]") {
    CHECK(plan("aux-1", Bias::PullDown, connector(pa9496R1)) == "Cannot set up \"aux-1\": connector pins have no pull-down");
    CHECK(plan("aux-L", Bias::PullDown, connector(m16)) == "Cannot set up \"aux-L\": connector pins have no pull-down");
    CHECK(plan("aux-99", Bias::PullDown, connector(oak4S)) == "Cannot set up \"aux-99\": connector pins have no pull-down");
    CHECK(plan("aux-1", Bias::PullDown, ENOENT) == "Cannot set up \"aux-1\": connector pins have no pull-down");
}

TEST_CASE("The checks that need no connector state refuse what planGpio refuses first", "[rvc4][aux_connector]") {
    CHECK(checkGpioRequest("1", Bias::Disabled) == "Cannot set up \"1\": a connector pin is named \"aux-<label>\", such as \"aux-1\"");
    CHECK(checkGpioRequest("aux-", Bias::PullUp) == "Cannot set up \"aux-\": a connector pin is named \"aux-<label>\", such as \"aux-1\"");
    CHECK(checkGpioRequest("aux-1", Bias::PullDown) == "Cannot set up \"aux-1\": connector pins have no pull-down");
    CHECK(checkGpioRequest("aux-1", Bias::Disabled) == std::nullopt);
    CHECK(checkGpioRequest("aux-99", Bias::PullUp) == std::nullopt);
}

TEST_CASE("A connector that cannot be read names the reason", "[rvc4][aux_connector]") {
    CHECK(plan("aux-1", Bias::Disabled, ENOENT) == "Cannot set up \"aux-1\": this device has no aux connector driver");
    CHECK(plan("aux-99", Bias::PullUp, ENOENT) == "Cannot set up \"aux-99\": this device has no aux connector driver");
    CHECK(plan("aux-1", Bias::Disabled, EACCES) == "Cannot set up \"aux-1\": cannot read /dev/aux-connector: " + std::string(std::strerror(EACCES)));
    CHECK(plan("aux-1", Bias::Disabled, EIO) == "Cannot set up \"aux-1\": cannot read /dev/aux-connector: " + std::string(std::strerror(EIO)));
}

TEST_CASE("A label the board does not have is refused, labels are case-sensitive", "[rvc4][aux_connector]") {
    CHECK(plan("aux-9", Bias::Disabled, connector(pa9496R1)) == "Cannot set up \"aux-9\": no pin 9 on this board");
    CHECK(plan("aux-A", Bias::Disabled, connector(pa9496R1)) == "Cannot set up \"aux-A\": no pin A on this board");
    CHECK(plan("aux-1", Bias::Disabled, connector(m16)) == "Cannot set up \"aux-1\": no pin 1 on this board");
    CHECK(plan("aux-m", Bias::Disabled, connector(m16)) == "Cannot set up \"aux-m\": no pin m on this board");
    CHECK(plan("aux-1x", Bias::Disabled, connector(pa9496R1)) == "Cannot set up \"aux-1x\": no pin 1x on this board");
}

TEST_CASE("A fixed pin is refused with its role", "[rvc4][aux_connector]") {
    CHECK(plan("aux-3", Bias::Disabled, connector(pa9496R1)) == "Cannot set up \"aux-3\": pin 3 is a fixed pin (usb-dp)");
    CHECK(plan("aux-J", Bias::PullUp, connector(m16)) == "Cannot set up \"aux-J\": pin J is a fixed pin (ignition)");

    const std::map<uint32_t, std::string> roles = {
        {FIXED_USB_DP, "usb-dp"},
        {FIXED_USB_DN, "usb-dn"},
        {FIXED_POWER_OUT, "power-out"},
        {FIXED_GND, "gnd"},
        {FIXED_DC_IN, "dc-in"},
        {FIXED_CAN_H, "can-h"},
        {FIXED_CAN_L, "can-l"},
        {FIXED_IGNITION, "ignition"},
        {FIXED_NC, "nc"},
        {42, "42"},
    };
    for(const auto& [role, name] : roles) {
        CHECK(plan("aux-X", Bias::Disabled, connector({fixedPin(0, "X", role)})) == "Cannot set up \"aux-X\": pin X is a fixed pin (" + name + ")");
    }
}

TEST_CASE("A pin without gpio is refused with its functions", "[rvc4][aux_connector]") {
    CHECK(plan("aux-1", Bias::Disabled, connector(devKit)) == "Cannot set up \"aux-1\": pin 1 has no function gpio, its functions are uart-rx, i2c-sda");
    CHECK(plan("aux-6", Bias::PullUp, connector(devKit)) == "Cannot set up \"aux-6\": pin 6 has no function gpio, its functions are uart-tx, i2c-scl");
    CHECK(plan("aux-2", Bias::Disabled, connector(oak4S)) == "Cannot set up \"aux-2\": pin 2 has no function gpio, its functions are fsync");

    const Pin everyOtherFunction = configurablePin(0, "X", {FUNC_UART_RX, FUNC_UART_TX, FUNC_I2C_SDA, FUNC_I2C_SCL, FUNC_FSYNC, FUNC_STROBE, FUNC_DETECT, 42});
    CHECK(plan("aux-X", Bias::Disabled, connector({everyOtherFunction}))
          == "Cannot set up \"aux-X\": pin X has no function gpio, its functions are uart-rx, uart-tx, i2c-sda, i2c-scl, fsync, strobe, detect, 42");
}

TEST_CASE("PULL_NONE turns the pull-up off where the driver allows it and keeps the board's pull elsewhere", "[rvc4][aux_connector]") {
    CHECK(plan("aux-L", Bias::Disabled, connector(m16)) == planned(10, PULL_OFF, 2));
    CHECK(plan("aux-E", Bias::Disabled, connector(m16)) == planned(4, PULL_OFF, 0));
    CHECK(plan("aux-M", Bias::Disabled, connector(m16)) == planned(11, PULL_OFF, 3));
    CHECK(plan("aux-1", Bias::Disabled, connector(pa9496R1)) == planned(0, PULL_OFF, 0));
    CHECK(plan("aux-7", Bias::Disabled, connector(pa9496R1)) == planned(6, PULL_DEFAULT, 3));
    CHECK(plan("aux-6", Bias::Disabled, connector(oak4S)) == planned(5, PULL_DEFAULT, 1));
    CHECK(plan("aux-X", Bias::Disabled, connector({gpioPin(0, "X", {FUNC_GPIO}, 0, 0)})) == planned(0, PULL_DEFAULT, 0));
}

TEST_CASE("PULL_UP asks for a pull-up the driver reports and is refused where it reports none", "[rvc4][aux_connector]") {
    CHECK(plan("aux-L", Bias::PullUp, connector(m16)) == planned(10, PULL_UP, 2));
    CHECK(plan("aux-E", Bias::PullUp, connector(m16)) == planned(4, PULL_UP, 0));
    CHECK(plan("aux-7", Bias::PullUp, connector(devKit)) == planned(6, PULL_UP, 0));
    CHECK(plan("aux-1", Bias::PullUp, connector(oak4S)) == planned(0, PULL_UP, 0));

    for(const std::string label : {"1", "2", "6"}) {
        CHECK(plan("aux-" + label, Bias::PullUp, connector(pa9496R1)) == "Cannot set up \"aux-" + label + "\": pin " + label + " has no pull-up as gpio");
    }
    CHECK(plan("aux-F", Bias::PullUp, connector(m16)) == "Cannot set up \"aux-F\": pin F has no pull-up as gpio");
    CHECK(plan("aux-M", Bias::PullUp, connector(m16)) == "Cannot set up \"aux-M\": pin M has no pull-up as gpio");
    CHECK(plan("aux-X", Bias::PullUp, connector({gpioPin(0, "X", {FUNC_GPIO}, 0, 0)})) == "Cannot set up \"aux-X\": pin X has no pull-up as gpio");
}

TEST_CASE("A held pin names its holder", "[rvc4][aux_connector]") {
    CHECK(plan("aux-1", Bias::Disabled, connector(with(pa9496R1, "1", python))) == "Cannot set up \"aux-1\": pin 1 is held by process 1234 (python3)");
    CHECK(plan("aux-1", Bias::Disabled, connector(with(pa9496R1, "1", exitedProcess))) == "Cannot set up \"aux-1\": pin 1 is held by process 4321");
    CHECK(plan("aux-6", Bias::Disabled, connector(with(oak4S, "6", PinState{KernelOwner{"aux-uart"}, false})))
          == "Cannot set up \"aux-6\": pin 6 is held by kernel driver aux-uart");
    CHECK(plan("aux-6", Bias::Disabled, connector(with(pa9496R1, "6", lineRequested)))
          == "Cannot set up \"aux-6\": pin 6 is in use as GPIO line aux-6 by \"gpiomon\"");
    CHECK(plan("aux-1", Bias::Disabled, connector(with(pa9496R1, "1", lineRequested))) == "Cannot set up \"aux-1\": pin 1 is in use as GPIO line aux-1");
    CHECK(plan("aux-6", Bias::Disabled, connector(with(pa9496R1, "6", PinState{ProcessOwner{1234}, true})))
          == "Cannot set up \"aux-6\": pin 6 is held by process 1234 (python3)");
}

TEST_CASE("The pull check of a held pin refuses what planGpio refuses for its pulls", "[rvc4][aux_connector]") {
    CHECK(checkGpioPull("1", PULL_CAP_OFF, Bias::PullUp) == "Cannot set up \"aux-1\": pin 1 has no pull-up as gpio");
    CHECK(checkGpioPull("M", PULL_CAP_OFF, Bias::PullUp) == "Cannot set up \"aux-M\": pin M has no pull-up as gpio");
    CHECK(checkGpioPull("X", 0, Bias::PullUp) == "Cannot set up \"aux-X\": pin X has no pull-up as gpio");
    CHECK(checkGpioPull("L", PULL_CAP_OFF | PULL_CAP_UP, Bias::PullUp) == std::nullopt);
    CHECK(checkGpioPull("7", PULL_CAP_UP, Bias::PullUp) == std::nullopt);
    CHECK(checkGpioPull("1", PULL_CAP_OFF, Bias::Disabled) == std::nullopt);
    CHECK(checkGpioPull("7", PULL_CAP_UP, Bias::Disabled) == std::nullopt);
    CHECK(checkGpioPull("X", 0, Bias::Disabled) == std::nullopt);

    for(const auto& pins : {devKit, oak4S, pa9496R1, m16}) {
        for(const Pin& pin : pins) {
            if(!pin.gpio) {
                continue;
            }
            for(Bias bias : {Bias::Disabled, Bias::PullUp}) {
                INFO("aux-" + pin.label + (bias == Bias::PullUp ? " PULL_UP" : " PULL_NONE"));
                auto planned = planGpio("aux-" + pin.label, bias, connector(pins));
                auto checked = checkGpioPull(pin.label, pin.gpioPullCaps, bias);
                if(checked) {
                    CHECK(outcome(planned) == *checked);
                } else {
                    CHECK(std::holds_alternative<GpioPlan>(planned));
                }
            }
        }
    }
}

TEST_CASE("A missing pull-up is refused before the holder is named", "[rvc4][aux_connector]") {
    CHECK(plan("aux-1", Bias::PullUp, connector(with(pa9496R1, "1", python))) == "Cannot set up \"aux-1\": pin 1 has no pull-up as gpio");
}

TEST_CASE("A frame sync controller on the FSYNC pin points to ISOLATED", "[rvc4][aux_connector]") {
    CHECK(plan("aux-2", Bias::Disabled, connector(with(pa9496R1, "2", fsyncStm)))
          == "Cannot set up \"aux-2\": pin 2 is held by kernel driver fsync-stm. Set the external frame sync role to ISOLATED before the pipeline starts to use pin 2 as GPIO");
    CHECK(plan("aux-M", Bias::Disabled, connector(with(m16, "M", fsyncStm)))
          == "Cannot set up \"aux-M\": pin M is held by kernel driver fsync-stm. Set the external frame sync role to ISOLATED before the pipeline starts to use pin M as GPIO");
    CHECK(plan("aux-2", Bias::Disabled, connector(with(pa9496R1, "2", python))) == "Cannot set up \"aux-2\": pin 2 is held by process 1234 (python3)");
    CHECK(plan("aux-2", Bias::Disabled, connector(pa9496R1)) == planned(1, PULL_OFF, 1));
}

TEST_CASE("DET stays detect while something is attached", "[rvc4][aux_connector]") {
    CHECK(plan("aux-7", Bias::Disabled, connector(pa9496R1, DETECT_0))
          == "Cannot set up \"aux-7\": pin 7 is busy: something is attached to DET. Unplug it to use pin 7 as GPIO");
    CHECK(plan("aux-E", Bias::PullUp, connector(m16, DETECT_0))
          == "Cannot set up \"aux-E\": pin E is busy: something is attached to DET. Unplug it to use pin E as GPIO");
    CHECK(plan("aux-7", Bias::Disabled, connector(with(devKit, "7", python), DETECT_0)) == "Cannot set up \"aux-7\": pin 7 is held by process 1234 (python3)");
    CHECK(plan("aux-1", Bias::Disabled, connector(pa9496R1, DETECT_0)) == planned(0, PULL_OFF, 0));
    CHECK(plan("aux-7", Bias::Disabled, connector(devKit, DETECT_1)) == planned(6, PULL_DEFAULT, 0));
    CHECK(plan("aux-7", Bias::Disabled, connector(devKit, DETECT_UNAVAILABLE)) == planned(6, PULL_DEFAULT, 0));
}

TEST_CASE("A free gpio pin plans its index, pull and line", "[rvc4][aux_connector]") {
    CHECK(plan("aux-7", Bias::Disabled, connector(devKit)) == planned(6, PULL_DEFAULT, 0));
    CHECK(plan("aux-1", Bias::Disabled, connector(oak4S)) == planned(0, PULL_DEFAULT, 0));
    CHECK(plan("aux-6", Bias::Disabled, connector(pa9496R1)) == planned(5, PULL_OFF, 2));
    CHECK(plan("aux-M", Bias::Disabled, connector(m16)) == planned(11, PULL_OFF, 3));

    auto otherChip = oak4S;
    otherChip[6].gpio = GpioLineRef{"gpiochip-aux", 17};
    CHECK(plan("aux-7", Bias::Disabled, connector(otherChip)) == "pin 6, pull 0, line gpiochip-aux 17");
}

TEST_CASE("A pin whose default function is in a unit plans the other pin of the unit as its partner", "[rvc4][aux_connector]") {
    auto partnerOf = [](const std::string& name, const std::vector<Pin>& pins) -> std::optional<std::string> {
        auto plan = planGpio(name, Bias::Disabled, connector(pins));
        const auto* planned = std::get_if<GpioPlan>(&plan);
        return planned ? planned->partner : std::optional<std::string>("refused: " + outcome(plan));
    };

    CHECK(partnerOf("aux-1", oak4S) == "aux-6");
    CHECK(partnerOf("aux-6", oak4S) == "aux-1");
    CHECK(partnerOf("aux-7", oak4S) == std::nullopt);

    for(const std::string label : {"1", "2", "6", "7"}) {
        CHECK(partnerOf("aux-" + label, pa9496R1) == std::nullopt);
    }
    CHECK(partnerOf("aux-1", uartByDefault(pa9496R1)) == "aux-6");
    CHECK(partnerOf("aux-6", uartByDefault(pa9496R1)) == "aux-1");
    CHECK(partnerOf("aux-2", uartByDefault(pa9496R1)) == std::nullopt);
    CHECK(partnerOf("aux-7", uartByDefault(pa9496R1)) == std::nullopt);

    for(const std::string label : {"E", "F", "L", "M"}) {
        CHECK(partnerOf("aux-" + label, m16) == std::nullopt);
    }
    CHECK(partnerOf("aux-L", uartByDefault(m16)) == "aux-F");
    CHECK(partnerOf("aux-F", uartByDefault(m16)) == "aux-L");
    CHECK(partnerOf("aux-M", uartByDefault(m16)) == std::nullopt);

    CHECK(partnerOf("aux-7", devKit) == std::nullopt);
}

TEST_CASE("The setup error names the pin and the reason", "[rvc4][aux_connector]") {
    CHECK(gpioSetupError("aux-1", "pin 1 is busy") == "Cannot set up \"aux-1\": pin 1 is busy");
}

TEST_CASE("A busy TLMM line of the connector names the pin or the control line", "[rvc4][aux_connector]") {
    CHECK(connectorHintForTlmm(129, "aux-1") == "TLMM 129 is connector pin 1, use GPIO.setup(\"aux-1\")");
    CHECK(connectorHintForTlmm(127, "aux-6") == "TLMM 127 is connector pin 6, use GPIO.setup(\"aux-6\")");
    CHECK(connectorHintForTlmm(81, "aux-connector") == "TLMM 81 is a control line of the aux connector");
    for(const std::string consumer : {"", "aux-", "aux", "AUX-1", "depthai-device", "fsync-stm"}) {
        CHECK(connectorHintForTlmm(15, consumer) == std::nullopt);
    }
}

TEST_CASE("The busy FSYNC pin names its label and holder", "[rvc4][aux_connector]") {
    using dai::gate::PinProblem;
    using dai::gate::pinReason;

    auto kernel = busyFsyncPin(with(m16, "M", fsyncStm));
    CHECK(kernel.problem == PinProblem::Busy);
    CHECK(kernel.pinLabel == "M");
    CHECK(pinReason(kernel) == "connector pin M (FSYNC) is held by kernel driver fsync-stm");

    CHECK(pinReason(busyFsyncPin(with(pa9496R1, "2", python))) == "connector pin 2 (FSYNC) is held by process 1234 (python3)");
    CHECK(pinReason(busyFsyncPin(with(pa9496R1, "2", lineRequested))) == "connector pin 2 (FSYNC) is in use as GPIO line aux-2");

    auto free = busyFsyncPin(devKit);
    CHECK(free.pinLabel == "2");
    CHECK_FALSE(free.holder.has_value());
    CHECK(pinReason(free) == "connector pin 2 (FSYNC) is busy");

    auto noFsyncPin = busyFsyncPin(without(devKit, "2"));
    CHECK(noFsyncPin.pinLabel == "");
    CHECK(pinReason(noFsyncPin) == "the FSYNC pin is busy");
}
