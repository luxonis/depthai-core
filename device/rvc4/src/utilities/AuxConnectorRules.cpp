#include <algorithm>
#include <cerrno>
#include <cstring>
#include <map>

#include "utilities/AuxConnector.hpp"

namespace dai {
namespace aux {

namespace {

const std::string linePrefix = "aux-";

bool hasFunction(const Pin& pin, uint32_t function) {
    return std::find(pin.functions.begin(), pin.functions.end(), function) != pin.functions.end();
}

std::optional<gate::Holder> holderOf(const Pin& pin) {
    if(const auto* process = std::get_if<ProcessOwner>(&pin.state.owner)) {
        return gate::ProcessHolder{process->pid, readComm(process->pid)};
    }
    if(const auto* kernel = std::get_if<KernelOwner>(&pin.state.owner)) {
        return gate::KernelHolder{kernel->name};
    }
    if(pin.state.lineRequested) {
        auto chip = pin.gpio ? findChip(pin.gpio->chip) : std::nullopt;
        return gate::LineHolder{linePrefix + pin.label, chip ? lineConsumer(*chip, pin.gpio->offset) : ""};
    }
    return std::nullopt;
}

const std::map<uint32_t, std::string> functionNames = {
    {FUNC_GPIO, "gpio"},
    {FUNC_UART_RX, "uart-rx"},
    {FUNC_UART_TX, "uart-tx"},
    {FUNC_I2C_SDA, "i2c-sda"},
    {FUNC_I2C_SCL, "i2c-scl"},
    {FUNC_FSYNC, "fsync"},
    {FUNC_STROBE, "strobe"},
    {FUNC_DETECT, "detect"},
};

const std::map<uint32_t, std::string> fixedRoleNames = {
    {FIXED_USB_DP, "usb-dp"},
    {FIXED_USB_DN, "usb-dn"},
    {FIXED_POWER_OUT, "power-out"},
    {FIXED_GND, "gnd"},
    {FIXED_DC_IN, "dc-in"},
    {FIXED_CAN_H, "can-h"},
    {FIXED_CAN_L, "can-l"},
    {FIXED_IGNITION, "ignition"},
    {FIXED_NC, "nc"},
};

std::string nameOf(const std::map<uint32_t, std::string>& names, uint32_t id) {
    auto name = names.find(id);
    return name == names.end() ? std::to_string(id) : name->second;
}

std::optional<std::string> unitPartner(const std::vector<Pin>& pins, const Pin& pin) {
    if(pin.defaultUnit == UNIT_NONE) {  // A set-up pin is gpio, which is in no unit, so only its default unit ties it to another pin
        return std::nullopt;
    }
    auto partner = std::find_if(pins.begin(), pins.end(), [&pin](const Pin& other) {
        return other.index != pin.index && std::find(other.units.begin(), other.units.end(), pin.defaultUnit) != other.units.end();
    });
    return partner == pins.end() ? std::nullopt : std::optional<std::string>(linePrefix + partner->label);
}

}  // namespace

std::optional<std::string> connectorLabel(const std::string& name) {
    if(name.size() <= linePrefix.size() || name.compare(0, linePrefix.size(), linePrefix) != 0) {
        return std::nullopt;
    }
    return name.substr(linePrefix.size());
}

std::optional<Pin> findPinWithFunction(const std::vector<Pin>& pins, uint32_t function) {
    auto pin = std::find_if(pins.begin(), pins.end(), [function](const Pin& candidate) { return hasFunction(candidate, function); });
    if(pin == pins.end()) {
        return std::nullopt;
    }
    return *pin;
}

std::optional<std::string> connectorHintForTlmm(int tlmm, const std::string& consumer) {
    const std::string tlmmName = "TLMM " + std::to_string(tlmm);
    if(consumer == "aux-connector") {
        return tlmmName + " is a control line of the aux connector";
    }
    if(auto label = connectorLabel(consumer)) {
        return tlmmName + " is connector pin " + *label + ", use GPIO.setup(\"" + consumer + "\")";
    }
    return std::nullopt;
}

gate::PinUnavailable busyFsyncPin(const std::vector<Pin>& pins) {
    auto pin = findPinWithFunction(pins, FUNC_FSYNC);
    if(!pin) {
        return {gate::PinProblem::Busy, "", std::nullopt};
    }
    return {gate::PinProblem::Busy, pin->label, holderOf(*pin)};
}

std::string gpioSetupError(const std::string& name, const std::string& reason) {
    return "Cannot set up \"" + name + "\": " + reason;
}

std::optional<std::string> checkGpioRequest(const std::string& name, Bias bias) {
    if(!connectorLabel(name)) {
        return gpioSetupError(name, "a connector pin is named \"aux-<label>\", such as \"aux-1\"");
    }
    if(bias == Bias::PullDown) {
        return gpioSetupError(name, "connector pins have no pull-down");
    }
    return std::nullopt;
}

std::optional<std::string> checkGpioPull(const std::string& label, uint32_t gpioPullCaps, Bias bias) {
    if(bias == Bias::PullUp && !(gpioPullCaps & PULL_CAP_UP)) {
        return gpioSetupError(linePrefix + label, "pin " + label + " has no pull-up as gpio");
    }
    return std::nullopt;
}

uint32_t gpioPull(uint32_t gpioPullCaps, Bias bias) {
    if(bias == Bias::PullUp) {
        return PULL_UP;
    }
    return bias == Bias::Disabled && (gpioPullCaps & PULL_CAP_OFF) ? PULL_OFF : PULL_DEFAULT;
}

std::variant<GpioPlan, std::string> planGpio(const std::string& name, Bias bias, const std::variant<Connector, int>& connector) {
    if(auto error = checkGpioRequest(name, bias)) {
        return *error;
    }
    auto refuse = [&name](const std::string& reason) { return gpioSetupError(name, reason); };
    const std::string label = *connectorLabel(name);
    if(const int* err = std::get_if<int>(&connector)) {
        return refuse(*err == ENOENT ? "this device has no aux connector driver" : "cannot read /dev/aux-connector: " + std::string(std::strerror(*err)));
    }

    const Connector& read = std::get<Connector>(connector);
    auto pin = std::find_if(read.pins.begin(), read.pins.end(), [&label](const Pin& candidate) { return candidate.label == label; });
    if(pin == read.pins.end()) {
        return refuse("no pin " + label + " on this board");
    }
    if(pin->fixed != FIXED_NONE) {
        return refuse("pin " + label + " is a fixed pin (" + nameOf(fixedRoleNames, pin->fixed) + ")");
    }
    if(!pin->gpio) {
        std::string functions;
        for(uint32_t function : pin->functions) {
            functions += (functions.empty() ? "" : ", ") + nameOf(functionNames, function);
        }
        return refuse("pin " + label + " has no function gpio, its functions are " + functions);
    }

    if(auto error = checkGpioPull(label, pin->gpioPullCaps, bias)) {
        return *error;
    }

    if(auto holder = holderOf(*pin)) {
        std::string reason = "pin " + label + " " + gate::holderText(*holder);
        if(std::holds_alternative<gate::KernelHolder>(*holder) && hasFunction(*pin, FUNC_FSYNC)) {
            reason += ". Set the external frame sync role to ISOLATED before the pipeline starts to use pin " + label + " as GPIO";
        }
        return refuse(reason);
    }
    if(read.detect == DETECT_0 && hasFunction(*pin, FUNC_DETECT)) {
        return refuse("pin " + label + " is busy: something is attached to DET. Unplug it to use pin " + label + " as GPIO");
    }
    return GpioPlan{pin->index, gpioPull(pin->gpioPullCaps, bias), *pin->gpio, unitPartner(read.pins, *pin)};
}

}  // namespace aux
}  // namespace dai
