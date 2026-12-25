#include "utilities/AuxConnector.hpp"

#include <fcntl.h>
#include <linux/aux-connector.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <system_error>

#include "utilities/FileDescriptor.hpp"
#include "utilities/OSUtils.hpp"

namespace dai {
namespace aux {

static_assert(FIXED_NONE == AUX_FIXED_NONE && FIXED_USB_DP == AUX_FIXED_USB_DP && FIXED_USB_DN == AUX_FIXED_USB_DN && FIXED_POWER_OUT == AUX_FIXED_POWER_OUT
              && FIXED_GND == AUX_FIXED_GND && FIXED_DC_IN == AUX_FIXED_DC_IN && FIXED_CAN_H == AUX_FIXED_CAN_H && FIXED_CAN_L == AUX_FIXED_CAN_L
              && FIXED_IGNITION == AUX_FIXED_IGNITION && FIXED_NC == AUX_FIXED_NC);
static_assert(FUNC_GPIO == AUX_FUNC_GPIO && FUNC_UART_RX == AUX_FUNC_UART_RX && FUNC_UART_TX == AUX_FUNC_UART_TX && FUNC_I2C_SDA == AUX_FUNC_I2C_SDA
              && FUNC_I2C_SCL == AUX_FUNC_I2C_SCL && FUNC_FSYNC == AUX_FUNC_FSYNC && FUNC_STROBE == AUX_FUNC_STROBE && FUNC_DETECT == AUX_FUNC_DETECT);
static_assert(UNIT_NONE == AUX_UNIT_NONE && UNIT_UART == AUX_UNIT_UART && UNIT_I2C == AUX_UNIT_I2C);
static_assert(PULL_DEFAULT == AUX_PULL_DEFAULT && PULL_OFF == AUX_PULL_OFF && PULL_UP == AUX_PULL_UP && PULL_CAP_OFF == AUX_PULL_CAP_OFF
              && PULL_CAP_UP == AUX_PULL_CAP_UP);
static_assert(DETECT_0 == AUX_DETECT_0 && DETECT_1 == AUX_DETECT_1 && DETECT_UNAVAILABLE == AUX_DETECT_UNAVAILABLE);

namespace {

template <std::size_t N>
std::string fixedString(const char (&chars)[N]) {
    return std::string(chars, strnlen(chars, N));  // A kernel string that fills its whole array has no NUL
}

int acquireGpio(int fd, uint32_t pin, uint32_t pull) {
    aux_request acquire{};
    acquire.size = sizeof(acquire);
    acquire.pin = pin;
    acquire.function = AUX_FUNC_GPIO;
    acquire.direction = AUX_DIR_DEFAULT;
    acquire.pull = pull;
    return ioctl(fd, AUX_IOC_ACQUIRE, &acquire) == 0 ? 0 : errno;
}

}  // namespace

std::optional<std::filesystem::path> findChip(const std::string& label) {
    std::error_code ec;
    for(std::filesystem::directory_iterator entry("/dev", ec), end; !ec && entry != end; entry.increment(ec)) {
        if(entry->path().filename().string().rfind("gpiochip", 0) != 0) {
            continue;
        }
        FileDescriptor chipFd(open(entry->path().c_str(), O_RDONLY | O_CLOEXEC));
        gpiochip_info chip{};
        if(chipFd.fd >= 0 && ioctl(chipFd.fd, GPIO_GET_CHIPINFO_IOCTL, &chip) == 0 && fixedString(chip.label) == label) {
            return entry->path();
        }
    }
    return std::nullopt;
}

bool fsyncLinkedToConnector(const std::filesystem::path& deviceTree) {
    auto node = gate::readDeviceTreeString(deviceTree / "aliases/stm_fsync");
    if(!node || node->empty()) {
        return false;
    }
    std::error_code ec;
    if(!std::filesystem::exists(deviceTree / std::filesystem::path(*node).relative_path() / "luxonis,aux-connector", ec)) {
        return false;
    }
    auto status = gate::readDeviceTreeString(deviceTree / "aux-connector/status");
    return !status || *status == "okay" || *status == "ok";
}

bool connectorBound(const std::filesystem::path& device) {
    int fd = open(device.c_str(), O_RDONLY | O_CLOEXEC);
    if(fd < 0) {
        return false;
    }
    close(fd);
    return true;
}

Pin parsePin(const aux_pin_info& info, const aux_pin_state& state) {
    Pin pin{info.pin, fixedString(info.label), info.fixed, {}, 0, std::nullopt, {NoOwner{}, (state.flags & AUX_PIN_FLAG_LINE) != 0}};
    for(uint32_t i = 0; i < std::min<uint32_t>(info.nfuncs, AUX_MAX_PIN_FUNCS); i++) {
        pin.functions.push_back(info.funcs[i].function);
        if(info.funcs[i].function == AUX_FUNC_GPIO) {
            pin.gpioPullCaps = info.funcs[i].pulls;
        }
        if(info.funcs[i].unit != AUX_UNIT_NONE) {
            pin.units.push_back(info.funcs[i].unit);
        }
        if(info.funcs[i].function == info.default_function) {
            pin.defaultUnit = info.funcs[i].unit;
        }
    }
    if(info.gpio.chip[0] != '\0') {
        pin.gpio = GpioLineRef{fixedString(info.gpio.chip), info.gpio.offset};
    }
    switch(state.owner.type) {
        case AUX_OWNER_ME:
        case AUX_OWNER_OTHER:
            pin.state.owner = ProcessOwner{static_cast<pid_t>(state.owner.pid)};
            break;
        case AUX_OWNER_KERNEL:
            pin.state.owner = KernelOwner{fixedString(state.owner.name)};
            break;
        default:
            break;
    }
    return pin;
}

std::variant<Connector, int> readConnector(const std::filesystem::path& device) {
    FileDescriptor connector(open(device.c_str(), O_RDONLY | O_CLOEXEC));
    if(connector.fd < 0) {
        return errno;
    }
    aux_info info{};
    info.size = sizeof(info);
    if(ioctl(connector.fd, AUX_IOC_INFO, &info) != 0) {
        return errno;
    }
    aux_state state{};
    state.size = sizeof(state);
    if(ioctl(connector.fd, AUX_IOC_STATE, &state) != 0) {
        return errno;
    }
    Connector read{{}, state.detect};
    for(uint32_t index = 0; index < std::min<uint32_t>(info.npins, AUX_MAX_PINS); index++) {
        aux_pin_info pinInfo{};
        pinInfo.size = sizeof(pinInfo);
        pinInfo.pin = index;
        if(ioctl(connector.fd, AUX_IOC_PIN_INFO, &pinInfo) != 0) {
            return errno;
        }
        read.pins.push_back(parsePin(pinInfo, state.pins[index]));
    }
    return read;
}

std::string readComm(pid_t pid) {
    std::ifstream file("/proc/" + std::to_string(pid) + "/comm");
    std::string comm;
    std::getline(file, comm);
    return comm;
}

std::string lineConsumer(const std::filesystem::path& chip, uint32_t offset) {
    FileDescriptor chipFd(open(chip.c_str(), O_RDONLY | O_CLOEXEC));
    gpio_v2_line_info lineInfo{};
    lineInfo.offset = offset;
    if(chipFd.fd < 0 || ioctl(chipFd.fd, GPIO_V2_GET_LINEINFO_IOCTL, &lineInfo) != 0) {
        return "";
    }
    std::string consumer = fixedString(lineInfo.consumer);
    return consumer == "?" ? "" : consumer;  // gpiolib names the consumer of a request that gave none "?"
}

std::variant<AcquiredLine, std::string> GpioPins::acquire(const std::string& name, Bias bias) {
    auto connector = readConnector();
    auto plan = planGpio(name, bias, connector);
    if(const auto* error = std::get_if<std::string>(&plan)) {
        return *error;
    }
    const auto& request = std::get<GpioPlan>(plan);
    const auto& pins = std::get<Connector>(connector).pins;
    auto planned = std::find_if(pins.begin(), pins.end(), [&request](const Pin& candidate) { return candidate.index == request.pin; });
    const std::string label = *connectorLabel(name);
    const std::string pin = "pin " + label;
    auto chip = findChip(request.line.chip);
    if(!chip) {
        return gpioSetupError(name, "no gpiochip " + request.line.chip + " for " + pin);
    }
    if(file.fd < 0) {
        file.fd = open("/dev/aux-connector", O_RDWR | O_CLOEXEC);
        if(file.fd < 0) {
            return gpioSetupError(name, "cannot open /dev/aux-connector: " + std::string(std::strerror(errno)));
        }
    }

    if(int err = acquireGpio(file.fd, request.pin, request.pull)) {
        if(err == EBUSY) {
            auto whyBusy = planGpio(name, bias, readConnector());
            if(const auto* error = std::get_if<std::string>(&whyBusy)) {
                return *error;
            }
            return gpioSetupError(name, pin + " is busy");
        }
        return gpioSetupError(name, pin + ": " + std::strerror(err));
    }
    return AcquiredLine{request.pin, label, std::move(*chip), request.line.offset, planned->gpioPullCaps, request.partner};
}

std::optional<std::string> GpioPins::acquireAgain(const std::string& name, const AcquiredLine& line, Bias bias) {
    if(int err = acquireGpio(file.fd, line.pin, gpioPull(line.gpioPullCaps, bias))) {
        return gpioSetupError(name, "pin " + line.label + ": " + std::strerror(err));
    }
    return std::nullopt;
}

std::error_code GpioPins::release(uint32_t pin) {
    aux_request release{};
    release.size = sizeof(release);
    release.pin = pin;
    return ioctl(file.fd, AUX_IOC_RELEASE, &release) == 0 ? std::error_code() : std::error_code(errno, std::generic_category());
}

bool GpioPins::holds(uint32_t pin) const {
    aux_state state{};
    state.size = sizeof(state);
    return ioctl(file.fd, AUX_IOC_STATE, &state) != 0 || state.pins[pin].owner.type == AUX_OWNER_ME;
}

}  // namespace aux
}  // namespace dai
