#pragma once

#include <sys/types.h>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <system_error>
#include <variant>
#include <vector>

#include "utilities/FileDescriptor.hpp"
#include "utilities/FsyncRole.hpp"

struct aux_pin_info;
struct aux_pin_state;

namespace dai {
namespace aux {

bool fsyncLinkedToConnector(const std::filesystem::path& deviceTree = "/proc/device-tree");  // fsync-stm looks the connector up only with this link

bool connectorBound(const std::filesystem::path& device = "/dev/aux-connector");

struct GpioLineRef {
    std::string chip;
    uint32_t offset;
};

struct NoOwner {};
struct ProcessOwner {
    pid_t pid;
};
struct KernelOwner {
    std::string name;
};
using Owner = std::variant<NoOwner, ProcessOwner, KernelOwner>;

struct PinState {
    Owner owner;
    bool lineRequested;
};

uint32_t constexpr FIXED_NONE = 0;  // The AUX_* ids of linux/aux-connector.h, which only device builds have; AuxConnector.cpp checks that they match
uint32_t constexpr FIXED_USB_DP = 1;
uint32_t constexpr FIXED_USB_DN = 2;
uint32_t constexpr FIXED_POWER_OUT = 3;
uint32_t constexpr FIXED_GND = 4;
uint32_t constexpr FIXED_DC_IN = 5;
uint32_t constexpr FIXED_CAN_H = 6;
uint32_t constexpr FIXED_CAN_L = 7;
uint32_t constexpr FIXED_IGNITION = 8;
uint32_t constexpr FIXED_NC = 9;

uint32_t constexpr FUNC_GPIO = 0;
uint32_t constexpr FUNC_UART_RX = 1;
uint32_t constexpr FUNC_UART_TX = 2;
uint32_t constexpr FUNC_I2C_SDA = 3;
uint32_t constexpr FUNC_I2C_SCL = 4;
uint32_t constexpr FUNC_FSYNC = 5;
uint32_t constexpr FUNC_STROBE = 6;
uint32_t constexpr FUNC_DETECT = 7;

uint32_t constexpr UNIT_NONE = 0;
uint32_t constexpr UNIT_UART = 1;
uint32_t constexpr UNIT_I2C = 2;

uint32_t constexpr PULL_DEFAULT = 0;
uint32_t constexpr PULL_OFF = 1;
uint32_t constexpr PULL_UP = 2;
uint32_t constexpr PULL_CAP_OFF = 1 << PULL_OFF;
uint32_t constexpr PULL_CAP_UP = 1 << PULL_UP;

uint32_t constexpr DETECT_0 = 0;
uint32_t constexpr DETECT_1 = 1;
uint32_t constexpr DETECT_UNAVAILABLE = 2;

struct Pin {
    uint32_t index;
    std::string label;
    uint32_t fixed;
    std::vector<uint32_t> functions;  // AUX_FUNC_*, empty on a fixed pin
    uint32_t gpioPullCaps;
    std::optional<GpioLineRef> gpio;
    PinState state;
    std::vector<uint32_t> units = {};  // AUX_UNIT_* of its functions that are in a unit
    uint32_t defaultUnit = UNIT_NONE;
};

struct Connector {
    std::vector<Pin> pins;
    uint32_t detect;
};

Pin parsePin(const aux_pin_info& info, const aux_pin_state& state);
std::optional<Pin> findPinWithFunction(const std::vector<Pin>& pins, uint32_t function);

std::variant<Connector, int> readConnector(const std::filesystem::path& device = "/dev/aux-connector");

std::string readComm(pid_t pid);

std::optional<std::filesystem::path> findChip(const std::string& label);

std::string lineConsumer(const std::filesystem::path& chip, uint32_t offset);

std::optional<std::string> connectorLabel(const std::string& name);

std::optional<std::string> connectorHintForTlmm(int tlmm, const std::string& consumer);

gate::PinUnavailable busyFsyncPin(const std::vector<Pin>& pins);

enum class Bias {
    Disabled,
    PullDown,
    PullUp,
};

struct GpioPlan {
    uint32_t pin;
    uint32_t pull;
    GpioLineRef line;
    std::optional<std::string> partner = std::nullopt;  // Line name of the pin that returns to its default together with this one
};

std::optional<std::string> checkGpioRequest(const std::string& name, Bias bias);  // Needs no connector state, so setup runs it before any release

std::optional<std::string> checkGpioPull(const std::string& label, uint32_t gpioPullCaps, Bias bias);

uint32_t gpioPull(uint32_t gpioPullCaps, Bias bias);  // The ACQUIRE pull for a bias that checkGpioPull accepts

std::variant<GpioPlan, std::string> planGpio(const std::string& name, Bias bias, const std::variant<Connector, int>& connector);

std::string gpioSetupError(const std::string& name, const std::string& reason);

struct AcquiredLine {
    uint32_t pin;
    std::string label;
    std::filesystem::path chip;
    uint32_t offset;
    uint32_t gpioPullCaps;
    std::optional<std::string> partner;
};

class GpioPins {
   public:
    GpioPins() = default;
    GpioPins(const GpioPins&) = delete;
    GpioPins& operator=(const GpioPins&) = delete;

    std::variant<AcquiredLine, std::string> acquire(const std::string& name, Bias bias);

    std::optional<std::string> acquireAgain(const std::string& name, const AcquiredLine& line, Bias bias);  // The pin must be ours and its line closed

    std::error_code release(uint32_t pin);

    bool holds(uint32_t pin) const;  // Also true when the state cannot be read

   private:
    FileDescriptor file;
};

}  // namespace aux
}  // namespace dai
