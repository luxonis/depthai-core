#pragma once

#include <sys/types.h>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <variant>
#include <vector>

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

struct Pin {
    uint32_t index;
    std::string label;
    std::vector<uint32_t> functions;  // AUX_FUNC_*, empty on a fixed pin
    std::optional<GpioLineRef> gpio;
    PinState state;
};

Pin parsePin(const aux_pin_info& info, const aux_pin_state& state);
std::optional<Pin> findPinWithFunction(const std::vector<Pin>& pins, uint32_t function);

std::variant<std::vector<Pin>, int> readConnector(const std::filesystem::path& device = "/dev/aux-connector");

std::string readComm(pid_t pid);

std::string lineConsumer(const GpioLineRef& line);

gate::PinUnavailable busyFsyncPin(const std::vector<Pin>& pins);

}  // namespace aux
}  // namespace dai
