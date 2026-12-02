#include "GPIOBindings.hpp"
#include "utilities/AuxConnector.hpp"
#include "utilities/ErrorMacros.hpp"
#include "utilities/GpioLine.hpp"

#include <atomic>
#include <bitset>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <variant>

#include <pybind11/chrono.h>
#include <pybind11/embed.h>  // everything needed for embedding
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

constexpr char GPIO_CHIP_PATH[] = "/dev/gpiochip0";

PYBIND11_EMBEDDED_MODULE(GPIO, m) {
    python::gpio::bind(m);
}

namespace py = pybind11;

namespace python {
namespace gpio {

static std::atomic<bool> initialized{false};

enum class Direction {
    IN = 0,
    OUT,
};

enum class State {
    LOW = 0,
    HIGH = 1,
};

enum class PullDownUp {
    PULL_NONE = 0,
    PULL_DOWN,
    PULL_UP,
};

enum class Edge {
    RISING = 0,
    FALLING = 1,
    LEVEL_HIGH = 2,
    LEVEL_LOW = 3,
};

std::unordered_map<int, dai::gpio::Line> gpioHandleMap;
std::unordered_map<int, py::object> gpioCallbackMap;

struct ConnectorLine {
    dai::aux::AcquiredLine acquired;
    dai::aux::Bias bias;
    std::optional<dai::gpio::Line> line;  // Empty while a failed RELEASE leaves the pin ours, so that a later release can retry it
};

dai::aux::GpioPins connectorPins;
std::unordered_map<std::string, ConnectorLine> connectorLineMap;

std::thread interruptHandlerThread;

std::condition_variable gpioCv;
std::mutex gpioMutex;

std::bitset<256> gpioEventMap;
std::bitset<256> gpioEventCallbackMask;

dai::gpio::Direction toDirection(Direction dir) {
    switch(dir) {
        case Direction::IN:
            return dai::gpio::Direction::Input;
        case Direction::OUT:
            return dai::gpio::Direction::Output;
        default:
            throw std::runtime_error("Invalid direction set for gpio!");
    }
}

dai::gpio::Bias toBias(PullDownUp pud) {
    switch(pud) {
        case PullDownUp::PULL_NONE:
            return dai::gpio::Bias::Disabled;
        case PullDownUp::PULL_DOWN:
            return dai::gpio::Bias::PullDown;
        case PullDownUp::PULL_UP:
            return dai::gpio::Bias::PullUp;
        default:
            throw std::runtime_error("Invalid pull setting for gpio!");
    }
}

dai::aux::Bias toConnectorBias(PullDownUp pud) {
    switch(pud) {
        case PullDownUp::PULL_NONE:
            return dai::aux::Bias::Disabled;
        case PullDownUp::PULL_DOWN:
            return dai::aux::Bias::PullDown;
        case PullDownUp::PULL_UP:
            return dai::aux::Bias::PullUp;
        default:
            throw std::runtime_error("Invalid pull setting for gpio!");
    }
}

std::error_code releasePin(const dai::aux::AcquiredLine& acquired) {
    auto error = connectorPins.release(acquired.pin);
    if(error && !connectorPins.holds(acquired.pin)) {  // The driver drops the lock before it returns the pin to its default, and retries a failed return
        DAI_WARN("pin {} did not return to its default yet ({}), the aux connector driver retries it", acquired.label, error.message());
        return {};
    }
    return error;
}

bool releaseConnectorLine(const std::string& name) {
    auto held = connectorLineMap.find(name);
    if(held == connectorLineMap.end()) {
        return false;
    }
    held->second.line.reset();
    if(auto error = releasePin(held->second.acquired)) {
        throw std::runtime_error("Cannot release \"" + name + "\": " + error.message());
    }
    connectorLineMap.erase(held);
    return true;
}

void requestConnectorLine(const std::string& name, ConnectorLine& held, dai::gpio::Direction direction) {
    try {
        held.line.emplace(held.acquired.chip.string(), held.acquired.offset, name, direction, dai::gpio::Bias::AsIs, "depthai-device");
    } catch(const std::exception& error) {
        auto setupError = dai::aux::gpioSetupError(name, error.what());
        try {
            releaseConnectorLine(name);
        } catch(const std::exception& releaseError) {
            throw std::runtime_error(setupError + ". " + releaseError.what());
        }
        throw std::runtime_error(setupError);
    }
}

void bind(py::module_ m) {
    if(initialized.exchange(true)) {
        return;
    }

    py::enum_<Direction>(m, "Direction").value("IN", Direction::IN).value("OUT", Direction::OUT).export_values();

    py::enum_<State>(m, "State").value("LOW", State::LOW).value("HIGH", State::HIGH).export_values();

    py::enum_<PullDownUp>(m, "PullDownUp")
        .value("PULL_NONE", PullDownUp::PULL_NONE)
        .value("PULL_DOWN", PullDownUp::PULL_DOWN)
        .value("PULL_UP", PullDownUp::PULL_UP)
        .export_values();

    py::enum_<Edge>(m, "Edge")
        .value("RISING", Edge::RISING)
        .value("FALLING", Edge::FALLING)
        .value("LEVEL_HIGH", Edge::LEVEL_HIGH)
        .value("LEVEL_LOW", Edge::LEVEL_LOW)
        .export_values();

    m.def(
        "setup",
        [](int gpio, Direction dir, PullDownUp pud, bool exclusive) -> int {
            (void)exclusive;
            auto direction = toDirection(dir);
            auto bias = toBias(pud);
            gpioHandleMap.erase(gpio);
            try {
                gpioHandleMap.emplace(gpio, dai::gpio::Line(GPIO_CHIP_PATH, gpio, std::to_string(gpio), direction, bias, "depthai-device"));
            } catch(const std::exception& error) {
                auto hint = dai::aux::connectorHintForTlmm(gpio, dai::aux::lineConsumer(GPIO_CHIP_PATH, gpio));
                if(!hint) {
                    throw;
                }
                throw std::runtime_error(std::string(error.what()) + ". " + *hint);
            }
            return 0;
        },
        py::arg("gpio"),
        py::arg("dir") = Direction::IN,
        py::arg("pud") = PullDownUp::PULL_NONE,
        py::arg("exclusive") = false);

    m.def(
        "setup",
        [](const std::string& name, Direction dir, PullDownUp pud, bool exclusive) -> int {
            (void)exclusive;
            auto direction = toDirection(dir);
            auto bias = toConnectorBias(pud);
            if(auto error = dai::aux::checkGpioRequest(name, bias)) {
                throw std::runtime_error(*error);
            }
            auto held = connectorLineMap.find(name);
            if(held != connectorLineMap.end() && held->second.bias == bias) {
                held->second.line.reset();  // Frees only the line, the pin stays gpio with its pull until a RELEASE
                requestConnectorLine(name, held->second, direction);
                return 0;
            }
            if(held != connectorLineMap.end()) {
                if(auto error = dai::aux::checkGpioPull(held->second.acquired.label, held->second.acquired.gpioPullCaps, bias)) {
                    throw std::runtime_error(*error);
                }
            }
            releaseConnectorLine(name);
            auto acquired = connectorPins.acquire(name, bias);
            if(const auto* error = std::get_if<std::string>(&acquired)) {
                throw std::runtime_error(*error);
            }
            auto record = connectorLineMap.emplace(name, ConnectorLine{std::get<dai::aux::AcquiredLine>(acquired), bias, std::nullopt}).first;
            requestConnectorLine(name, record->second, direction);
            return 0;
        },
        py::arg("gpio"),
        py::arg("dir") = Direction::IN,
        py::arg("pud") = PullDownUp::PULL_NONE,
        py::arg("exclusive") = false);

    m.def("release", [](int gpio) -> int {
        if(gpioHandleMap.count(gpio) > 0) {
            gpioHandleMap.erase(gpio);
            return 0;
        }

        return 1;
    });

    m.def("write", [](int gpio, int value) -> int {
        if(gpioHandleMap.count(gpio) > 0) {
            // TODO(Morato) handle case if pin is in input mode
            gpioHandleMap.at(gpio).setValue(value);
            return 0;
        }
        return 1;
    });

    m.def("read", [](int gpio) -> int {
        if(gpioHandleMap.count(gpio) > 0) {
            // TODO(Morato) handle the case if the pin is in output mode
            return gpioHandleMap.at(gpio).getValue();
        }
        return -1;
    });

    m.def("release", [](const std::string& name) -> int { return releaseConnectorLine(name) ? 0 : 1; });

    m.def("write", [](const std::string& name, int value) -> int {
        auto held = connectorLineMap.find(name);
        if(held == connectorLineMap.end() || !held->second.line) {
            return 1;
        }
        held->second.line->setValue(value);
        return 0;
    });

    m.def("read", [](const std::string& name) -> int {
        auto held = connectorLineMap.find(name);
        return held == connectorLineMap.end() || !held->second.line ? -1 : held->second.line->getValue();
    });
}

}  // namespace gpio
}  // namespace python
