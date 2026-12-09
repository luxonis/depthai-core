#include "pipeline/node/Script/ConnectorGpio.hpp"

#include <stdexcept>
#include <utility>
#include <variant>

namespace dai {
namespace aux {

ConnectorGpio::ConnectorGpio(std::function<void(const std::string&)> warn) : warn(std::move(warn)) {}

std::error_code ConnectorGpio::releasePin(const AcquiredLine& acquired) {
    auto error = pins.release(acquired.pin);
    if(error && !pins.holds(acquired.pin)) {  // The driver drops the lock before it returns the pin to its default, and retries a failed return
        warn("pin " + acquired.label + " did not return to its default yet (" + error.message() + "), the aux connector driver retries it");
        return {};
    }
    return error;
}

bool ConnectorGpio::release(const std::string& name) {
    auto held = lines.find(name);
    if(held == lines.end()) {
        return false;
    }
    const bool setUp = std::holds_alternative<gpio::Line>(held->second.state);
    held->second.state = Parked{};
    const auto& partner = held->second.acquired.partner;
    if(partner && lineOf(*partner)) {
        return setUp;  // A RELEASE would also return the partner and drop its lock, so the pin waits for the partner's release
    }
    if(auto error = releasePin(held->second.acquired)) {
        throw std::runtime_error("Cannot release \"" + name + "\": " + error.message());
    }
    if(partner) {
        auto parked = lines.find(*partner);
        if(parked != lines.end()) {
            lines.erase(parked);
        }
    }
    lines.erase(held);
    return true;
}

void ConnectorGpio::failSetup(const std::string& name, const std::string& setupError) {
    try {
        release(name);
    } catch(const std::exception& releaseError) {
        throw std::runtime_error(setupError + ". " + releaseError.what());
    }
    throw std::runtime_error(setupError);
}

void ConnectorGpio::requestLine(const std::string& name, ConnectorLine& held, gpio::Direction direction) {
    try {
        held.state = gpio::Line(held.acquired.chip.string(), held.acquired.offset, name, direction, gpio::Bias::AsIs, "depthai-device");
    } catch(const std::exception& error) {
        failSetup(name, gpioSetupError(name, error.what()));
    }
}

void ConnectorGpio::setup(const std::string& name, gpio::Direction direction, Bias bias) {
    if(auto error = checkGpioRequest(name, bias)) {
        throw std::runtime_error(*error);
    }
    auto held = lines.find(name);
    if(held == lines.end()) {
        auto acquired = pins.acquire(name, bias);
        if(const auto* error = std::get_if<std::string>(&acquired)) {
            throw std::runtime_error(*error);
        }
        held = lines.emplace(name, ConnectorLine{std::get<AcquiredLine>(acquired), bias, Parked{}}).first;
        requestLine(name, held->second, direction);
        return;
    }

    ConnectorLine& record = held->second;
    if(auto error = checkGpioPull(record.acquired.label, record.acquired.gpioPullCaps, bias)) {
        throw std::runtime_error(*error);
    }
    if(const auto* line = std::get_if<gpio::Line>(&record.state); line && record.bias == bias) {
        try {
            line->setDirection(direction);
        } catch(const std::exception& error) {
            throw std::runtime_error(gpioSetupError(name, error.what()));
        }
        return;
    }
    record.state = Parked{};  // The driver refuses a new pull while the line is requested
    if(auto error = pins.acquireAgain(name, record.acquired, bias)) {
        failSetup(name, *error);
    }
    record.bias = bias;
    requestLine(name, record, direction);
}

const gpio::Line* ConnectorGpio::lineOf(const std::string& name) const {
    auto held = lines.find(name);
    return held == lines.end() ? nullptr : std::get_if<gpio::Line>(&held->second.state);
}

bool ConnectorGpio::write(const std::string& name, int value) {
    const auto* line = lineOf(name);
    if(!line) {
        return false;
    }
    line->setValue(value);
    return true;
}

int ConnectorGpio::read(const std::string& name) {
    const auto* line = lineOf(name);
    return line ? line->getValue() : -1;
}

}  // namespace aux
}  // namespace dai
