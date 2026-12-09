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
    held->second.line.reset();
    if(auto error = releasePin(held->second.acquired)) {
        throw std::runtime_error("Cannot release \"" + name + "\": " + error.message());
    }
    lines.erase(held);
    return true;
}

void ConnectorGpio::requestLine(const std::string& name, ConnectorLine& held, gpio::Direction direction) {
    try {
        held.line.emplace(held.acquired.chip.string(), held.acquired.offset, name, direction, gpio::Bias::AsIs, "depthai-device");
    } catch(const std::exception& error) {
        auto setupError = gpioSetupError(name, error.what());
        try {
            release(name);
        } catch(const std::exception& releaseError) {
            throw std::runtime_error(setupError + ". " + releaseError.what());
        }
        throw std::runtime_error(setupError);
    }
}

void ConnectorGpio::setup(const std::string& name, gpio::Direction direction, Bias bias) {
    if(auto error = checkGpioRequest(name, bias)) {
        throw std::runtime_error(*error);
    }
    auto held = lines.find(name);
    if(held != lines.end() && held->second.bias == bias) {
        held->second.line.reset();  // Frees only the line, the pin stays gpio with its pull until a RELEASE
        requestLine(name, held->second, direction);
        return;
    }
    if(held != lines.end()) {
        if(auto error = checkGpioPull(held->second.acquired.label, held->second.acquired.gpioPullCaps, bias)) {
            throw std::runtime_error(*error);
        }
    }
    release(name);
    auto acquired = pins.acquire(name, bias);
    if(const auto* error = std::get_if<std::string>(&acquired)) {
        throw std::runtime_error(*error);
    }
    auto record = lines.emplace(name, ConnectorLine{std::get<AcquiredLine>(acquired), bias, std::nullopt}).first;
    requestLine(name, record->second, direction);
}

const gpio::Line* ConnectorGpio::lineOf(const std::string& name) const {
    auto held = lines.find(name);
    return held == lines.end() || !held->second.line ? nullptr : &*held->second.line;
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
