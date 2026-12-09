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
        held.line.emplace(held.acquired.chip.string(), held.acquired.offset, name, direction, gpio::Bias::AsIs, "depthai-device");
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
        held = lines.emplace(name, ConnectorLine{std::get<AcquiredLine>(acquired), bias, std::nullopt}).first;
        requestLine(name, held->second, direction);
        return;
    }

    ConnectorLine& record = held->second;
    if(auto error = checkGpioPull(record.acquired.label, record.acquired.gpioPullCaps, bias)) {
        throw std::runtime_error(*error);
    }
    if(record.line && record.bias == bias) {
        try {
            record.line->setDirection(direction);
        } catch(const std::exception& error) {
            throw std::runtime_error(gpioSetupError(name, error.what()));
        }
        return;
    }
    record.line.reset();  // The driver refuses a new pull while the line is requested
    if(auto error = pins.acquireAgain(name, record.acquired, bias)) {
        failSetup(name, *error);
    }
    record.bias = bias;
    requestLine(name, record, direction);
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
