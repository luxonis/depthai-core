#include "utilities/GpioLine.hpp"

#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace dai {
namespace gpio {
namespace {

std::runtime_error systemError(const std::string& message) {
    return std::runtime_error(message + ": " + std::strerror(errno));
}

__u64 directionFlag(Direction direction) {
    return direction == Direction::Output ? GPIO_V2_LINE_FLAG_OUTPUT : GPIO_V2_LINE_FLAG_INPUT;
}

}  // namespace

Line::Line(const std::string& chipPath, unsigned int offset, const std::string& lineName, Direction direction, Bias bias, const std::string& consumer) {
    FileDescriptor chip(open(chipPath.c_str(), O_RDONLY | O_CLOEXEC));
    if(chip.fd < 0) {
        throw systemError("Failed to open GPIO chip " + chipPath);
    }

    gpio_v2_line_request request{};
    request.offsets[0] = offset;
    request.num_lines = 1;
    std::snprintf(request.consumer, sizeof(request.consumer), "%s", consumer.c_str());
    request.config.flags = directionFlag(direction);

    switch(bias) {
        case Bias::Disabled:
            request.config.flags |= GPIO_V2_LINE_FLAG_BIAS_DISABLED;
            break;
        case Bias::PullDown:
            request.config.flags |= GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
            break;
        case Bias::PullUp:
            request.config.flags |= GPIO_V2_LINE_FLAG_BIAS_PULL_UP;
            break;
        case Bias::AsIs:
            break;
    }

    if(ioctl(chip.fd, GPIO_V2_GET_LINE_IOCTL, &request) < 0) {
        throw systemError("Failed to request GPIO line " + lineName);
    }
    line.fd = request.fd;
}

Line::~Line() = default;

Line::Line(Line&& other) noexcept = default;

Line& Line::operator=(Line&& other) noexcept = default;

int Line::getValue() const {
    gpio_v2_line_values values{};
    values.mask = 1;

    if(ioctl(line.fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &values) < 0) {
        throw systemError("Failed to read GPIO line value");
    }

    return (values.bits & 1) ? 1 : 0;
}

void Line::setDirection(Direction direction) const {
    gpio_v2_line_config config{};
    config.flags = directionFlag(direction);

    if(ioctl(line.fd, GPIO_V2_LINE_SET_CONFIG_IOCTL, &config) < 0) {
        throw systemError("Failed to change the GPIO line direction");
    }
}

void Line::setValue(int value) const {
    gpio_v2_line_values values{};
    values.mask = 1;
    values.bits = value ? 1 : 0;

    if(ioctl(line.fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &values) < 0) {
        throw systemError("Failed to write GPIO line value");
    }
}

}  // namespace gpio
}  // namespace dai
