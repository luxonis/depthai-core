#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cerrno>
#include <cstring>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "pipeline/node/Script/ConnectorGpio.hpp"
#include "utilities/AuxConnector.hpp"
#include "utilities/GpioLine.hpp"

using namespace dai::aux;
using dai::gpio::Direction;

namespace {

enum class ReleaseOutcome {
    Works,
    FailsHeld,     // Refused before the driver looks at the pin, as a malformed request is: the file keeps the pin
    FailsDropped,  // The driver dropped the locks, then failed to return the pins to their defaults
};

struct FakePin {
    bool held = false;
    bool gpio = false;
    bool lineOpen = false;
    bool waiting = false;  // The driver's retry flag: a return to the default waits for an open line
    Direction direction = Direction::Input;
    int value = 0;
};

// Stands in for /dev/aux-connector and the connector's gpiochip, with the driver rules that ConnectorGpio depends on. A RELEASE returns the pin together
// with the other pin of the unit of its default function and drops the locks of both. That return waits while one of their lines is requested, and a line
// request fails while its pin is not gpio or a return waits for it.
struct FakeDriver {
    std::vector<Pin> board;
    std::map<uint32_t, FakePin> pins;
    std::map<int, uint32_t> lines;  // The pin of each requested line, by the line's file descriptor
    std::vector<std::string> requests;
    std::vector<std::string> warnings;
    ReleaseOutcome releaseOutcome = ReleaseOutcome::Works;
    bool acquireAgainFails = false;
    bool lineFails = false;
    bool directionFails = false;
};

FakeDriver driver;

const Pin& boardPin(uint32_t index) {
    return *std::find_if(driver.board.begin(), driver.board.end(), [index](const Pin& pin) { return pin.index == index; });
}

std::vector<uint32_t> returnedWith(uint32_t index) {
    const Pin& pin = boardPin(index);
    std::vector<uint32_t> returned{index};
    for(const Pin& other : driver.board) {
        if(other.index != index && pin.defaultUnit != UNIT_NONE && std::count(other.units.begin(), other.units.end(), pin.defaultUnit) > 0) {
            returned.push_back(other.index);
        }
    }
    return returned;
}

void returnToDefaults(const std::vector<uint32_t>& returned) {
    for(uint32_t index : returned) {
        driver.pins.at(index).gpio = false;
        driver.pins.at(index).waiting = false;
    }
}

void freeLine(int fd) {
    auto line = driver.lines.find(fd);
    if(line == driver.lines.end()) {
        return;
    }
    const uint32_t index = line->second;
    driver.lines.erase(line);
    driver.requests.push_back("FREE " + boardPin(index).label);
    driver.pins.at(index).lineOpen = false;
    std::vector<uint32_t> waiting;
    for(const auto& [other, pin] : driver.pins) {
        if(pin.waiting) {
            if(pin.lineOpen) {
                return;
            }
            waiting.push_back(other);
        }
    }
    returnToDefaults(waiting);
}

FakePin& lineState(int fd) {
    return driver.pins.at(driver.lines.at(fd));
}

std::string directionText(Direction direction) {
    return direction == Direction::Output ? "out" : "in";
}

Pin gpioPin(uint32_t index, const std::string& label, std::vector<uint32_t> functions, uint32_t line, uint32_t gpioPullCaps, uint32_t defaultUnit = UNIT_NONE) {
    std::vector<uint32_t> units;
    for(uint32_t function : functions) {
        if(function == FUNC_UART_RX || function == FUNC_UART_TX) {
            units.push_back(UNIT_UART);
        } else if(function == FUNC_I2C_SDA || function == FUNC_I2C_SCL) {
            units.push_back(UNIT_I2C);
        }
    }
    return Pin{
        index, label, FIXED_NONE, std::move(functions), gpioPullCaps, GpioLineRef{"aux-connector", line}, {NoOwner{}, false}, std::move(units), defaultUnit};
}

// The gpio pins of the OAK4-S R9, kalama-sl3443.dtsi, where pins 1 and 6 default to uart-rx and uart-tx
const std::vector<Pin> oak4S = {
    gpioPin(0, "1", {FUNC_UART_RX, FUNC_I2C_SDA, FUNC_GPIO}, 0, PULL_CAP_UP, UNIT_UART),
    gpioPin(5, "6", {FUNC_UART_TX, FUNC_I2C_SCL, FUNC_GPIO}, 1, PULL_CAP_UP, UNIT_UART),
    gpioPin(6, "7", {FUNC_DETECT, FUNC_GPIO}, 2, PULL_CAP_UP),
};

// The gpio pins of the OAK4-LITE R1, kalama-pa9496_r1.dtsi. Pins 1 and 6 default to gpio, and to the uart pair in the user and debug UART modes of
// OS 1.50.0, where the driver's module parameter uart is set
std::vector<Pin> oak4Lite(uint32_t pairDefaultUnit) {
    return {
        gpioPin(0, "1", {FUNC_GPIO, FUNC_UART_RX}, 0, PULL_CAP_OFF, pairDefaultUnit),
        gpioPin(1, "2", {FUNC_FSYNC, FUNC_GPIO}, 1, PULL_CAP_OFF),
        gpioPin(5, "6", {FUNC_GPIO, FUNC_STROBE, FUNC_UART_TX}, 2, PULL_CAP_OFF, pairDefaultUnit),
        gpioPin(6, "7", {FUNC_DETECT, FUNC_GPIO}, 3, PULL_CAP_UP),
    };
}

// Pin L of the M16, kalama-ng9495.dtsi, whose owner chooses the pull-up
const std::vector<Pin> m16 = {
    gpioPin(10, "L", {FUNC_UART_RX, FUNC_GPIO}, 2, PULL_CAP_OFF | PULL_CAP_UP),
};

void useBoard(std::vector<Pin> board) {
    driver = FakeDriver{};
    driver.board = std::move(board);
    for(const Pin& pin : driver.board) {
        driver.pins[pin.index];
    }
}

ConnectorGpio script() {
    return ConnectorGpio([](const std::string& warning) { driver.warnings.push_back(warning); });
}

bool held(const std::string& label) {
    auto pin = std::find_if(driver.board.begin(), driver.board.end(), [&label](const Pin& candidate) { return candidate.label == label; });
    return driver.pins.at(pin->index).held;
}

std::vector<std::string> takeRequests() {
    return std::exchange(driver.requests, {});
}

// The return values of GPIO.setup and GPIO.release in a Script, or the text they raise
std::string setup(ConnectorGpio& gpio, const std::string& name, Direction direction, Bias bias = Bias::Disabled) {
    try {
        gpio.setup(name, direction, bias);
        return "0";
    } catch(const std::exception& error) {
        return error.what();
    }
}

std::string release(ConnectorGpio& gpio, const std::string& name) {
    try {
        return gpio.release(name) ? "0" : "1";
    } catch(const std::exception& error) {
        return error.what();
    }
}

std::string message(int error) {
    return std::error_code(error, std::generic_category()).message();
}

using Requests = std::vector<std::string>;

}  // namespace

namespace dai {
namespace aux {

std::string readComm(pid_t) {
    return "";
}

std::optional<std::filesystem::path> findChip(const std::string&) {
    return std::nullopt;
}

std::string lineConsumer(const std::filesystem::path&, uint32_t) {
    return "";
}

std::variant<AcquiredLine, std::string> GpioPins::acquire(const std::string& name, Bias bias) {
    Connector connector{driver.board, DETECT_1};
    for(Pin& pin : connector.pins) {
        const FakePin& state = driver.pins.at(pin.index);
        pin.state = PinState{state.held ? Owner{ProcessOwner{getpid()}} : Owner{NoOwner{}}, state.lineOpen};
    }
    auto plan = planGpio(name, bias, connector);
    if(const auto* error = std::get_if<std::string>(&plan)) {
        return *error;
    }
    const auto& planned = std::get<GpioPlan>(plan);
    const Pin& pin = boardPin(planned.pin);
    driver.requests.push_back("ACQUIRE " + pin.label + " pull " + std::to_string(planned.pull));
    FakePin& state = driver.pins.at(planned.pin);
    state.held = true;
    state.gpio = true;
    state.waiting = false;
    return AcquiredLine{planned.pin, pin.label, "/dev/gpiochip-aux", planned.line.offset, pin.gpioPullCaps, planned.partner};
}

std::optional<std::string> GpioPins::acquireAgain(const std::string& name, const AcquiredLine& line, Bias bias) {
    driver.requests.push_back("ACQUIRE " + line.label + " pull " + std::to_string(gpioPull(line.gpioPullCaps, bias)));
    FakePin& state = driver.pins.at(line.pin);
    if(state.lineOpen) {
        return gpioSetupError(name, "pin " + line.label + ": " + message(EBUSY));
    }
    if(std::exchange(driver.acquireAgainFails, false)) {
        return gpioSetupError(name, "pin " + line.label + ": " + message(EIO));
    }
    state.held = true;
    state.gpio = true;
    state.waiting = false;
    return std::nullopt;
}

std::error_code GpioPins::release(uint32_t pin) {
    driver.requests.push_back("RELEASE " + boardPin(pin).label);
    if(driver.releaseOutcome == ReleaseOutcome::FailsHeld) {
        return std::error_code(EINVAL, std::generic_category());
    }
    if(!driver.pins.at(pin).held) {
        return {};
    }
    auto returned = returnedWith(pin);
    bool wait = false;
    for(uint32_t index : returned) {
        driver.pins.at(index).held = false;
        wait = wait || driver.pins.at(index).lineOpen;
    }
    if(wait) {
        for(uint32_t index : returned) {
            driver.pins.at(index).waiting = true;
        }
    } else {
        returnToDefaults(returned);
    }
    return driver.releaseOutcome == ReleaseOutcome::FailsDropped ? std::error_code(EIO, std::generic_category()) : std::error_code();
}

bool GpioPins::holds(uint32_t pin) const {
    return driver.pins.at(pin).held;
}

}  // namespace aux

namespace gpio {

Line::Line(const std::string&, unsigned int offset, const std::string& lineName, Direction direction, Bias, const std::string&) {
    auto pin = std::find_if(driver.board.begin(), driver.board.end(), [offset](const Pin& candidate) { return candidate.gpio->offset == offset; });
    driver.requests.push_back("REQUEST " + pin->label + " " + directionText(direction));
    FakePin& state = driver.pins.at(pin->index);
    if(std::exchange(driver.lineFails, false) || !state.gpio || state.waiting || state.lineOpen) {
        throw std::runtime_error("Failed to request GPIO line " + lineName + ": " + message(EBUSY));
    }
    line.fd = open("/dev/null", O_RDONLY | O_CLOEXEC);
    driver.lines[line.fd] = pin->index;
    state.lineOpen = true;
    state.direction = direction;
    state.value = 0;
}

Line::~Line() {
    freeLine(line.fd);
}

Line::Line(Line&& other) noexcept : line(std::move(other.line)) {}

Line& Line::operator=(Line&& other) noexcept {
    if(this != &other) {
        freeLine(line.fd);
        line = std::move(other.line);
    }
    return *this;
}

int Line::getValue() const {
    const FakePin& state = lineState(line.fd);
    return state.direction == Direction::Output ? state.value : 1;
}

void Line::setValue(int value) const {
    FakePin& state = lineState(line.fd);
    if(state.direction != Direction::Output) {
        throw std::runtime_error("Failed to write GPIO line value: " + message(EPERM));
    }
    state.value = value ? 1 : 0;
}

void Line::setDirection(Direction direction) const {
    driver.requests.push_back("SET_CONFIG " + boardPin(driver.lines.at(line.fd)).label + " " + directionText(direction));
    if(std::exchange(driver.directionFails, false)) {
        throw std::runtime_error("Failed to change the GPIO line direction: " + message(EINVAL));
    }
    FakePin& state = lineState(line.fd);
    state.direction = direction;
    state.value = 0;
}

}  // namespace gpio
}  // namespace dai

TEST_CASE("A name that is refused or not set up sends nothing to the driver", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    CHECK(setup(gpio, "1", Direction::Input) == "Cannot set up \"1\": a connector pin is named \"aux-<label>\", such as \"aux-1\"");
    CHECK(setup(gpio, "aux-1", Direction::Input, Bias::PullDown) == "Cannot set up \"aux-1\": connector pins have no pull-down");
    CHECK(release(gpio, "aux-1") == "1");
    CHECK(gpio.read("aux-1") == -1);
    CHECK_FALSE(gpio.write("aux-1", 1));
    CHECK(takeRequests().empty());
}

TEST_CASE("A setup refused for its pull keeps the earlier setup of the name", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Input) == "0");
    CHECK(setup(gpio, "aux-1", Direction::Input, Bias::PullUp) == "Cannot set up \"aux-1\": pin 1 has no pull-up as gpio");
    CHECK(setup(gpio, "aux-1", Direction::Input, Bias::PullDown) == "Cannot set up \"aux-1\": connector pins have no pull-down");
    CHECK(gpio.read("aux-1") == 1);
    CHECK(held("1"));
    CHECK(takeRequests() == Requests{"ACQUIRE 1 pull 1", "REQUEST 1 in"});
}

TEST_CASE("A direction change sets the direction of the open line", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Input) == "0");
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    CHECK(gpio.write("aux-1", 1));
    CHECK(gpio.read("aux-1") == 1);
    CHECK(setup(gpio, "aux-1", Direction::Input) == "0");
    CHECK_THROWS_WITH(gpio.write("aux-1", 1), "Failed to write GPIO line value: " + message(EPERM));
    CHECK(held("1"));
    CHECK(takeRequests() == Requests{"ACQUIRE 1 pull 1", "REQUEST 1 in", "SET_CONFIG 1 out", "SET_CONFIG 1 in"});
}

TEST_CASE("A refused direction change keeps the line and the pin", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Input) == "0");
    driver.directionFails = true;
    CHECK(setup(gpio, "aux-1", Direction::Output) == "Cannot set up \"aux-1\": Failed to change the GPIO line direction: " + message(EINVAL));
    CHECK(gpio.read("aux-1") == 1);
    CHECK(held("1"));
    CHECK(takeRequests() == Requests{"ACQUIRE 1 pull 1", "REQUEST 1 in", "SET_CONFIG 1 out"});
}

TEST_CASE("A pull change closes the line and sends ACQUIRE again without a RELEASE", "[rvc4][script_gpio]") {
    useBoard(m16);
    auto gpio = script();
    CHECK(setup(gpio, "aux-L", Direction::Input) == "0");
    CHECK(setup(gpio, "aux-L", Direction::Input, Bias::PullUp) == "0");
    CHECK(gpio.read("aux-L") == 1);
    CHECK(held("L"));
    CHECK(takeRequests() == Requests{"ACQUIRE L pull 1", "REQUEST L in", "FREE L", "ACQUIRE L pull 2", "REQUEST L in"});
}

TEST_CASE("A pull change whose ACQUIRE fails requests no line and rolls back with a RELEASE", "[rvc4][script_gpio]") {
    useBoard(m16);
    auto gpio = script();
    CHECK(setup(gpio, "aux-L", Direction::Input) == "0");
    driver.acquireAgainFails = true;
    const std::string acquireError = "Cannot set up \"aux-L\": pin L: " + message(EIO);

    SECTION("The RELEASE of the rollback works") {
        CHECK(setup(gpio, "aux-L", Direction::Input, Bias::PullUp) == acquireError);
        CHECK_FALSE(held("L"));
        CHECK(release(gpio, "aux-L") == "1");
        CHECK(takeRequests() == Requests{"ACQUIRE L pull 1", "REQUEST L in", "FREE L", "ACQUIRE L pull 2", "RELEASE L"});
    }
    SECTION("The RELEASE of the rollback fails while the file holds the pin, and a later release sends it again") {
        driver.releaseOutcome = ReleaseOutcome::FailsHeld;
        CHECK(setup(gpio, "aux-L", Direction::Input, Bias::PullUp) == acquireError + ". Cannot release \"aux-L\": " + message(EINVAL));
        CHECK(gpio.read("aux-L") == -1);
        CHECK(held("L"));
        driver.releaseOutcome = ReleaseOutcome::Works;
        CHECK(release(gpio, "aux-L") == "0");
        CHECK_FALSE(held("L"));
        CHECK(release(gpio, "aux-L") == "1");
        CHECK(takeRequests() == Requests{"ACQUIRE L pull 1", "REQUEST L in", "FREE L", "ACQUIRE L pull 2", "RELEASE L", "RELEASE L"});
    }
}

TEST_CASE("A failed line request releases the pin", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    driver.lineFails = true;
    CHECK(setup(gpio, "aux-1", Direction::Input) == "Cannot set up \"aux-1\": Failed to request GPIO line aux-1: " + message(EBUSY));
    CHECK_FALSE(held("1"));
    CHECK(release(gpio, "aux-1") == "1");
    CHECK(takeRequests() == Requests{"ACQUIRE 1 pull 1", "REQUEST 1 in", "RELEASE 1"});
}

TEST_CASE("A rollback whose RELEASE fails keeps the record of the pin", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    driver.lineFails = true;
    driver.releaseOutcome = ReleaseOutcome::FailsHeld;
    CHECK(setup(gpio, "aux-1", Direction::Input)
          == "Cannot set up \"aux-1\": Failed to request GPIO line aux-1: " + message(EBUSY) + ". Cannot release \"aux-1\": " + message(EINVAL));
    CHECK(gpio.read("aux-1") == -1);
    CHECK(held("1"));
    driver.releaseOutcome = ReleaseOutcome::Works;
    CHECK(release(gpio, "aux-1") == "0");
    CHECK_FALSE(held("1"));
    CHECK(release(gpio, "aux-1") == "1");
    CHECK(takeRequests() == Requests{"ACQUIRE 1 pull 1", "REQUEST 1 in", "RELEASE 1", "RELEASE 1"});
}

TEST_CASE("A failed RELEASE keeps the record, and a later release or setup goes on from it", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    driver.releaseOutcome = ReleaseOutcome::FailsHeld;
    CHECK(release(gpio, "aux-1") == "Cannot release \"aux-1\": " + message(EINVAL));
    CHECK(gpio.read("aux-1") == -1);
    CHECK_FALSE(gpio.write("aux-1", 1));
    CHECK(held("1"));
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    CHECK(gpio.write("aux-1", 1));
    CHECK(gpio.read("aux-1") == 1);
    driver.releaseOutcome = ReleaseOutcome::Works;
    CHECK(release(gpio, "aux-1") == "0");
    CHECK_FALSE(held("1"));
    CHECK(release(gpio, "aux-1") == "1");
    CHECK(takeRequests() == Requests{"ACQUIRE 1 pull 1", "REQUEST 1 out", "FREE 1", "RELEASE 1", "ACQUIRE 1 pull 1", "REQUEST 1 out", "FREE 1", "RELEASE 1"});
}

TEST_CASE("A RELEASE that fails after the driver dropped the lock warns and forgets the name", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_NONE));
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Input) == "0");
    driver.releaseOutcome = ReleaseOutcome::FailsDropped;
    CHECK(release(gpio, "aux-1") == "0");
    CHECK(driver.warnings == Requests{"pin 1 did not return to its default yet (" + message(EIO) + "), the aux connector driver retries it"});
    CHECK(release(gpio, "aux-1") == "1");
}

TEST_CASE("A pin released while the other pin of its unit is set up stays held, and the other pin keeps working", "[rvc4][script_gpio]") {
    useBoard(oak4S);
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    CHECK(setup(gpio, "aux-6", Direction::Output) == "0");
    takeRequests();

    CHECK(release(gpio, "aux-1") == "0");
    CHECK(takeRequests() == Requests{"FREE 1"});
    CHECK(held("1"));
    CHECK(held("6"));
    CHECK(gpio.read("aux-1") == -1);
    CHECK_FALSE(gpio.write("aux-1", 1));

    CHECK(setup(gpio, "aux-6", Direction::Input) == "0");
    CHECK(gpio.read("aux-6") == 1);
    CHECK(setup(gpio, "aux-6", Direction::Input, Bias::PullUp) == "0");
    CHECK(held("6"));
    CHECK(takeRequests() == Requests{"SET_CONFIG 6 in", "FREE 6", "ACQUIRE 6 pull 2", "REQUEST 6 in"});
}

TEST_CASE("A second release of a pin that waits for its partner returns 1 and sends nothing", "[rvc4][script_gpio]") {
    useBoard(oak4S);
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    CHECK(setup(gpio, "aux-6", Direction::Output) == "0");
    CHECK(release(gpio, "aux-1") == "0");
    takeRequests();

    CHECK(release(gpio, "aux-1") == "1");
    CHECK(takeRequests().empty());
    CHECK(held("1"));
    CHECK(gpio.write("aux-6", 1));
}

TEST_CASE("Releasing the second pin of a unit sends one RELEASE and forgets both names", "[rvc4][script_gpio]") {
    useBoard(oak4S);
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    CHECK(setup(gpio, "aux-6", Direction::Output) == "0");
    CHECK(release(gpio, "aux-1") == "0");
    takeRequests();

    CHECK(release(gpio, "aux-6") == "0");
    CHECK(takeRequests() == Requests{"FREE 6", "RELEASE 6"});
    CHECK_FALSE(held("1"));
    CHECK_FALSE(held("6"));
    CHECK(release(gpio, "aux-1") == "1");
    CHECK(release(gpio, "aux-6") == "1");
    CHECK(takeRequests().empty());
}

TEST_CASE("A setup of a released pin that waits for its partner sends ACQUIRE again and no RELEASE", "[rvc4][script_gpio]") {
    useBoard(oak4S);
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    CHECK(setup(gpio, "aux-6", Direction::Output) == "0");
    CHECK(release(gpio, "aux-1") == "0");
    takeRequests();

    CHECK(setup(gpio, "aux-1", Direction::Input) == "0");
    CHECK(gpio.read("aux-1") == 1);
    CHECK(takeRequests() == Requests{"ACQUIRE 1 pull 0", "REQUEST 1 in"});
    CHECK(held("1"));
    CHECK(held("6"));
}

TEST_CASE("A failed line request of a pin whose partner is set up keeps the pin until the partner's release", "[rvc4][script_gpio]") {
    useBoard(oak4S);
    auto gpio = script();
    CHECK(setup(gpio, "aux-6", Direction::Output) == "0");
    driver.lineFails = true;
    CHECK(setup(gpio, "aux-1", Direction::Input) == "Cannot set up \"aux-1\": Failed to request GPIO line aux-1: " + message(EBUSY));
    CHECK(gpio.read("aux-1") == -1);
    CHECK(held("1"));
    CHECK(release(gpio, "aux-6") == "0");
    CHECK_FALSE(held("1"));
    CHECK_FALSE(held("6"));
    CHECK(takeRequests() == Requests{"ACQUIRE 6 pull 0", "REQUEST 6 out", "ACQUIRE 1 pull 0", "REQUEST 1 in", "FREE 6", "RELEASE 6"});
}

TEST_CASE("A pin without a partner is released at once", "[rvc4][script_gpio]") {
    SECTION("DET of the OAK4-S, while pin 1 is set up") {
        useBoard(oak4S);
        auto gpio = script();
        CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
        CHECK(setup(gpio, "aux-7", Direction::Input) == "0");
        takeRequests();
        CHECK(release(gpio, "aux-7") == "0");
        CHECK(takeRequests() == Requests{"FREE 7", "RELEASE 7"});
        CHECK_FALSE(held("7"));
        CHECK(held("1"));
    }
    SECTION("Pin 1 of the OAK4-LITE, where pins 1 and 6 default to gpio") {
        useBoard(oak4Lite(UNIT_NONE));
        auto gpio = script();
        CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
        CHECK(setup(gpio, "aux-6", Direction::Output) == "0");
        takeRequests();
        CHECK(release(gpio, "aux-1") == "0");
        CHECK(takeRequests() == Requests{"FREE 1", "RELEASE 1"});
        CHECK_FALSE(held("1"));
        CHECK(held("6"));
        CHECK(gpio.write("aux-6", 1));
    }
}

TEST_CASE("The UART defaults of OS 1.50.0 make pins 1 and 6 of the OAK4-LITE a pair", "[rvc4][script_gpio]") {
    useBoard(oak4Lite(UNIT_UART));
    auto gpio = script();
    CHECK(setup(gpio, "aux-1", Direction::Output) == "0");
    CHECK(setup(gpio, "aux-6", Direction::Output) == "0");
    takeRequests();
    CHECK(release(gpio, "aux-1") == "0");
    CHECK(takeRequests() == Requests{"FREE 1"});
    CHECK(held("1"));
    CHECK(release(gpio, "aux-6") == "0");
    CHECK(takeRequests() == Requests{"FREE 6", "RELEASE 6"});
    CHECK_FALSE(held("1"));
    CHECK_FALSE(held("6"));
}
