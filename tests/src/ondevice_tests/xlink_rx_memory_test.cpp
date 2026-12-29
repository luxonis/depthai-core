// RVC2: host messages and the device memory that XLink receives them into.
// XLink receives a message into one buffer: from the DDR area (several hundred MiB) for messages of 64 KiB or more,
// else from the LeonOS heap (about 76 MiB, shared with the thread stacks and the camera control). A message that fits
// in neither is dropped on the device, and the link keeps working.
#include <algorithm>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <depthai/depthai.hpp>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "depthai/pipeline/node/MessageDemux.hpp"

using namespace std::chrono_literals;

namespace {

constexpr std::size_t MiB = 1024 * 1024;

// Whole cache lines: RVC2 over USB can corrupt the last partial cache line of a message (a separate issue)
std::size_t wholeCacheLines(std::size_t size) {
    return (size + 63) / 64 * 64;
}

std::vector<std::uint8_t> pattern(std::size_t size, std::int64_t sequenceNum) {
    std::vector<std::uint8_t> data(size);
    for(std::size_t i = 0; i < size; ++i) {
        data[i] = static_cast<std::uint8_t>(i * 7 + static_cast<std::size_t>(sequenceNum));
    }
    return data;
}

void send(dai::InputQueue& queue, std::vector<std::uint8_t> data, std::int64_t sequenceNum) {
    auto message = std::make_shared<dai::Buffer>();
    message->setData(std::move(data));
    message->setSequenceNum(sequenceNum);
    queue.send(message);
}

// The next message that comes back must be this one, with its data intact
void requireRoundTrip(dai::InputQueue& input, dai::MessageQueue& output, std::size_t size, std::int64_t sequenceNum) {
    send(input, pattern(size, sequenceNum), sequenceNum);
    bool timedOut = false;
    auto received = output.get<dai::Buffer>(30s, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(received != nullptr);
    REQUIRE(received->getSequenceNum() == sequenceNum);
    REQUIRE(received->getData().size() == size);
    const auto expected = pattern(size, sequenceNum);
    const auto data = received->getData();
    REQUIRE(std::equal(data.begin(), data.end(), expected.begin()));
}

}  // namespace

TEST_CASE("RVC2 receives host messages larger than the LeonOS heap and drops the ones that fit in no device memory") {
    std::mutex logMutex;  // Before the device: its log callback uses them until the device is destroyed
    std::vector<std::string> deviceLogs;
    auto device = std::make_shared<dai::Device>();
    if(device->getPlatform() != dai::Platform::RVC2) {
        SKIP("Tests the RVC2 device memory");
    }
    // A link takes no watchdog pings while it carries one message. The largest here is the free LeonOS heap
    // plus about 45 MiB: about 110 MiB over USB and 95 MiB over PoE, where RVC2 receives TCP at about 40 MB/s,
    // so it takes about 2.5 s of the 4 s watchdog timeout.
    const auto usbSpeed = device->getUsbSpeed();
    if(usbSpeed == dai::UsbSpeed::LOW || usbSpeed == dai::UsbSpeed::FULL || usbSpeed == dai::UsbSpeed::HIGH) {
        SKIP("Over USB 2 such a message takes longer than the device watchdog timeout");
    }
    if(device->getDeviceInfo().protocol == X_LINK_TCP_IP && device->getEthernetLinkSpeed() < 1000) {
        SKIP("Below 1 Gbps such a message takes longer than the device watchdog timeout");
    }

    device->setLogLevel(dai::LogLevel::WARN);
    device->addLogCallback([&](dai::LogMessage message) {
        std::lock_guard<std::mutex> lock(logMutex);
        deviceLogs.push_back(message.payload);
    });

    const auto heap = device->getLeonCssHeapUsage();
    const auto idleDdr = device->getDdrMemoryUsage();
    // Larger than the free LeonOS heap, so no heap block can hold it and only the DDR area can receive it
    const std::size_t largerThanHeap = wholeCacheLines(static_cast<std::size_t>(heap.total - heap.used) + MiB);
    // Leave DDR for this message twice (the XLink receive buffer and the XLinkIn pool buffer), and more than
    // the 32 MiB that XLink leaves to the other users of the DDR area
    const std::int64_t ballastSize = idleDdr.total - idleDdr.used - 2 * static_cast<std::int64_t>(largerThanHeap) - 40 * static_cast<std::int64_t>(MiB);
    REQUIRE(ballastSize > 0);

    dai::Pipeline pipeline(device);
    // An unused ImageManip output pool takes the rest of the DDR area at build time
    constexpr int BALLAST_FRAMES = 4;
    auto ballast = pipeline.create<dai::node::ImageManip>();
    ballast->setNumFramesPool(BALLAST_FRAMES);
    ballast->setMaxOutputFrameSize(static_cast<int>(ballastSize / BALLAST_FRAMES));

    // Host -> device Sync -> host: the smallest bridge through the device
    auto sync = pipeline.create<dai::node::Sync>();
    auto demux = pipeline.create<dai::node::MessageDemux>();
    sync->out.link(demux->input);
    auto input = sync->inputs["in"].createInputQueue();
    auto output = demux->outputs["in"].createOutputQueue();
    pipeline.build();
    sync->inputs["in"].getXLinkBridge()->xLinkIn->setMaxDataSize(static_cast<int>(largerThanHeap + MiB));
    pipeline.start();

    // Free DDR: enough for the large message twice and the XLink reserve, and not much more, so the message
    // that fits nowhere below stays short enough for the watchdog
    const auto startedDdr = device->getDdrMemoryUsage();
    const std::int64_t startedFree = startedDdr.total - startedDdr.used;
    REQUIRE(startedFree >= 2 * static_cast<std::int64_t>(largerThanHeap) + 32 * static_cast<std::int64_t>(MiB));
    REQUIRE(startedFree <= 2 * static_cast<std::int64_t>(largerThanHeap) + 48 * static_cast<std::int64_t>(MiB));

    requireRoundTrip(*input, *output, 1024, 1);
    requireRoundTrip(*input, *output, largerThanHeap, 2);

    // Larger than all free DDR and than the LeonOS heap: the device has no memory to receive it
    const auto ddr = device->getDdrMemoryUsage();
    const std::size_t tooLarge = wholeCacheLines(static_cast<std::size_t>(std::max<std::int64_t>(ddr.total - ddr.used, heap.total - heap.used)) + 4 * MiB);
    // 1 MiB more: the host sizes the stream for this message, and the group below must fit in it next to
    // the group's own packet, which the device holds while it reads the group's messages
    send(*input, std::vector<std::uint8_t>(tooLarge + MiB, 0xAB), 3);

    // The link stays in sync: the next messages come back and the dropped one does not
    requireRoundTrip(*input, *output, 1024, 4);
    requireRoundTrip(*input, *output, MiB, 5);

    // A group of which one message is dropped is dropped whole, and the stream stays in step
    auto group = std::make_shared<dai::MessageGroup>();
    auto small = std::make_shared<dai::Buffer>();
    small->setData(pattern(1024, 6));
    auto large = std::make_shared<dai::Buffer>();
    large->setData(std::vector<std::uint8_t>(tooLarge, 0xCD));
    group->add("small", small);
    group->add("large", large);
    group->setSequenceNum(6);
    input->send(group);
    requireRoundTrip(*input, *output, 1024, 7);
    REQUIRE(pipeline.isRunning());

    const auto deadline = std::chrono::steady_clock::now() + 5s;
    bool dropLogged = false;
    while(!dropLogged && std::chrono::steady_clock::now() < deadline) {
        {
            std::lock_guard<std::mutex> lock(logMutex);
            for(const auto& log : deviceLogs) {
                dropLogged = dropLogged || log.find("no memory to receive") != std::string::npos;
            }
        }
        if(!dropLogged) std::this_thread::sleep_for(100ms);
    }
    REQUIRE(dropLogged);
}
