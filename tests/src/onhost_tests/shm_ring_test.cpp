#include <catch2/catch_test_macros.hpp>

#include "depthai/utility/ShmRing.hpp"

TEST_CASE("Retained SHM frames keep their slots until release", "[xlink][shm]") {
    dai::ShmRingWriter writer;
    std::array<uint8_t, 4> payload{1, 2, 3, 4};
    REQUIRE(writer.ensureCapacity(payload.size()));
    const auto first = writer.write(payload);
    REQUIRE(first);
    REQUIRE((fcntl(writer.pendingFd(), F_GETFL) & O_ACCMODE) == O_RDONLY);
    REQUIRE((fcntl(writer.pendingFd(), F_GET_SEALS) & F_SEAL_FUTURE_WRITE) != 0);
    auto reader = dai::ShmRingReader::open(dup(writer.pendingFd()), first->generation);
    REQUIRE(reader);
    writer.markFdSent();
    REQUIRE(writer.pendingFd() == -1);

    std::array<std::unique_ptr<dai::ShmRingSlotView>, dai::SHM_RING_SLOTS> views;
    views[0] = std::make_unique<dai::ShmRingSlotView>(reader, *first);
    for(size_t i = 1; i < views.size(); ++i) {
        const auto desc = writer.write(payload);
        REQUIRE(desc);
        views[i] = std::make_unique<dai::ShmRingSlotView>(reader, *desc);
    }
    for(const auto& view : views) REQUIRE(view->isValid());

    REQUIRE_FALSE(writer.write(payload));
    REQUIRE(std::as_const(*views[0]).getData()[0] == 1);
    views[0]->getData()[0] = 9;
    REQUIRE(std::as_const(*views[0]).getData()[0] == 9);
    REQUIRE(reader->data(first->slot)[0] == 1);

    views[0].reset();
    payload[0] = 5;
    const auto reused = writer.write(payload);
    REQUIRE(reused);
    REQUIRE(reused->slot == first->slot);
    REQUIRE_FALSE(dai::ShmRingSlotView(reader, *first).isValid());

    REQUIRE(writer.ensureCapacity(payload.size() + 1));
    REQUIRE(writer.pendingFd() >= 0);
    REQUIRE(std::as_const(*views[1]).getData()[0] == 1);
}
