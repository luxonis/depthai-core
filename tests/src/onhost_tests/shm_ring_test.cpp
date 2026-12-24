#include <catch2/catch_test_macros.hpp>

#include "../../../device/rvc4/src/pipeline/node/ShmRingWriter.hpp"

TEST_CASE("Retained SHM frames keep their slots until release", "[xlink][shm]") {
    dai::ShmRingWriter writer;
    std::array<uint8_t, 4> payload{1, 2, 3, 4};
    REQUIRE(writer.ensureCapacity(payload.size()));
    REQUIRE((fcntl(writer.pendingFd(), F_GETFL) & O_ACCMODE) == O_RDONLY);
    REQUIRE((fcntl(writer.pendingFd(), F_GET_SEALS) & dai::SHM_RING_SEAL_FUTURE_WRITE) != 0);
    const auto fd = dup(writer.pendingFd());
    auto reader = dai::ShmRingReader::open(fd);
    REQUIRE(reader);
    writer.markMapped();
    REQUIRE(writer.pendingFd() == -1);

    std::array<std::optional<dai::ShmRingFrameDesc>, dai::SHM_RING_SLOTS> descriptors;
    for(auto& desc : descriptors) {
        desc = writer.write(payload);
        REQUIRE(desc);
    }
    REQUIRE_FALSE(writer.write(payload));  // Frames waiting to be received are reserved too.
    const auto& first = descriptors[0];
    std::array<std::unique_ptr<dai::ShmRingSlotView>, dai::SHM_RING_SLOTS> views;
    for(size_t i = 0; i < views.size(); ++i) {
        views[i] = std::make_unique<dai::ShmRingSlotView>(reader, *descriptors[i]);
        REQUIRE(views[i]->isValid());
    }

    REQUIRE_FALSE(writer.write(payload));
    REQUIRE(std::as_const(*views[0]).getData()[0] == 1);
    REQUIRE(views[0]->getData().data() == std::as_const(*views[0]).getData().data());
    views[0]->getData()[0] = 9;
    REQUIRE(std::as_const(*views[0]).getData()[0] == 9);
    const auto pageSize = sysconf(_SC_PAGESIZE);
    uint8_t shared = 0;
    REQUIRE(pread(fd, &shared, 1, (first->slot + 1) * pageSize) == 1);
    REQUIRE(shared == 1);

    views[0].reset();
    payload[0] = 5;
    const auto reused = writer.write(payload);
    REQUIRE(reused);
    REQUIRE(reused->slot == first->slot);
    REQUIRE_FALSE(dai::ShmRingSlotView(reader, *first).isValid());
    const dai::ShmRingSlotView reusedView(reader, *reused);
    REQUIRE(reusedView.isValid());
    REQUIRE(reusedView.getData()[0] == 5);

    REQUIRE_FALSE(writer.ensureCapacity(pageSize + 1));
    REQUIRE(std::as_const(*views[1]).getData()[0] == 1);
}
