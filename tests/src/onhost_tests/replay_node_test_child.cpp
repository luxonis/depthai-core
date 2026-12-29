#include <unistd.h>

#include <cstdlib>
#include <fstream>
#include <string>

#include "utility/ReplayCacheStore.hpp"

int main(int argc, char* argv[]) {
    if(argc != 2 && argc != 4) return EXIT_FAILURE;
    const bool waitForGo = argc == 4;

    dai::replay::CacheSlotRequest request;
    request.key = argv[1];
    if(waitForGo) request.kind = dai::ReplayCacheKind::DECODED;
    request.sourceHash = request.key;
    request.ownsFiles = true;
    request.sizeBytes = 4;
    const auto slot = dai::replay::beginCacheEntry(1, 1, true, request);
    std::ofstream(slot.path / "data") << "test";
    if(!waitForGo) {
        dai::replay::commitCacheEntry(1, 1, true, request);
        ::_exit(EXIT_SUCCESS);
    }

    const int begunFd = std::atoi(argv[2]);
    char byte = 1;
    if(::write(begunFd, &byte, 1) != 1 || ::close(begunFd) != 0 || ::read(std::atoi(argv[3]), &byte, 1) != 1) return EXIT_FAILURE;
    const auto stored = dai::replay::commitCacheEntry(1, 1, true, request);
    std::ifstream in(stored / "data");
    std::string text;
    in >> text;
    dai::replay::releaseReplayNode(1, 1);
    return !slot.hit && text == "test" ? EXIT_SUCCESS : 2;
}
