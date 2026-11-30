#include <windows.h>

#include <cstdlib>
#include <exception>

#include "depthai/device/DeviceBase.hpp"
#include "depthai/device/DeviceBootloader.hpp"
#include "depthai/utility/Initialization.hpp"

int main() {
    // No error dialog and no error report for the crash that this process makes on purpose
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);

    try {
        dai::initialize("", true);
        // Wait for the firmware loader threads. In a DLL build ExitProcess terminates them: if one holds the heap lock then,
        // Windows skips the DLL_PROCESS_DETACH calls and the crash below does not occur.
        dai::DeviceBase::getEmbeddedDeviceBinary(false);
        dai::DeviceBootloader::getEmbeddedBootloaderBinary();
    } catch(const std::exception&) {
        // The crash handler is installed before the steps that can fail (no USB access, no embedded firmware)
    }

    if(LoadLibraryA(CRASH_HANDLER_EXIT_TEST_LIBRARY_PATH) == nullptr) {
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
