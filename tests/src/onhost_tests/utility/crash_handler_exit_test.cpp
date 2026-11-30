#include <windows.h>

#include <catch2/catch_all.hpp>

// The child installs the crash handler, then has an access violation in a static destructor of a DLL. That destructor runs
// in ExitProcess, where the reporter thread of the crash handler does not run any more. The crash handler must not wait for
// that thread: the process must end with the exception code.
TEST_CASE("an access violation after ExitProcess ends the process") {
    constexpr DWORD CHILD_TIMEOUT_MS = 60000;
    constexpr DWORD TERMINATE_TIMEOUT_MS = 10000;

    STARTUPINFOA startupInfo{};
    startupInfo.cb = sizeof(startupInfo);
    PROCESS_INFORMATION child{};
    REQUIRE(CreateProcessA(CRASH_HANDLER_EXIT_TEST_CHILD_PATH, nullptr, nullptr, nullptr, TRUE, 0, nullptr, nullptr, &startupInfo, &child) != FALSE);

    const DWORD waitResult = WaitForSingleObject(child.hProcess, CHILD_TIMEOUT_MS);
    if(waitResult != WAIT_OBJECT_0) {
        TerminateProcess(child.hProcess, 1);
        WaitForSingleObject(child.hProcess, TERMINATE_TIMEOUT_MS);
    }
    DWORD exitCode = 0;
    const BOOL haveExitCode = GetExitCodeProcess(child.hProcess, &exitCode);
    CloseHandle(child.hThread);
    CloseHandle(child.hProcess);

    {
        INFO("The child did not exit in " << CHILD_TIMEOUT_MS << " ms: the crash handler waits for its reporter thread");
        REQUIRE(waitResult == WAIT_OBJECT_0);
    }
    REQUIRE(haveExitCode != FALSE);
    REQUIRE(exitCode == static_cast<DWORD>(EXCEPTION_ACCESS_VIOLATION));
}
