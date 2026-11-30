// Loaded by crash_handler_exit_test_child. Its static destructor runs at DLL_PROCESS_DETACH,
// after ExitProcess terminated all other threads of the process.

namespace {

struct CrashOnDestruction {
    ~CrashOnDestruction() {
        volatile int* invalid = nullptr;
        *invalid = 0;
    }
};

CrashOnDestruction crashOnDestruction;

}  // namespace
