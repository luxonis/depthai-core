#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <future>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "depthai/depthai.hpp"
#include "subprocess.hpp"

#ifdef __linux__
    #include <sys/prctl.h>
#endif

#ifndef DEVICE_SEARCH_TIMEOUT_SECONDS
    #define DEVICE_SEARCH_TIMEOUT_SECONDS 30
#endif

#ifdef _WIN32
static std::wstring toWide(const std::string& text) {
    if(text.empty()) return {};
    const int size = MultiByteToWideChar(CP_ACP, 0, text.data(), static_cast<int>(text.size()), nullptr, 0);
    std::wstring wide(size, L'\0');
    MultiByteToWideChar(CP_ACP, 0, text.data(), static_cast<int>(text.size()), wide.data(), size);
    return wide;
}

static HANDLE inheritableStdHandle(DWORD id) {
    HANDLE handle = GetStdHandle(id);
    if(handle != nullptr && handle != INVALID_HANDLE_VALUE) SetHandleInformation(handle, HANDLE_FLAG_INHERIT, HANDLE_FLAG_INHERIT);
    return handle;
}

class ChildProcess {
   public:
    explicit ChildProcess(const std::vector<std::string>& args) {
        std::wstring commandLine;
        for(const auto& arg : args) {
            subprocess::util::quote_argument(toWide(arg), commandLine, false);
            commandLine += L' ';
        }
        STARTUPINFOW startupInfo{};
        startupInfo.cb = sizeof(startupInfo);
        startupInfo.dwFlags = STARTF_USESTDHANDLES;
        startupInfo.hStdInput = inheritableStdHandle(STD_INPUT_HANDLE);
        startupInfo.hStdOutput = inheritableStdHandle(STD_OUTPUT_HANDLE);
        startupInfo.hStdError = inheritableStdHandle(STD_ERROR_HANDLE);
        PROCESS_INFORMATION processInfo{};
        if(!CreateProcessW(nullptr, commandLine.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr, &startupInfo, &processInfo)) {
            throw std::runtime_error("CreateProcessW failed with error " + std::to_string(GetLastError()));
        }
        CloseHandle(processInfo.hThread);
        process = processInfo.hProcess;
    }

    ChildProcess(const ChildProcess&) = delete;
    ChildProcess& operator=(const ChildProcess&) = delete;

    ~ChildProcess() {
        CloseHandle(process);
    }

    int poll() {
        if(WaitForSingleObject(process, 0) != WAIT_OBJECT_0) return -1;
        DWORD exitCode = 0;
        if(!GetExitCodeProcess(process, &exitCode)) {
            throw std::runtime_error("GetExitCodeProcess failed with error " + std::to_string(GetLastError()));
        }
        returnCode = exitCode == 0xFFFFFFFFu ? 255 : static_cast<int>(exitCode);
        return returnCode;
    }

    void kill(int exitCode = 9) {
        TerminateProcess(process, static_cast<UINT>(exitCode));
    }

    int retcode() const {
        return returnCode;
    }

   private:
    HANDLE process = nullptr;
    int returnCode = -1;
};
#else
using ChildProcess = subprocess::Popen;

static std::vector<pid_t> getRunningDescendants(pid_t root) {
    std::multimap<pid_t, pid_t> children;
    if(FILE* ps = popen("ps -A -o ppid= -o pid= -o stat=", "r")) {
        int parent = 0;
        int pid = 0;
        char state[16] = {};
        while(fscanf(ps, "%d %d %15s", &parent, &pid, state) == 3) {
            if(state[0] != 'Z') children.emplace(parent, pid);
        }
        pclose(ps);
    }
    std::vector<pid_t> processes{root};
    for(size_t i = 0; i < processes.size(); ++i) {
        const auto [first, last] = children.equal_range(processes[i]);
        for(auto child = first; child != last; ++child) processes.push_back(child->second);
    }
    processes.erase(processes.begin());
    return processes;
}
#endif

#ifndef CRASH_DUMP_SWEEP_TIMEOUT_SECONDS
    #define CRASH_DUMP_SWEEP_TIMEOUT_SECONDS 20
#endif

// Exit code when the example did not stop after SIGINT and had to be killed (ExecuteTestTimeout.cmake fails on it)
constexpr int FORCEFULLY_KILLED_RETCODE = 133;

static void postFailureCrashDumpSweep(const std::string& targetDeviceId, XLinkProtocol_t protocol, std::atomic<bool>& crashDumpFound) {
    try {
        bool found = false;
        dai::DeviceInfo deviceInfo;
        dai::DeviceInfo sweepTarget;
        sweepTarget.deviceId = targetDeviceId;
        sweepTarget.protocol = protocol;
        auto startSweep = std::chrono::steady_clock::now();
        while(!found && std::chrono::steady_clock::now() - startSweep < std::chrono::seconds(15)) {
            if(!targetDeviceId.empty()) {
                deviceDesc_t desc = {};
                found = dai::XLinkConnection::findFirstSuitableDevice(sweepTarget, desc) == X_LINK_SUCCESS;
                if(found) {
                    deviceInfo = dai::DeviceInfo(desc);
                }
            } else {
                break;
            }
            if(!found) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            }
        }
        if(found) {
            dai::Device::Config config;
            config.logLevel = dai::LogLevel::CRITICAL;
            config.outputLogLevel = dai::LogLevel::CRITICAL;
            dai::Device crashDumpSweep(config, deviceInfo);
            crashDumpFound = crashDumpSweep.hasCrashDump();
            if(crashDumpFound) {
                std::cout << "Post-failure crash dump sweep found pending crash dump." << std::endl;
            } else {
                std::cout << "Post-failure crash dump sweep found no pending crash dump." << std::endl;
            }
        } else if(targetDeviceId.empty()) {
            std::cout << "Post-failure crash dump sweep skipped (no target device id)." << std::endl;
        } else {
            std::cout << "Post-failure crash dump sweep skipped (device not found)." << std::endl;
        }
    } catch(const std::exception& ex) {
        std::cout << "[wrapper] Post-failure crash dump sweep failed: " << ex.what() << std::endl;
    }
}

int main(int argc, char* argv[]) {
    if(argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <timeout> <script> [args...]" << std::endl;
        return 1;
    }

    // Parse timeout from first argument
    int timeout = 30;  // Default fallback
    try {
        timeout = std::stoi(argv[1]);
        if(timeout <= 0) {
            std::cout << "Timeout must be a positive integer, using default (30s)" << std::endl;
            timeout = 30;
        }
    } catch(const std::exception& e) {
        std::cerr << "Failed to parse timeout, using default (30s): " << e.what() << std::endl;
    }

    // Create args vector starting from the script (second argument)
    std::vector<std::string> args;
    for(int i = 2; i < argc; ++i) {
        args.emplace_back(argv[i]);
    }

    try {
        auto devicesBefore = 0;
        std::string targetDeviceId;

        constexpr auto DEVICE_SEARCH_TIMEOUT = std::chrono::seconds(DEVICE_SEARCH_TIMEOUT_SECONDS);
        auto searchStart = std::chrono::steady_clock::now();
        while(devicesBefore < 1) {
            if(std::chrono::steady_clock::now() - searchStart > DEVICE_SEARCH_TIMEOUT) {
                std::cerr << "=== No device found after " << DEVICE_SEARCH_TIMEOUT.count() << " seconds, skipping test ===" << std::endl;
                return 125;  // skip code
            }
            devicesBefore = dai::Device::getAllAvailableDevices().size();
            std::cout << "Devices now: " << devicesBefore << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(5));
        }

        // Mirror child auto-selection logic, then pin child to that same device id.
        bool foundTargetDevice = false;
        dai::DeviceInfo targetDeviceInfo;
        if(devicesBefore >= 1) {
            std::tie(foundTargetDevice, targetDeviceInfo) = dai::Device::getAnyAvailableDevice();
        }
        if(foundTargetDevice) {
            targetDeviceId = targetDeviceInfo.getDeviceId();
        }
        if(!targetDeviceId.empty()) {
#ifdef _WIN32
            _putenv_s("DEPTHAI_DEVICE_ID_LIST", targetDeviceId.c_str());
#else
            setenv("DEPTHAI_DEVICE_ID_LIST", targetDeviceId.c_str(), 1);
#endif
            std::cout << "Pinned child process to device id: " << targetDeviceId << std::endl;
        } else {
            std::cout << "No target device id resolved; child will select device automatically." << std::endl;
        }
        // Re-baseline after potential filtering via DEPTHAI_DEVICE_ID_LIST.
        devicesBefore = static_cast<int>(dai::Device::getAllAvailableDevices().size());

        auto start = std::chrono::steady_clock::now();
        bool timedOut = false;
        bool forcefullyKilled = false;
#ifndef _WIN32
        std::vector<pid_t> leftRunning;
#endif

#ifdef __linux__
        prctl(PR_SET_CHILD_SUBREAPER, 1);  // Processes that the example leaves running become children of the wrapper
#endif
        ChildProcess proc(args);

        // Wait for the specified timeout
        std::cout << "Running with timeout of " << timeout << " seconds" << std::endl;
        while(proc.poll() == -1) {
            auto now = std::chrono::steady_clock::now();
            if(std::chrono::duration_cast<std::chrono::seconds>(now - start).count() > timeout) {
                timedOut = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        if(timedOut) {
            std::cerr << "=== Test exceeded timeout of " << timeout << " seconds, terminating ===" << std::endl;

#if defined(_WIN32) || defined(__MINGW32__)

            std::cerr << "Attempting termination via proc.kill() (TerminateProcess)..." << std::endl;
            proc.kill();  // Call kill (uses TerminateProcess). Let library use its default exit code (9).
                          // Or you could use proc.kill(1); for exit code 1.

            // Wait a short time to allow the OS to terminate the process
            // TerminateProcess is generally forceful, but cleanup might take a moment.
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));  // 1.5 seconds

            if(proc.poll() == -1) {
                std::cerr << "Process still reported as running after TerminateProcess attempt." << std::endl;
            }

#else
    #ifdef __APPLE__
            leftRunning = getRunningDescendants(proc.pid());  // macOS has no subreaper, so find them while the example runs
    #endif
            std::cerr << "Sending SIGINT..." << std::endl;
            const auto sigintTime = std::chrono::steady_clock::now();
            proc.kill(SIGINT);                                     // Try graceful termination first
            std::this_thread::sleep_for(std::chrono::seconds(7));  // Wait for it to exit

            constexpr auto SIGINT_EXIT_TIMEOUT = std::chrono::seconds(15);
            bool stillRunning = proc.poll() == -1;
            const bool slowExit = stillRunning;
            while(stillRunning && std::chrono::steady_clock::now() - sigintTime < SIGINT_EXIT_TIMEOUT) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                stillRunning = proc.poll() == -1;
            }

            if(stillRunning) {
                std::cerr << "Process still running after SIGINT, sending SIGKILL..." << std::endl;
                proc.kill(SIGKILL);                                    // Force kill
                std::this_thread::sleep_for(std::chrono::seconds(1));  // Short wait after SIGKILL
                forcefullyKilled = true;
                // Reap the child, otherwise retcode() stays -1 and the wrapper exits with 255
                auto killTime = std::chrono::steady_clock::now();
                while(proc.poll() == -1 && std::chrono::steady_clock::now() - killTime < std::chrono::seconds(5)) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            } else if(slowExit) {
                const auto exitMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - sigintTime).count();
                std::cerr << "Process exited " << exitMs << " ms after SIGINT" << std::endl;
            }
#endif
            std::cerr << "Process terminated." << std::endl;
        }

#ifndef _WIN32
    #ifdef __linux__
        leftRunning = getRunningDescendants(getpid());
    #endif
        // They hold the output pipe of the test open, so CTest would wait for them and lose the exit code of the wrapper
        for(const pid_t pid : leftRunning) {
            if(kill(pid, SIGKILL) == 0) std::cerr << "Killed process " << pid << " that the example left running" << std::endl;
        }
#endif

        // Device recovery wait
        std::cout << "Devices before: " << devicesBefore << std::endl;
        auto recoveryStart = std::chrono::steady_clock::now();
        while(devicesBefore > dai::Device::getAllAvailableDevices().size() && std::chrono::steady_clock::now() - recoveryStart < std::chrono::seconds(30)) {
            std::this_thread::sleep_for(std::chrono::seconds(5));
            std::cout << "Devices now: " << dai::Device::getAllAvailableDevices().size() << std::endl;
        }

        // Now we can safely check the return code
        int retcode = proc.retcode();

        bool crashDumpFound = false;
        bool sweepTimedOut = false;
        if(retcode != 0) {
            // Run the sweep in its own thread, so that a device connection which never returns cannot hang the test
            constexpr auto CRASH_DUMP_SWEEP_TIMEOUT = std::chrono::seconds(CRASH_DUMP_SWEEP_TIMEOUT_SECONDS);
            auto sweepCrashDumpFound = std::make_shared<std::atomic<bool>>(false);
            std::packaged_task<void()> sweepTask([targetDeviceId, protocol = targetDeviceInfo.protocol, sweepCrashDumpFound]() {
                postFailureCrashDumpSweep(targetDeviceId, protocol, *sweepCrashDumpFound);
            });
            auto sweepDone = sweepTask.get_future();
            std::thread sweepThread(std::move(sweepTask));
            if(sweepDone.wait_for(CRASH_DUMP_SWEEP_TIMEOUT) == std::future_status::ready) {
                sweepThread.join();
            } else {
                // The thread is blocked inside depthai, it can not be joined
                sweepThread.detach();
                sweepTimedOut = true;
                std::cout << "[wrapper] Post-failure crash dump sweep did not finish within " << CRASH_DUMP_SWEEP_TIMEOUT.count() << " seconds, giving up."
                          << std::endl;
            }
            crashDumpFound = *sweepCrashDumpFound;
        }

        // 2 signifies that proc was stopped with SIGINT by this wrapper after the timeout (clean stop)
        if(timedOut && !forcefullyKilled && retcode == 2 && !crashDumpFound) {
            retcode = 0;
        }

        if(forcefullyKilled) {
            std::cerr << "=== Process did not stop after SIGINT and had to be killed ===" << std::endl;
            retcode = FORCEFULLY_KILLED_RETCODE;
        }

        if(sweepTimedOut) {
            // The detached sweep thread still uses depthai, do not run static destructors under it
            std::cout << std::flush;
            std::cerr << std::flush;
            std::_Exit(retcode);
        }

        return retcode;

    } catch(const std::exception& e) {
        std::cerr << "[wrapper] Exception: " << e.what() << std::endl;
        return 1;
    }
}
