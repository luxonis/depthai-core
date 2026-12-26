#include "../../../src/utility/Platform.hpp"

#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#include "../../../include/subprocess/subprocess.hpp"

#ifndef _WIN32
    #include <sys/wait.h>
#endif

using namespace dai;
namespace fs = std::filesystem;
using FileLock = dai::platform::FileLock;
using FolderLock = dai::platform::FolderLock;

#ifdef __linux__
TEST_CASE("binary reads preserve data from files that report zero size", "[platform]") {
    const fs::path path = "/proc/self/status";
    REQUIRE(fs::file_size(path) == 0);
    const auto data = dai::platform::readBinaryFile(path);
    REQUIRE_FALSE(data.empty());
    REQUIRE(std::string(data.begin(), data.end()).rfind("Name:", 0) == 0);
}
#endif

TEST_CASE("FileLock basic functionality", "[platform]") {
    auto tempFile = fs::path(dai::platform::getTempPath()) / "test_lock_file.txt";
    std::ofstream ofs(tempFile);
    if(!ofs.is_open()) {
        throw std::runtime_error("Could not create test file");
    }
    ofs.close();

    SECTION("Lock and unlock") {
        auto lock = FileLock::lock(tempFile.string());
        REQUIRE(lock->holding());

        lock->unlock();
        REQUIRE_FALSE(lock->holding());
    }

    SECTION("Create if not exists") {
        auto nonExistentFile = fs::temp_directory_path() / "non_existent_file.txt";
        fs::remove(nonExistentFile);  // Ensure it doesn't exist

        auto lock = FileLock::lock(nonExistentFile.string(), true);  // true = create if not exists
        REQUIRE(lock->holding());
        REQUIRE(fs::exists(nonExistentFile));

        lock->unlock();
        fs::remove(nonExistentFile);
    }

    // Cleanup
    fs::remove(tempFile);
}

TEST_CASE("FolderLock basic functionality", "[platform]") {
    auto tempDir = fs::path(dai::platform::getTempPath()) / "test_lock_dir";
    fs::create_directory(tempDir);  // create directory

    SECTION("Lock and unlock") {
        auto lock = FolderLock::lock(tempDir.string());
        REQUIRE(lock->holding());

        lock->unlock();
        REQUIRE_FALSE(lock->holding());
    }

    // Cleanup
    fs::remove_all(tempDir);
}

TEST_CASE("Process-level locking with dummy", "[platform]") {
    auto tempFile = fs::path(dai::platform::getTempPath()) / "test_lock_file.txt";
    std::ofstream ofs(tempFile);
    if(!ofs.is_open()) {
        throw std::runtime_error("Could not create test file");
    }
    ofs.close();

    auto start = std::chrono::steady_clock::now();

    std::cout << "FSLOCK_DUMMY_PATH: " << FSLOCK_DUMMY_PATH << std::endl;
    std::cout << "tempFile: " << tempFile << std::endl;

    // Launch two subprocesses
    auto proc1 = subprocess::Popen({FSLOCK_DUMMY_PATH, tempFile.string(), "A"}, subprocess::output{subprocess::PIPE});
    auto proc2 = subprocess::Popen({FSLOCK_DUMMY_PATH, tempFile.string(), "B"}, subprocess::output{subprocess::PIPE});
    proc1.wait();
    proc2.wait();

    // Buffer is not NUL-terminated: print only its valid length
    const auto out1 = proc1.communicate().first;
    const auto out2 = proc2.communicate().first;
    std::cout << "proc1 stdout:\n" << std::string(out1.buf.data(), out1.length) << std::endl;
    std::cout << "proc2 stdout:\n" << std::string(out2.buf.data(), out2.length) << std::endl;

    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    std::cout << "duration: " << duration.count() << "ms" << std::endl;
    REQUIRE(duration.count() >= 2000);
    REQUIRE(duration.count() < 3000);
}

TEST_CASE("Thread-level locking", "[platform]") {
    auto tempFile = fs::path(dai::platform::getTempPath()) / "test_thread_lock.txt";
    std::ofstream ofs(tempFile);
    if(!ofs.is_open()) {
        throw std::runtime_error("Could not create test file");
    }
    ofs.close();

    SECTION("Multiple threads with same lock") {
        auto start = std::chrono::steady_clock::now();

        std::thread t1([&tempFile]() {
            auto lock = FileLock::lock(tempFile.string());
            REQUIRE(lock->holding());
            std::cout << "Thread 1" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        });

        std::thread t2([&tempFile]() {
            auto lock = FileLock::lock(tempFile.string());
            REQUIRE(lock->holding());
            std::cout << "Thread 2" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        });

        std::thread t3([&tempFile]() {
            auto lock = FileLock::lock(tempFile.string());
            REQUIRE(lock->holding());
            std::cout << "Thread 3" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        });

        t1.join();
        t2.join();
        t3.join();

        auto end = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        REQUIRE(duration.count() >= 3000);  // Should be more than 3 seconds (1 second each thread)
    }

    SECTION("Multiple threads with different locks") {
        auto tempFile2 = fs::path(dai::platform::getTempPath()) / "test_thread_lock2.txt";
        std::ofstream ofs(tempFile2);
        if(!ofs.is_open()) {
            throw std::runtime_error("Could not create test file");
        }
        ofs.close();

        auto start = std::chrono::steady_clock::now();

        std::thread t1([&tempFile]() {
            auto lock = FileLock::lock(tempFile.string());
            REQUIRE(lock->holding());
            std::cout << "Thread 1" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        });

        std::thread t2([&tempFile]() {
            auto lock = FileLock::lock(tempFile.string());
            REQUIRE(lock->holding());
            std::cout << "Thread 2" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        });

        std::thread t3([&tempFile2]() {
            auto lock = FileLock::lock(tempFile2.string());
            REQUIRE(lock->holding());
            std::cout << "Thread 3" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        });

        t1.join();
        t2.join();
        t3.join();

        // Cleanup second file
        fs::remove(tempFile2);

        auto end = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        REQUIRE(duration.count() >= 2000);
        REQUIRE(duration.count() < 2300);  // thread3 can start immediately, it's a different file
    }

    // Cleanup
    fs::remove(tempFile);
}

TEST_CASE("isIPv4Address accepts strict dotted quads only", "[platform]") {
    using dai::platform::isIPv4Address;
    for(auto ok : {"10.12.234.143", "192.168.1.1", "1.2.1.4", "0.0.0.0", "1.0.0.0", "255.255.255.255"}) REQUIRE(isIPv4Address(ok));
    for(auto bad : {"", "01.2.3.4", "1.2.3.04", "1.2.3", "1.2.3.4.5", "999.1.1.1", "256.1.1.1", "2.1.usb", "oak-1.local", " 1.2.3.4", "1.2.3.4 "})
        REQUIRE_FALSE(isIPv4Address(bad));
}

TEST_CASE("isIPv4Address gives the same result on all platforms", "[platform]") {
    using dai::platform::isIPv4Address;
    for(auto bad : {"00.1.2.3", "1.2.3.00", "0001.2.3.4", "010.0.0.1", "1234.1.1.1", "1..2.3", "1.2.3.", ".1.2.3", "1.2.3.4.", "+1.2.3.4", "1.2.3.0x1"})
        REQUIRE_FALSE(isIPv4Address(bad));
}

TEST_CASE("selectLocalIpAddress uses a link-local address only as a fallback", "[platform]") {
    using dai::platform::selectLocalIpAddress;
    REQUIRE(selectLocalIpAddress({"169.254.10.20", "172.21.10.2"}) == "172.21.10.2");  // OAK4: eth0 without DHCP, then usb0
    REQUIRE(selectLocalIpAddress({"192.168.1.10", "172.21.10.2"}) == "192.168.1.10");
    REQUIRE(selectLocalIpAddress({"169.254.10.20", "169.254.1.2"}) == "169.254.10.20");
    REQUIRE(selectLocalIpAddress({"169.25.4.1"}) == "169.25.4.1");
    REQUIRE(selectLocalIpAddress({}) == "127.0.0.1");
}

TEST_CASE("getLocalIpAddress returns an IPv4 address", "[platform]") {
    REQUIRE(dai::platform::isIPv4Address(dai::platform::getLocalIpAddress()));
}
