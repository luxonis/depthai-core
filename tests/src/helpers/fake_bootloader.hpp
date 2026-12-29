#pragma once
// The bootloader of an RVC2 network camera on top of the fake camera: a flash memory and the requests of depthai-bootloader-shared
#include "depthai-bootloader-shared/Bootloader.hpp"
#include "depthai-bootloader-shared/SBR.h"
#include "depthai-bootloader-shared/Structure.hpp"
#include "depthai-bootloader-shared/XLinkConstants.hpp"
#include "fake_helpers.hpp"

struct FakeBootloader {
    using Bytes = std::vector<uint8_t>;
    using Type = dai::bootloader::Type;
    FakeCamera camera{X_LINK_MYRIAD_X};
    std::array<uint32_t, 3> version;
    Type type;
    std::string error;  // Not empty: each write fails with this text
    int progressSteps = 3;
    XLinkDeviceState_t afterBoot = X_LINK_BOOTED;  // The host starts the firmware, or a newer bootloader: X_LINK_BOOTLOADER
    Bytes flash = Bytes(10 << 20, 0xFF), booted;
    std::vector<dai::bootloader::request::UpdateFlashBootHeader> headers;
    std::vector<uint32_t> commands;

    FakeBootloader(std::array<uint32_t, 3> version, Type type) : version(version), type(type) {
        camera.state = X_LINK_BOOTLOADER;
        thread = std::thread([this] {
            while(camera.waitForHost())
                while(const auto request = camera.receive(CHANNEL)) answer(*request);
        });
    }
    ~FakeBootloader() {
        camera.end();
        thread.join();
    }

   private:
    static constexpr auto CHANNEL = dai::bootloader::XLINK_CHANNEL_BOOTLOADER;
    std::thread thread;

    template <typename T>
    T as(const Bytes& data) {
        T t;
        if(data.size() != sizeof(T)) error = "size of the request";
        std::memcpy(static_cast<void*>(&t), data.data(), std::min(data.size(), sizeof(T)));
        return t;
    }
    template <typename T>
    void send(const T& t) {
        const auto p = reinterpret_cast<const uint8_t*>(&t);
        camera.send(CHANNEL, Bytes(p, p + sizeof(T)));
    }
    Bytes packets(uint32_t count, uint32_t size) {
        Bytes all;
        for(uint32_t n = 0; n < count; ++n) {
            const auto part = camera.receive(CHANNEL).value_or(Bytes());
            all.insert(all.end(), part.begin(), part.end());
        }
        if(all.size() != size) error = "size of the data";
        return all;
    }
    Bytes part(size_t offset, size_t size) const {
        return Bytes(flash.begin() + offset, flash.begin() + offset + size);
    }
    void write(size_t offset, const Bytes& data, bool progress) {
        namespace response = dai::bootloader::response;
        if(offset + data.size() > flash.size()) error = "past the end";
        if(error.empty()) std::copy(data.begin(), data.end(), flash.begin() + offset);
        for(int n = 1; progress && n <= progressSteps; ++n) {
            response::FlashStatusUpdate update;
            update.progress = static_cast<float>(n) / static_cast<float>(progressSteps);
            send(update);
        }
        response::FlashComplete done;
        done.success = error.empty();
        strncpy(done.errorMsg, error.c_str(), 63);
        send(done);
    }
    void answer(const Bytes& data) {
        namespace request = dai::bootloader::request;
        namespace response = dai::bootloader::response;
        using dai::bootloader::Section;
        uint32_t command;
        std::memcpy(&command, data.data(), 4);
        commands.push_back(command);
        const auto config = static_cast<size_t>(dai::bootloader::getStructure(type).offset.at(Section::BOOTLOADER_CONFIG));
        if(command == request::GET_BOOTLOADER_VERSION) {
            response::BootloaderVersion v;
            v.major = version[0], v.minor = version[1], v.patch = version[2];
            send(v);
        } else if(command == request::GET_BOOTLOADER_COMMIT) {
            response::BootloaderCommit c;
            strcpy(c.commitStr, "0123abcd");
            send(c);
        } else if(command == request::GET_BOOTLOADER_TYPE) {
            response::BootloaderType t;
            t.type = type;
            send(t);
        } else if(command == request::UPDATE_FLASH) {
            const auto r = as<request::UpdateFlash>(data);
            const auto section = r.storage == request::UpdateFlash::BOOTLOADER ? Section::BOOTLOADER : Section::APPLICATION;
            write(static_cast<size_t>(dai::bootloader::getStructure(type).offset.at(section)), packets(r.numPackets, r.totalSize), true);
        } else if(command == request::UPDATE_FLASH_EX_2) {
            const auto r = as<request::UpdateFlashEx2>(data);
            write(r.offset, packets(r.numPackets, r.totalSize), true);
        } else if(command == request::READ_FLASH) {
            const auto r = as<request::ReadFlash>(data);
            response::ReadFlash a;
            a.success = static_cast<size_t>(r.offset) + r.totalSize <= flash.size(), a.totalSize = r.totalSize, a.numPackets = (r.totalSize + 99999) / 100000;
            strcpy(a.errorMsg, a.success ? "" : "past the end");
            send(a);
            for(uint32_t n = 0; a.success && n < r.totalSize; n += 100000) camera.send(CHANNEL, part(r.offset + n, std::min(r.totalSize - n, 100000u)));
        } else if(command == request::SET_BOOTLOADER_CONFIG) {
            const auto r = as<request::SetBootloaderConfig>(data);
            const auto offset = r.offset < 0 ? config : static_cast<size_t>(r.offset);
            write(offset, r.clearConfig ? Bytes(16 << 10, 0xFF) : packets(r.numPackets, r.totalSize), false);
        } else if(command == request::GET_BOOTLOADER_CONFIG) {
            const auto r = as<request::GetBootloaderConfig>(data);
            const auto at = r.offset < 0 ? config : static_cast<size_t>(r.offset);
            uint32_t size = 0xFFFFFFFF;
            if(at + 4 <= flash.size()) std::memcpy(&size, &flash[at], 4);  // BSON begins with its size
            response::GetBootloaderConfig a;
            a.success = size <= 16 << 10 && at + size <= flash.size() && (r.offset < 0 || r.maxSize == 16 << 10), a.totalSize = size, a.numPackets = 1;
            strcpy(a.errorMsg, a.success ? "" : "no configuration");
            send(a);
            if(a.success) camera.send(CHANNEL, part(at, size));
        } else if(command == request::UPDATE_FLASH_BOOT_HEADER) {
            headers.push_back(as<request::UpdateFlashBootHeader>(data));
            write(0, {}, false);
        } else if(command == request::GET_APPLICATION_DETAILS) {
            const auto memory = as<request::GetApplicationDetails>(data).memory;
            response::ApplicationDetails a;
            a.success = memory == dai::bootloader::Memory::FLASH, a.hasApplication = 1, a.hasFirmwareVersion = 1, a.hasApplicationName = 1;
            strcpy(a.errorMsg, "no such memory"), strcpy(a.firmwareVersionStr, "1.2.3"), strcpy(a.applicationNameStr, "law");
            send(a);
        } else if(command == request::GET_MEMORY_DETAILS) {
            response::MemoryDetails a;
            a.hasMemory = 1, a.memory = as<request::GetMemoryDetails>(data).memory, a.memorySize = static_cast<int64_t>(flash.size()) << 20;
            strcpy(a.memoryInfo, "a flash");
            send(a);
        } else if(command == request::IS_USER_BOOTLOADER) {
            response::IsUserBootloader a;
            a.isUserBootloader = 1;
            send(a);
        } else if(command == request::BOOT_MEMORY) {
            const auto r = as<request::BootMemory>(data);
            booted = packets(r.numPackets, r.totalSize);
            camera.state = afterBoot;
            // The start of the firmware takes time. XLink on the host gives an error for the last packet if the link ends before its thread gets a CPU
            camera.waitForEnd(std::chrono::milliseconds(watchdogLimit()));
            camera.drop(), camera.restore();
        }
    }
};
