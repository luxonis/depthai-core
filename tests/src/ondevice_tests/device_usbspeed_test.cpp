#include <catch2/catch_all.hpp>

// std
#include <atomic>
#include <chrono>
#include <cstddef>
#include <iostream>
#include <memory>

// Include depthai library
#include <depthai/depthai.hpp>

#include "depthai/common/UsbSpeed.hpp"
#include "depthai/depthai.hpp"

// TODO - port to v3
// TEST_CASE("Usb modes") {
//     using namespace std;
//     using namespace std::chrono;
//     using namespace std::chrono_literals;

//     dai::Pipeline p(false);

//     std::unique_ptr<dai::Device> device;
//     SECTION("UsbSpeed::HIGH") {
//         device.reset(new dai::Device(p, dai::UsbSpeed::HIGH));
//     }

//     SECTION("UsbSpeed::SUPER") {
//         device.reset(new dai::Device(p, dai::UsbSpeed::SUPER));
//     }

//     SECTION("UsbSpeed::SUPER_PLUS") {
//         device.reset(new dai::Device(p, dai::UsbSpeed::SUPER_PLUS));
//     }

//     auto infoNode = p.create<dai::node::SystemLogger>();
//     auto outputQueue = infoNode->out.createOutputQueue();
//     p.start();

//     const auto timeout = 1s;
//     bool timeoutOccurred = false;
//     auto infoFrame = outputQueue->get<dai::SystemInformation>(timeout, timeoutOccurred);

//     REQUIRE(!timeoutOccurred);
//     REQUIRE(infoFrame != nullptr);
//     REQUIRE(infoFrame->leonCssCpuUsage.average >= 0.0f);
//     REQUIRE(infoFrame->leonCssCpuUsage.average <= 1.0f);
// }

TEST_CASE("Usb config modes") {
    using namespace std;
    using namespace std::chrono;
    using namespace std::chrono_literals;

    SECTION("UsbSpeed::HIGH") {
        dai::Device d(dai::UsbSpeed::HIGH);
        REQUIRE(d.getUsbSpeed() == dai::UsbSpeed::HIGH);
    }

    SECTION("UsbSpeed::SUPER, with a wildcard protocol that resolves to USB") {
        auto [found, deviceInfo] = dai::Device::getAnyAvailableDevice();
        REQUIRE(found);
        deviceInfo.protocol = X_LINK_ANY_PROTOCOL;
        dai::Device d(deviceInfo, dai::UsbSpeed::SUPER);
        REQUIRE(d.getUsbSpeed() == dai::UsbSpeed::SUPER);
        REQUIRE(d.getProtocol() == X_LINK_USB_VSC);
    }

    // SECTION("UsbSpeed::SUPER_PLUS") {
    //     dai::DeviceBase::Config cfg;
    //     cfg.board.usb.maxSpeed = dai::UsbSpeed::SUPER_PLUS;
    //     speed = dai::UsbSpeed::SUPER_PLUS;
    //     p.setBoardConfig(cfg.board);
    // }
    //
}
