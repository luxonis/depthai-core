#include "DeviceBootloaderBindings.hpp"

#include "depthai/device/DeviceBootloader.hpp"

void DeviceBootloaderBindings::bind(pybind11::module& m, void* pCallstack) {
    using namespace dai;

    py::class_<DeviceBootloader> deviceBootloader(m, "DeviceBootloader", DOC(dai, DeviceBootloader));
    py::enum_<DeviceBootloader::Type> deviceBootloaderType(deviceBootloader, "Type");
    py::enum_<DeviceBootloader::Memory> deviceBootloaderMemory(deviceBootloader, "Memory");
    py::enum_<DeviceBootloader::Section> deviceBootloaderSection(deviceBootloader, "Section");
    py::class_<DeviceBootloader::UsbConfig> deviceBootlaoderUsbConfig(deviceBootloader, "UsbConfig");
    py::class_<DeviceBootloader::NetworkConfig> deviceBootlaoderNetworkConfig(deviceBootloader, "NetworkConfig");
    py::class_<DeviceBootloader::Config> deviceBootloderConfig(deviceBootloader, "Config");
    py::class_<DeviceBootloader::ApplicationInfo> deviceBootloderApplicationInfo(deviceBootloader, "ApplicationInfo");
    py::class_<DeviceBootloader::MemoryInfo> deviceBootloderMemoryInfo(deviceBootloader, "MemoryInfo");

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    deviceBootloaderType.value("AUTO", DeviceBootloader::Type::AUTO)
        .value("USB", DeviceBootloader::Type::USB)
        .value("NETWORK", DeviceBootloader::Type::NETWORK);
    deviceBootloaderMemory.value("AUTO", DeviceBootloader::Memory::AUTO)
        .value("FLASH", DeviceBootloader::Memory::FLASH)
        .value("EMMC", DeviceBootloader::Memory::EMMC);
    deviceBootloaderSection.value("AUTO", DeviceBootloader::Section::AUTO)
        .value("HEADER", DeviceBootloader::Section::HEADER)
        .value("BOOTLOADER", DeviceBootloader::Section::BOOTLOADER)
        .value("BOOTLOADER_CONFIG", DeviceBootloader::Section::BOOTLOADER_CONFIG)
        .value("APPLICATION", DeviceBootloader::Section::APPLICATION);

    deviceBootlaoderUsbConfig.def(py::init<>())
        .def_readwrite("timeoutMs", &DeviceBootloader::UsbConfig::timeoutMs)
        .def_readwrite("maxUsbSpeed", &DeviceBootloader::UsbConfig::maxUsbSpeed)
        .def_readwrite("vid", &DeviceBootloader::UsbConfig::vid)
        .def_readwrite("pid", &DeviceBootloader::UsbConfig::pid);
    deviceBootlaoderNetworkConfig.def(py::init<>())
        .def_readwrite("timeoutMs", &DeviceBootloader::NetworkConfig::timeoutMs)
        .def_readwrite("ipv4", &DeviceBootloader::NetworkConfig::ipv4)
        .def_readwrite("ipv4Mask", &DeviceBootloader::NetworkConfig::ipv4Mask)
        .def_readwrite("ipv4Gateway", &DeviceBootloader::NetworkConfig::ipv4Gateway)
        .def_readwrite("ipv4Dns", &DeviceBootloader::NetworkConfig::ipv4Dns)
        .def_readwrite("ipv4DnsAlt", &DeviceBootloader::NetworkConfig::ipv4DnsAlt)
        .def_readwrite("staticIpv4", &DeviceBootloader::NetworkConfig::staticIpv4)
        .def_readwrite("ipv6", &DeviceBootloader::NetworkConfig::ipv6)
        .def_readwrite("ipv6Prefix", &DeviceBootloader::NetworkConfig::ipv6Prefix)
        .def_readwrite("ipv6Gateway", &DeviceBootloader::NetworkConfig::ipv6Gateway)
        .def_readwrite("ipv6Dns", &DeviceBootloader::NetworkConfig::ipv6Dns)
        .def_readwrite("ipv6DnsAlt", &DeviceBootloader::NetworkConfig::ipv6DnsAlt)
        .def_readwrite("staticIpv6", &DeviceBootloader::NetworkConfig::staticIpv6)
        .def_readwrite("mac", &DeviceBootloader::NetworkConfig::mac);

    deviceBootloderConfig.def(py::init<>())
        .def_readwrite("appMem", &DeviceBootloader::Config::appMem)
        .def_readwrite("usb", &DeviceBootloader::Config::usb)
        .def_readwrite("network", &DeviceBootloader::Config::network)
        .def("setStaticIPv4", &DeviceBootloader::Config::setStaticIPv4)
        .def("setDynamicIPv4", &DeviceBootloader::Config::setDynamicIPv4)
        .def("isStaticIPV4", &DeviceBootloader::Config::isStaticIPV4)
        .def("getIPv4", &DeviceBootloader::Config::getIPv4)
        .def("getIPv4Mask", &DeviceBootloader::Config::getIPv4Mask)
        .def("getIPv4Gateway", &DeviceBootloader::Config::getIPv4Gateway)
        .def("setDnsIPv4", &DeviceBootloader::Config::setDnsIPv4, py::arg("dns"), py::arg("dnsAlt") = "", DOC(dai, DeviceBootloader, Config, setDnsIPv4))
        .def("getDnsIPv4", &DeviceBootloader::Config::getDnsIPv4)
        .def("getDnsAltIPv4", &DeviceBootloader::Config::getDnsAltIPv4)
        .def("setUsbTimeout", &DeviceBootloader::Config::setUsbTimeout)
        .def("getUsbTimeout", &DeviceBootloader::Config::getUsbTimeout)
        .def("setNetworkTimeout", &DeviceBootloader::Config::setNetworkTimeout)
        .def("getNetworkTimeout", &DeviceBootloader::Config::getNetworkTimeout)
        .def("setMacAddress", &DeviceBootloader::Config::setMacAddress)
        .def("getMacAddress", &DeviceBootloader::Config::getMacAddress)
        .def("setUsbMaxSpeed", &DeviceBootloader::Config::setUsbMaxSpeed)
        .def("getUsbMaxSpeed", &DeviceBootloader::Config::getUsbMaxSpeed)
        .def("toJson", &DeviceBootloader::Config::toJson)
        .def("fromJson", &DeviceBootloader::Config::fromJson);

    deviceBootloderApplicationInfo.def(py::init<>())
        .def_readwrite("memory", &dai::DeviceBootloader::ApplicationInfo::memory, DOC(dai, DeviceBootloader, ApplicationInfo, memory))
        .def_readwrite("hasApplication", &DeviceBootloader::ApplicationInfo::hasApplication)
        .def_readwrite("firmwareVersion", &DeviceBootloader::ApplicationInfo::firmwareVersion)
        .def_readwrite("applicationName", &DeviceBootloader::ApplicationInfo::applicationName);

    deviceBootloderMemoryInfo.def(py::init<>())
        .def_readwrite("available", &DeviceBootloader::MemoryInfo::available)
        .def_readwrite("size", &DeviceBootloader::MemoryInfo::size)
        .def_readwrite("info", &DeviceBootloader::MemoryInfo::info);

    deviceBootloader
        .def(py::init<const DeviceInfo&, bool>(),
             py::arg("devInfo"),
             py::arg("allowFlashingBootloader") = false,
             DOC(dai, DeviceBootloader, DeviceBootloader, 4))
        .def(py::init<const DeviceInfo&, const std::filesystem::path&, bool>(),
             py::arg("devInfo"),
             py::arg("pathToCmd"),
             py::arg("allowFlashingBootloader") = false,
             DOC(dai, DeviceBootloader, DeviceBootloader, 5))
        .def(py::init<std::string, bool>(),
             py::arg("nameOrDeviceId"),
             py::arg("allowFlashingBootloader") = false,
             DOC(dai, DeviceBootloader, DeviceBootloader, 6))
        .def("isClosed", &dai::DeviceBootloader::isClosed, DOC(dai, DeviceBootloader, isClosed));

    deviceBootloader.def("__enter__", [](DeviceBootloader& d) -> DeviceBootloader& { return d; })
        .def("__exit__", [](DeviceBootloader& bl, py::object type, py::object value, py::object traceback) { bl.close(); })
        .def("close",
             &DeviceBootloader::close,
             "Closes the connection to device. Better alternative is the usage of context manager: `with depthai.DeviceBootloader(deviceInfo) as bootloader:`")

        .def_static("getFirstAvailableDevice", &DeviceBootloader::getFirstAvailableDevice, DOC(dai, DeviceBootloader, getFirstAvailableDevice))
        .def_static("getAllAvailableDevices", &DeviceBootloader::getAllAvailableDevices, DOC(dai, DeviceBootloader, getAllAvailableDevices))
        .def_static("getEmbeddedBootloaderVersion", &DeviceBootloader::getEmbeddedBootloaderVersion, DOC(dai, DeviceBootloader, getEmbeddedBootloaderVersion))
        .def_static("getEmbeddedBootloaderBinary",
                    &DeviceBootloader::getEmbeddedBootloaderBinary,
                    py::arg("type") = DeviceBootloader::DEFAULT_TYPE,
                    DOC(dai, DeviceBootloader, getEmbeddedBootloaderBinary))

        .def("readApplicationInfo",
             &DeviceBootloader::readApplicationInfo,
             py::arg("memory"),
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, readApplicationInfo))
        .def(
            "getMemoryInfo",
            [](DeviceBootloader& db, DeviceBootloader::Memory memory) {
                py::gil_scoped_release release;
                return db.getMemoryInfo(memory);
            },
            DOC(dai, DeviceBootloader, getMemoryInfo))
        .def(
            "isUserBootloader",
            [](DeviceBootloader& db) {
                py::gil_scoped_release release;
                return db.isUserBootloader();
            },
            DOC(dai, DeviceBootloader, isUserBootloader))
        .def(
            "isUserBootloaderSupported",
            [](DeviceBootloader& db) {
                py::gil_scoped_release release;
                return db.isUserBootloaderSupported();
            },
            DOC(dai, DeviceBootloader, isUserBootloaderSupported))

        .def("flashBootloader",
             py::overload_cast<const std::function<void(float)>&, const std::filesystem::path&>(&DeviceBootloader::flashBootloader),
             py::arg("progressCallback"),
             py::arg("path") = "",
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashBootloader))
        .def("flashBootloader",
             py::overload_cast<DeviceBootloader::Memory, DeviceBootloader::Type, std::function<void(float)>, const std::filesystem::path&>(
                 &DeviceBootloader::flashBootloader),
             py::arg("memory"),
             py::arg("type"),
             py::arg("progressCallback"),
             py::arg("path") = "",
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashBootloader, 2))
        .def("flashUserBootloader",
             &DeviceBootloader::flashUserBootloader,
             py::arg("progressCallback"),
             py::arg("path") = "",
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashUserBootloader))

        .def("readConfigData",
             &DeviceBootloader::readConfigData,
             py::arg("memory") = DeviceBootloader::Memory::AUTO,
             py::arg("type") = DeviceBootloader::Type::AUTO,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, readConfigData))
        .def("flashConfigData",
             &DeviceBootloader::flashConfigData,
             py::arg("configData"),
             py::arg("memory") = DeviceBootloader::Memory::AUTO,
             py::arg("type") = DeviceBootloader::Type::AUTO,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashConfigData))
        .def("flashConfigFile",
             &DeviceBootloader::flashConfigFile,
             py::arg("configData"),
             py::arg("memory") = DeviceBootloader::Memory::AUTO,
             py::arg("type") = DeviceBootloader::Type::AUTO,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashConfigFile))
        .def("flashConfigClear",
             &DeviceBootloader::flashConfigClear,
             py::arg("memory") = DeviceBootloader::Memory::AUTO,
             py::arg("type") = DeviceBootloader::Type::AUTO,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashConfigClear))
        .def("readConfig",
             &DeviceBootloader::readConfig,
             py::arg("memory") = DeviceBootloader::Memory::AUTO,
             py::arg("type") = DeviceBootloader::Type::AUTO,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, readConfig))
        .def("flashConfig",
             &DeviceBootloader::flashConfig,
             py::arg("config"),
             py::arg("memory") = DeviceBootloader::Memory::AUTO,
             py::arg("type") = DeviceBootloader::Type::AUTO,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashConfig))

        .def("bootMemory", &DeviceBootloader::bootMemory, py::arg("fw"), py::call_guard<py::gil_scoped_release>(), DOC(dai, DeviceBootloader, bootMemory))
        .def(
            "bootUsbRomBootloader",
            [](DeviceBootloader& db) {
                py::gil_scoped_release release;
                return db.bootUsbRomBootloader();
            },
            DOC(dai, DeviceBootloader, bootUsbRomBootloader))

        .def(
            "getVersion",
            [](DeviceBootloader& db) {
                py::gil_scoped_release release;
                return db.getVersion();
            },
            DOC(dai, DeviceBootloader, getVersion))
        .def("getFlashedVersion", &DeviceBootloader::getFlashedVersion, DOC(dai, DeviceBootloader, getFlashedVersion))

        .def("isEmbeddedVersion", &DeviceBootloader::isEmbeddedVersion, DOC(dai, DeviceBootloader, isEmbeddedVersion))
        .def("getType", &DeviceBootloader::getType, DOC(dai, DeviceBootloader, getType))
        .def("isAllowedFlashingBootloader", &DeviceBootloader::isAllowedFlashingBootloader, DOC(dai, DeviceBootloader, isAllowedFlashingBootloader))

        .def("flashClear",
             &DeviceBootloader::flashClear,
             py::arg("memory") = DeviceBootloader::Memory::AUTO,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashClear))
        .def("flashGpioModeBootHeader",
             &DeviceBootloader::flashGpioModeBootHeader,
             py::arg("memory"),
             py::arg("mode"),
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashGpioModeBootHeader))
        .def("flashUsbRecoveryBootHeader",
             &DeviceBootloader::flashUsbRecoveryBootHeader,
             py::arg("memory"),
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashUsbRecoveryBootHeader))
        .def("flashBootHeader",
             &DeviceBootloader::flashBootHeader,
             py::arg("memory"),
             py::arg("frequency") = -1,
             py::arg("location") = -1,
             py::arg("dummyCycles") = -1,
             py::arg("offset") = -1,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashBootHeader))
        .def("flashFastBootHeader",
             &DeviceBootloader::flashFastBootHeader,
             py::arg("memory"),
             py::arg("frequency") = -1,
             py::arg("location") = -1,
             py::arg("dummyCycles") = -1,
             py::arg("offset") = -1,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashFastBootHeader))
        .def(
            "flashCustom",
            py::overload_cast<DeviceBootloader::Memory, size_t, const std::vector<uint8_t>&, const std::function<void(float)>&>(&DeviceBootloader::flashCustom),
            py::arg("memory"),
            py::arg("offset"),
            py::arg("data"),
            py::arg("progressCallback") = nullptr,
            py::call_guard<py::gil_scoped_release>(),
            DOC(dai, DeviceBootloader, flashCustom))
        .def("flashCustom",
             py::overload_cast<DeviceBootloader::Memory, size_t, const std::string&, const std::function<void(float)>&>(&DeviceBootloader::flashCustom),
             py::arg("memory"),
             py::arg("offset"),
             py::arg("filename"),
             py::arg("progressCallback") = nullptr,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, flashCustom))
        .def("readCustom",
             py::overload_cast<DeviceBootloader::Memory, size_t, size_t, const std::string&, const std::function<void(float)>&>(&DeviceBootloader::readCustom),
             py::arg("memory"),
             py::arg("offset"),
             py::arg("size"),
             py::arg("filename"),
             py::arg("progressCallback") = nullptr,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, readCustom))
        .def("readCustom",
             py::overload_cast<DeviceBootloader::Memory, size_t, size_t, const std::function<void(float)>&>(&DeviceBootloader::readCustom),
             py::arg("memory"),
             py::arg("offset"),
             py::arg("size"),
             py::arg("progressCallback") = nullptr,
             py::call_guard<py::gil_scoped_release>(),
             DOC(dai, DeviceBootloader, readCustom));
}
