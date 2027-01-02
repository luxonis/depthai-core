#include "../../../helpers/law_test.hpp"

namespace {

using Config = dai::DeviceBootloader::Config;
using Octets = std::array<uint8_t, 4>;

std::string textOf(const Octets& a) {
    return std::to_string(a[0]) + "." + std::to_string(a[1]) + "." + std::to_string(a[2]) + "." + std::to_string(a[3]);
}

void refuses(const std::function<void(Config&)>& set) {
    Config config;
    config.setStaticIPv4("10.0.0.2", "255.0.0.0", "10.0.0.1");
    config.setMacAddress("02:00:00:00:00:01");
    const auto before = config.toJson();
    CHECK_THROWS_AS(set(config), std::invalid_argument);
    CHECK(config.toJson() == before);
}

}  // namespace

TEST_CASE("the addresses of a bootloader config have the bytes that their text says, and JSON keeps each setting") {
    Rand r(seeds(50));
    std::array<Octets, 5> address{};
    for(auto& octets : address)
        for(auto& octet : octets) octet = static_cast<uint8_t>(r.integer(0, 3) == 0 ? 255 * r.integer(0, 1) : r.integer(0, 255));
    const auto& [ip, mask, gateway, dns, secondDns] = address;
    std::array<uint8_t, 6> mac{};
    for(auto& octet : mac) octet = static_cast<uint8_t>(r.integer(0, 255));
    std::array<char, 18> upper{}, lower{};
    std::snprintf(upper.data(), upper.size(), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    std::snprintf(lower.data(), lower.size(), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    const bool isStatic = r.integer(0, 1) == 1, hasSecondDns = r.integer(0, 1) == 1;
    const std::chrono::milliseconds usbTimeout(r.integer(-1, 100000)), networkTimeout(r.integer(-1, 100000));
    const auto speed = static_cast<dai::UsbSpeed>(r.integer(0, 5));

    auto config = Config::fromJson({{"unknown", "kept"}, {"network", {{"ipv6Prefix", 64}}}});
    CHECK(config.toJson()["usb"] == Config().toJson()["usb"]);
    CHECK(config.getIPv4() == "0.0.0.0");
    if(isStatic)
        config.setStaticIPv4(textOf(ip), textOf(mask), textOf(gateway));
    else
        config.setDynamicIPv4(textOf(ip), textOf(mask), textOf(gateway));
    if(hasSecondDns)
        config.setDnsIPv4(textOf(dns), textOf(secondDns));
    else
        config.setDnsIPv4(textOf(dns));
    config.setMacAddress(r.integer(0, 1) == 0 ? lower.data() : upper.data());
    config.setUsbTimeout(usbTimeout);
    config.setNetworkTimeout(networkTimeout);
    config.setUsbMaxSpeed(speed);

    CHECK(std::memcmp(&config.network.ipv4, ip.data(), ip.size()) == 0);
    CHECK(config.network.mac == mac);
    for(auto x : {config, Config::fromJson(config.toJson())}) {
        CHECK(x.getIPv4() == textOf(ip));
        CHECK(x.getIPv4Mask() == textOf(mask));
        CHECK(x.getIPv4Gateway() == textOf(gateway));
        CHECK(x.isStaticIPV4() == isStatic);
        CHECK(x.getDnsIPv4() == textOf(dns));
        CHECK(x.getDnsAltIPv4() == (hasSecondDns ? textOf(secondDns) : "0.0.0.0"));
        CHECK(x.getMacAddress() == upper.data());
        CHECK(x.getUsbTimeout() == usbTimeout);
        CHECK(x.getNetworkTimeout() == networkTimeout);
        CHECK(x.getUsbMaxSpeed() == speed);
        CHECK(x.network.ipv6Prefix == 64);
        CHECK(x.toJson()["unknown"] == "kept");
        CHECK(x.toJson() == config.toJson());
    }
}

TEST_CASE("a bootloader config refuses a text that is no MAC address and does not change") {
    const std::string mac = GENERATE("FF:AA:BB:CC:00", "GG:AA:BB:CC:00:11", "FF:AA:BB:CC:00:11x", "FF:AA:BB:CC:00:11:22", "FF-AA-BB-CC-00-11", "x");
    CAPTURE(mac);
    refuses([&](Config& config) { config.setMacAddress(mac); });
}
