#include "../../../helpers/law_test.hpp"

TEST_CASE("DeviceInfo takes a text with a dot as a name and each other text as a device id, and only an IPv4 address selects TCP/IP") {
    const auto [text, protocol] =
        GENERATE(table<std::string, XLinkProtocol_t>({{"192.0.2.7", X_LINK_TCP_IP},
                                                      {"255.255.255.255", X_LINK_TCP_IP},
                                                      {"1.2.1.4", X_LINK_TCP_IP},  // Also a USB path: the name search goes over USB too
                                                      {"256.1.1.1", X_LINK_ANY_PROTOCOL},
                                                      {"01.2.3.4", X_LINK_ANY_PROTOCOL},
                                                      {"1.2.3.04", X_LINK_ANY_PROTOCOL},
                                                      {"1.2.3.4.5", X_LINK_ANY_PROTOCOL},
                                                      {"1.2.3", X_LINK_ANY_PROTOCOL},
                                                      {"2.1.usb", X_LINK_ANY_PROTOCOL},
                                                      {"oak-1.local", X_LINK_ANY_PROTOCOL},
                                                      {"14442C10D13EABCE00", X_LINK_ANY_PROTOCOL},
                                                      {"", X_LINK_ANY_PROTOCOL}}));
    CAPTURE(text);
    const bool isName = text.find('.') != std::string::npos;
    const dai::DeviceInfo info(text);
    CHECK(info.name == (isName ? text : ""));
    CHECK(info.getDeviceId() == (isName ? "" : text));
    CHECK(info.protocol == protocol);
    CHECK(info.state == X_LINK_ANY_STATE);
    CHECK(info.platform == X_LINK_ANY_PLATFORM);
}
