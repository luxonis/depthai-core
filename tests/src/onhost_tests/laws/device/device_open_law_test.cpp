#include "../../../helpers/fake_helpers.hpp"

TEST_CASE("a device opens and closes again and again, with one session and a ping each time") {
    for(auto platform : {X_LINK_RVC4, X_LINK_MYRIAD_X}) {
        FakeCamera camera(platform);
        for(int i = 1; i <= 15; ++i) {
            CAPTURE(i);
            const int before = camera.pings;
            dai::Device device(camera.info());
            CHECK(device.getDeviceId() == camera.id);
            CHECK_FALSE(device.isClosed());
            CHECK(soon([&] { return camera.pings > before; }));
            device.close();
            CHECK(device.isClosed());
            CHECK(camera.sessions == i);
        }
    }
}
