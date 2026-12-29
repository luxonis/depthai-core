#include "../../../helpers/fake_helpers.hpp"

TEST_CASE("a device opens and closes again and again, with one session and one first ping each time") {
    for(auto platform : {X_LINK_RVC4, X_LINK_MYRIAD_X}) {
        FakeCamera camera(platform);
        for(int i = 1; i <= 15; ++i) {
            CAPTURE(i);
            dai::Device device(camera.info());
            CHECK(device.getDeviceId() == camera.id);
            CHECK_FALSE(device.isClosed());
            CHECK(soon([&] { return camera.pings >= i; }));
            CHECK(camera.pings == i);
            device.close();
            CHECK(device.isClosed());
            CHECK(camera.sessions == i);
        }
    }
}
