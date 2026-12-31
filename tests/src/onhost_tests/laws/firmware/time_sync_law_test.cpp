#include <XLink/XLink.h>

#include <condition_variable>
#include <ctime>
#include <map>
#include <memory>
#include <mutex>

#include "../../../helpers/law_test.hpp"
#include "Timesync.hpp"

namespace {

using Clock = std::chrono::steady_clock;

int64_t now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
int64_t nanoseconds(const timespec& t) {
    return int64_t{t.tv_sec} * 1000000000 + t.tv_nsec;
}
timespec toTimespec(int64_t ns) {
    const int64_t seconds = ns >= 0 ? ns / 1000000000 : -((999999999 - ns) / 1000000000);
    return {static_cast<time_t>(seconds), static_cast<long>(ns - seconds * 1000000000)};
}

struct Range {
    int64_t low, high, duration;
};

struct HostEnd {
    int64_t clockDifference = 0;
    std::function<std::pair<int, int>(int)> microseconds;

    std::mutex mtx;
    std::condition_variable news;
    bool open = true;
    int64_t sent = 0, stamp = 0, received = 0;
    timespec answer{};
    streamPacketDesc_t packet{};
    std::vector<Range> estimates;
};
std::map<streamId_t, HostEnd*> hosts;

void pass(int microseconds) {
    for(const auto end = Clock::now() + std::chrono::microseconds(microseconds); Clock::now() < end;) std::this_thread::yield();
}

}  // namespace

extern "C" {
streamId_t fakeOpenStream(linkId_t, const char* name, int) {
    return static_cast<streamId_t>(std::atoi(name));
}
XLinkError_t fakeWriteData(streamId_t id, const uint8_t* data, int size) {
    auto& host = *hosts.at(id);
    std::lock_guard<std::mutex> lock(host.mtx);
    if(!host.open || size != sizeof(timespec)) return X_LINK_ERROR;
    timespec sent;
    std::memcpy(&sent, data, sizeof(sent));
    host.sent = nanoseconds(sent);
    return X_LINK_SUCCESS;
}
XLinkError_t fakeReadData(streamId_t id, streamPacketDesc_t** packet) {
    auto& host = *hosts.at(id);
    std::lock_guard<std::mutex> lock(host.mtx);
    if(!host.open) return X_LINK_ERROR;
    const auto delay = host.microseconds(static_cast<int>(host.estimates.size()));
    pass(delay.first);
    host.stamp = now() + host.clockDifference;
    host.answer = toTimespec(host.stamp);
    host.packet.data = reinterpret_cast<uint8_t*>(&host.answer);
    host.packet.length = sizeof(host.answer);
    *packet = &host.packet;
    pass(delay.second);
    host.received = now();
    return X_LINK_SUCCESS;
}
XLinkError_t fakeReleaseData(streamId_t id) {
    auto& host = *hosts.at(id);
    std::lock_guard<std::mutex> lock(host.mtx);
    const int64_t latest = now();
    host.estimates.push_back(
        {host.stamp - latest + (host.received - host.sent) / 2 - 1, host.stamp - host.received + (latest - host.sent) / 2 + 1, latest - host.sent});
    host.news.notify_all();
    return X_LINK_SUCCESS;
}
}

namespace {

struct Camera {
    HostEnd host;
    int samples;
    std::vector<int64_t> offsets;
    std::unique_ptr<Timesync> sync;

    Camera(int id, int samples, int64_t clockDifference, std::function<std::pair<int, int>(int)> microseconds) : samples(samples) {
        host.clockDifference = clockDifference;
        host.microseconds = std::move(microseconds);
        hosts[id] = &host;
        sync = std::make_unique<Timesync>(std::to_string(id));
        sync->setSyncCallback([this](const timespec& offset) {
            std::lock_guard<std::mutex> lock(host.mtx);
            offsets.push_back(nanoseconds(offset));
            host.news.notify_all();
        });
    }
    void unplug() {
        std::lock_guard<std::mutex> lock(host.mtx);
        host.open = false;
    }
    bool wait(size_t rounds) {
        std::unique_lock<std::mutex> lock(host.mtx);
        return host.news.wait_for(lock, std::chrono::seconds(30), [&] { return offsets.size() >= rounds; });
    }
};

struct Cameras {
    std::vector<std::unique_ptr<Camera>> all;
    ~Cameras() {
        unplug();
    }
    void unplug() {
        for(auto& camera : all) camera->unplug();
    }
};

Range around(const std::vector<Range>& estimates, size_t first, size_t count, size_t without) {
    Range r{std::numeric_limits<int64_t>::max(), std::numeric_limits<int64_t>::min(), 0};
    for(size_t i = first; i < first + count; ++i) {
        if(i == without) continue;
        r = {std::min(r.low, estimates[i].low), std::max(r.high, estimates[i].high), std::max(r.duration, estimates[i].duration)};
    }
    return r;
}

}  // namespace

TEST_CASE("The clock offset of the camera lies between the estimates of the last exchanges, without the slow one") {
    constexpr int SLOW_MICROSECONDS = 100000;
    constexpr size_t NONE = 999;
    Cameras cameras;
    std::vector<size_t> slow;
    for(int id = 0; id < 32; ++id) {
        auto r = std::make_shared<Rand>(id);
        const int64_t difference = static_cast<int64_t>(r->real(-40, 40) * 86400e9) + r->integer(0, 999999999);
        const int samples = 2 + id % 2;
        slow.push_back(id % 4 == 1 ? r->integer(1, samples) : NONE);
        const bool slowAnswer = id % 8 == 1;
        cameras.all.push_back(std::make_unique<Camera>(id, samples, difference, [r, slowExchange = slow.back(), slowAnswer](int exchange) {
            int up = (exchange % 2 ? 300 : 0) + r->integer(0, 100), down = r->integer(0, 100);
            if(static_cast<size_t>(exchange) == slowExchange) (slowAnswer ? down : up) += SLOW_MICROSECONDS;
            return std::make_pair(up, down);
        }));
    }
    for(auto& c : cameras.all) c->sync->startSync(std::chrono::milliseconds(1), c->samples, true);
    for(auto& c : cameras.all) {
        REQUIRE(c->wait(1));
        c->sync->startSyncWait(std::chrono::milliseconds(1), c->samples, true);
    }
    for(size_t id = 0; id < cameras.all.size(); ++id) {
        auto& c = *cameras.all[id];
        REQUIRE(c.wait(2));
        std::lock_guard<std::mutex> lock(c.host.mtx);
        CAPTURE(id, c.samples, slow[id], c.host.clockDifference);
        REQUIRE(c.host.estimates.size() >= size_t(1 + c.samples));
        const Range first = c.host.estimates[0], later = around(c.host.estimates, 1, c.samples, slow[id]);
        CHECK(c.offsets[0] >= first.low);
        CHECK(c.offsets[0] <= first.high);
        if(slow[id] != NONE && later.duration > SLOW_MICROSECONDS * 1000 / 4) continue;
        CHECK(c.offsets[1] >= later.low);
        CHECK(c.offsets[1] <= later.high);
    }
    cameras.unplug();
    auto& first = *cameras.all[0];
    first.sync.reset();
    CHECK(nanoseconds(Timesync::getDefaultSynchronizedOffset()) == first.offsets.back());
}
