#include <fcntl.h>

#include "../../../helpers/fake_helpers.hpp"
#include "depthai/log/LogLevel.hpp"

static dai::LogMessage logMessage(Rand& r, int n) {
    dai::LogMessage m;
    m.nodeIdName = "Node(" + std::to_string(r.integer(0, 9)) + ")", m.level = dai::LogLevel(r.integer(0, 6)), m.payload = std::to_string(n) + text(r);
    m.time.sec = r.g(), m.time.nsec = r.integer(0, 999999999), m.colorRangeStart = r.integer(0, 9), m.colorRangeEnd = r.integer(0, 9);
    return m;
}

TEST_CASE("each log message of the device comes to each callback one time and in order, until the callback is removed") {
    FakeCamera camera;
    dai::Device device(camera.info());
    Rand r(1);
    std::mutex mutex;
    std::map<int, std::vector<Json>> got, expected;
    int n = 0;
    const auto add = [&] {
        const auto id = std::make_shared<int>();
        std::lock_guard<std::mutex> lock(mutex);
        *id = device.addLogCallback([&, id](const dai::LogMessage& m) {
            std::lock_guard<std::mutex> inner(mutex);
            got[*id].push_back(m);
        });
        REQUIRE(expected.count(*id) == 0);
        got[*id] = expected[*id] = {};
        return *id;
    };
    const int first = add();  // Stays: tells when the messages have arrived
    std::set<int> active = {first};
    device.setLogOutputLevel(dai::LogLevel::OFF);
    for(int step = 0; step < 60; ++step) {
        CAPTURE(step);
        const int form = r.integer(0, 5);
        if(form == 0 && active.size() < 4) active.insert(add());
        if(form == 1) {
            const int id = r.integer(0, static_cast<int>(expected.size()));
            if(id != first) CHECK(device.removeLogCallback(id) == (active.erase(id) == 1));
        }
        if(form < 2) continue;
        std::vector<dai::LogMessage> packet(static_cast<size_t>(r.integer(1, 4)));
        for(auto& m : packet) {
            m = logMessage(r, n++);
            for(int id : active) expected[id].push_back(m);
        }
        camera.sendLogs(packet);
        CHECK(soon([&] {
            std::lock_guard<std::mutex> lock(mutex);
            return std::all_of(active.begin(), active.end(), [&](int id) { return got[id].size() >= expected[id].size(); });
        }));
    }
    camera.send(dai::device::XLINK_CHANNEL_LOG, bytes(r, 40));  // A bad packet ends no other thread of the device
    CHECK(device.getDeviceId() == camera.id);
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(got == expected);
}

TEST_CASE("the device prints the messages that have at least the output level") {
    FakeCamera camera;
    dai::Device device(camera.info());
    std::atomic<int> done{0};
    device.addLogCallback([&](const dai::LogMessage&) { ++done; });
    const std::vector<dai::LogLevel> levels = {
        dai::LogLevel::TRACE, dai::LogLevel::DEBUG, dai::LogLevel::INFO, dai::LogLevel::WARN, dai::LogLevel::ERR, dai::LogLevel::CRITICAL};
    int sent = 0;
    for(auto output : {dai::LogLevel::DEBUG, dai::LogLevel::WARN, dai::LogLevel::CRITICAL, dai::LogLevel::OFF}) {
        device.setLogOutputLevel(output);
        CHECK(device.getLogOutputLevel() == output);
        const auto path = std::filesystem::temp_directory_path() / ("fake_log_" + camera.id);  // The messages go to the standard output
        fflush(stdout);
        const int saved = dup(1), file = ::open(path.c_str(), O_CREAT | O_TRUNC | O_WRONLY, 0600);
        dup2(file, 1);
        std::vector<dai::LogMessage> messages;
        for(auto level : levels) {
            dai::LogMessage m;
            m.nodeIdName = "Node", m.level = level, m.payload = "payload" + std::to_string(static_cast<int>(level)), m.time.sec = 1, m.time.nsec = 0;
            messages.push_back(m);
        }
        camera.sendLogs(messages);
        const bool all = soon([&] { return done == sent + static_cast<int>(levels.size()); });
        fflush(stdout);
        dup2(saved, 1), close(saved), close(file);
        REQUIRE(all);
        sent = done;
        std::ifstream f(path);
        const std::string printed{std::istreambuf_iterator<char>(f), {}};
        std::filesystem::remove(path);
        for(auto level : levels) {
            CAPTURE(int(output), int(level), printed);
            CHECK((printed.find("payload" + std::to_string(int(level))) != std::string::npos) == (level >= output));
        }
    }
}

// The camera sends an empty packet of the size of the time, the host answers with its time when it read the packet.
// Offset of the clocks = host time - device time in the middle of the round trip, so its error is at most half of the round trip.
TEST_CASE("the time synchronization finds the offset of the clocks within half of the round trip") {
    FakeCamera camera;
    dai::Device device(camera.info());
    struct Time {
        uint64_t seconds, nanoseconds;
    };
    Rand r(2);
    for(int n = 0; n < 40; ++n) {
        const int64_t offset = static_cast<int64_t>(r.real(-1e15, 1e15));
        camera.clockOffsetNs = offset;
        const auto deviceTime = [&] { return std::chrono::steady_clock::now().time_since_epoch().count() + offset; };
        const auto start = deviceTime();
        REQUIRE(camera.send(dai::device::XLINK_CHANNEL_TIMESYNC, std::vector<uint8_t>(sizeof(Time))));
        const auto answer = camera.receive(dai::device::XLINK_CHANNEL_TIMESYNC);
        const auto end = deviceTime();
        REQUIRE(answer);
        REQUIRE(answer->size() == sizeof(Time));
        Time t;
        std::memcpy(&t, answer->data(), sizeof(t));
        CHECK(t.nanoseconds < 1000000000);
        const int64_t measured = static_cast<int64_t>(t.seconds * 1000000000 + t.nanoseconds) - (start + end) / 2;
        CHECK(std::abs(measured + offset) <= (end - start) / 2 + 1);  // 1 ns: the integer division
    }
}

TEST_CASE("streams carry each packet in order with the same bytes, in the two directions, also with a time limit") {
    FakeCamera camera;
    dai::Device device(camera.info());
    dai::XLinkStream stream(device.getConnection(), "law", 6 << 20);
    CHECK(stream.getStreamName() == "law");
    Rand r(4);
    const auto profile = device.getProfilingData();
    size_t written = 0, writtenInTwo = 0, read = 0;
    for(int n = 0; n < 60; ++n) {
        const size_t size = n == 0 ? 1 : n == 1 ? 5 << 20 : static_cast<size_t>(r.integer(1, 100000));
        const auto a = bytes(r, size), b = bytes(r, static_cast<size_t>(r.integer(1, 300)));
        const int form = r.integer(1, 4);
        CAPTURE(n, size, form);
        if(form == 2) stream.write(a);
        if(form == 1) stream.write(a.data(), a.size());
        if(form == 3) stream.write(a, b);
        if(form == 4) {
            const size_t part = static_cast<size_t>(r.integer(static_cast<int>(size / 7) + 1, static_cast<int>(size) + 1));
            stream.writeSplit(a.data(), a.size(), part);
            std::vector<uint8_t> all;
            while(all.size() < a.size()) {
                const auto p = *camera.receive("law");
                CHECK(p.size() == std::min(part, a.size() - all.size()));
                all.insert(all.end(), p.begin(), p.end());
            }
            CHECK((all == a));
        }
        auto sent = a;
        if(form == 3) sent.insert(sent.end(), b.begin(), b.end());
        if(form < 4) CHECK((*camera.receive("law") == sent));
        (form == 3 ? writtenInTwo : written) += sent.size();

        REQUIRE(camera.send("law", a));
        read += a.size();
        std::vector<uint8_t> got;
        long fd = -1;
        XLinkTimespec time = {1, 0};
        const int how = r.integer(0, 6);
        if(how == 0) got = stream.read();
        if(how == 1) stream.read(got);
        if(how == 2) CHECK(stream.read(got, 2000ms));
        if(how == 3) got = stream.read(2000ms);
        if(how == 4) stream.read(got, fd);
        if(how == 5) time = {}, got = stream.read(time);
        if(how == 6) {
            const auto packet = stream.readMove();
            got.assign(packet.data, packet.data + packet.length);
        }
        CHECK((got == a));
        CHECK(fd == -1);
        CHECK(time.tv_sec > 0);
    }
    std::vector<uint8_t> none;
    const auto start = std::chrono::steady_clock::now();
    CHECK_FALSE(stream.read(none, 50ms));
    CHECK_THROWS_AS(stream.read(50ms), dai::XLinkReadError);
    CHECK(std::chrono::steady_clock::now() - start >= 100ms);
    const auto now = device.getProfilingData();
    CHECK(now.numBytesWritten - profile.numBytesWritten >= int64_t(written));
    CHECK(now.numBytesWritten - profile.numBytesWritten < int64_t(written + writtenInTwo) + 10000);  // The watchdog and the time packets
    CHECK(now.numBytesRead - profile.numBytesRead >= int64_t(read));
    CHECK(now.numBytesRead - profile.numBytesRead < int64_t(read) + 10000);
    CHECK_THROWS_AS(dai::XLinkStream(device.getConnection(), "", 1), std::invalid_argument);
    CHECK_THROWS_AS(dai::XLinkStream(nullptr, "x", 1), std::invalid_argument);

    dai::XLinkStream moved(std::move(stream));
    CHECK(moved.getStreamName() == "law");
    dai::XLinkStream other(device.getConnection(), "other", 100);
    other = std::move(moved);
    other.write(bytes(r, 9));
    CHECK(camera.receive("law")->size() == 9);
    device.close();
    CHECK_THROWS_AS(other.write(bytes(r, 9)), dai::XLinkWriteError);
    CHECK_THROWS_AS(other.write(bytes(r, 9), 10ms), dai::XLinkWriteError);
    CHECK_THROWS_AS(other.read(), dai::XLinkReadError);
    CHECK_THROWS_AS(other.read(none, 10ms), dai::XLinkReadError);
    CHECK_THROWS_AS(other.readMove(), dai::XLinkReadError);
}

TEST_CASE("one write with a time limit", "[.]") {
    FakeCamera camera;
    dai::Device device(camera.info());
    dai::XLinkStream stream(device.getConnection(), "law", 1000);
    const std::vector<uint8_t> data(10, 7);
    CHECK(stream.write(data, 2000ms));
    CHECK((*camera.receive("law") == data));  // A stream closes only after the device has read the data
}

// In a new process: the write leaves an event in the queue of XLink that points to memory of the caller
TEST_CASE("a write with a time limit succeeds when the device reads") {
    inNewProcesses({{"one write with a time limit", {""}}});
}

TEST_CASE("a device opens and closes again", "[.]") {
    FakeCamera camera;
    dai::Device device(camera.info());
    CHECK(device.getDeviceId() == camera.id);
}

TEST_CASE("a time limit for the write of the remote calls does not change a device that answers") {
    inNewProcesses({{"a device opens and closes again", {"DEPTHAI_RPC_WRITE_TIMEOUT=2000"}}});
}
