#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <map>
#include <set>
#include <vector>

#include "depthai/pipeline/datatype/IMUData.hpp"
#include "utility/ImuPacketAssembler.hpp"

using dai::utility::ImuPacketAssembler;
using Report = ImuPacketAssembler::Report;

namespace {

template <typename T>
T sample(int32_t sequence, int64_t timeUs) {
    T report;
    report.sequence = sequence;
    report.tsDevice.sec = timeUs / 1000000;
    report.tsDevice.nsec = (timeUs % 1000000) * 1000;
    report.timestamp = report.tsDevice;
    return report;
}

// Feeds samples to an assembler and keeps the packets that it completes
struct Collector {
    ImuPacketAssembler assembler;
    std::vector<dai::IMUPacket> packets;

    template <typename T>
    void add(int32_t sequence, int64_t timeUs = 0) {
        assembler.add(sample<T>(sequence, timeUs), [this](const dai::IMUPacket& packet) { packets.push_back(packet); });
    }
    void accel(int32_t sequence, int64_t timeUs = 0) {
        add<dai::IMUReportAccelerometer>(sequence, timeUs);
    }
    void gyro(int32_t sequence, int64_t timeUs = 0) {
        add<dai::IMUReportGyroscope>(sequence, timeUs);
    }
    void mag(int32_t sequence, int64_t timeUs = 0) {
        add<dai::IMUReportMagneticField>(sequence, timeUs);
    }
    void rotation(int32_t sequence, int64_t timeUs = 0) {
        add<dai::IMUReportRotationVectorWAcc>(sequence, timeUs);
    }

    std::vector<int32_t> accelSequences() const {
        std::vector<int32_t> result;
        for(const auto& p : packets) result.push_back(p.acceleroMeter.sequence);
        return result;
    }
    std::vector<int32_t> gyroSequences() const {
        std::vector<int32_t> result;
        for(const auto& p : packets) result.push_back(p.gyroscope.sequence);
        return result;
    }
};

using Sequences = std::vector<int32_t>;

}  // namespace

TEST_CASE("Reports with one rate give one packet with a new sample of each report") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 100);
    c.assembler.enable(Report::GYROSCOPE, 100);

    for(int i = 1; i <= 4; i++) {
        c.accel(i);
        CHECK(c.packets.size() == static_cast<size_t>(i - 1));
        c.gyro(i);
        CHECK(c.packets.size() == static_cast<size_t>(i));
    }
    CHECK(c.accelSequences() == Sequences{1, 2, 3, 4});
    CHECK(c.gyroSequences() == Sequences{1, 2, 3, 4});
}

TEST_CASE("A faster accelerometer gives a packet for each of its samples, the slower gyroscope repeats its last sample") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 400);
    c.assembler.enable(Report::GYROSCOPE, 100);

    c.gyro(1);
    for(int a = 1; a <= 4; a++) c.accel(a);
    c.gyro(2);
    for(int a = 5; a <= 8; a++) c.accel(a);

    CHECK(c.accelSequences() == Sequences{1, 2, 3, 4, 5, 6, 7, 8});
    CHECK(c.gyroSequences() == Sequences{1, 1, 1, 1, 2, 2, 2, 2});
}

TEST_CASE("A faster gyroscope gives a packet for each of its samples, the slower accelerometer repeats its last sample") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 100);
    c.assembler.enable(Report::GYROSCOPE, 400);

    c.accel(1);
    for(int g = 1; g <= 4; g++) c.gyro(g);
    c.accel(2);
    for(int g = 5; g <= 8; g++) c.gyro(g);

    CHECK(c.gyroSequences() == Sequences{1, 2, 3, 4, 5, 6, 7, 8});
    CHECK(c.accelSequences() == Sequences{1, 1, 1, 1, 2, 2, 2, 2});
}

TEST_CASE("The packet has the repeated report with its sequence number, timestamps and values unchanged") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 400);
    c.assembler.enable(Report::GYROSCOPE, 100);

    auto gyro = sample<dai::IMUReportGyroscope>(7, 1000);
    gyro.x = 0.5f;
    gyro.y = -0.25f;
    gyro.z = 2.0f;
    c.assembler.add(gyro, [&](const dai::IMUPacket& p) { c.packets.push_back(p); });
    c.accel(1, 1100);
    c.accel(2, 3600);

    REQUIRE(c.packets.size() == 2);
    for(const auto& p : c.packets) {
        CHECK(p.gyroscope.sequence == 7);
        CHECK(p.gyroscope.tsDevice.get() == gyro.tsDevice.get());
        CHECK(p.gyroscope.timestamp.get() == gyro.timestamp.get());
        CHECK(p.gyroscope.x == 0.5f);
        CHECK(p.gyroscope.y == -0.25f);
        CHECK(p.gyroscope.z == 2.0f);
    }
    CHECK(c.packets[0].acceleroMeter.tsDevice.get() < c.packets[1].acceleroMeter.tsDevice.get());
}

TEST_CASE("No packet is complete before each enabled report has its first sample") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 400);
    c.assembler.enable(Report::GYROSCOPE, 100);

    // The accelerometer starts first: its samples replace each other until the gyroscope starts
    c.accel(1);
    c.accel(2);
    c.accel(3);
    CHECK(c.packets.empty());

    c.gyro(1);
    REQUIRE(c.packets.size() == 1);
    CHECK(c.packets[0].acceleroMeter.sequence == 3);
    CHECK(c.packets[0].gyroscope.sequence == 1);
}

TEST_CASE("A slower report that runs faster than its rate loses no sample") {
    // The sensor rounds the rates: the gyroscope gives two samples between two accelerometer samples
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 400);
    c.assembler.enable(Report::GYROSCOPE, 100);

    c.gyro(1);
    c.accel(1);
    c.gyro(2);
    c.gyro(3);  // gyroscope 2 was not in a complete packet: that packet is complete first
    c.accel(2);

    CHECK(c.gyroSequences() == Sequences{1, 2, 3});
    CHECK(c.accelSequences() == Sequences{1, 1, 2});
}

TEST_CASE("Reports with one rate lose no sample when one of them gives two samples in a row") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 200);
    c.assembler.enable(Report::GYROSCOPE, 200);

    c.accel(1);
    c.gyro(1);
    c.accel(2);
    c.accel(3);  // accelerometer 2 is in a packet with gyroscope 1
    c.gyro(2);

    CHECK(c.accelSequences() == Sequences{1, 2, 3});
    CHECK(c.gyroSequences() == Sequences{1, 1, 2});
}

TEST_CASE("Reports with one rate that arrive in bursts lose no sample") {
    // A reader that falls behind gets several samples of one report at once: each burst sample needs its own packet
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 200);
    c.assembler.enable(Report::GYROSCOPE, 200);

    c.accel(1);
    c.gyro(1);
    for(int i = 2; i <= 5; i++) c.accel(i);
    for(int i = 2; i <= 5; i++) c.gyro(i);

    CHECK(c.accelSequences() == Sequences{1, 2, 3, 4, 5, 5, 5});
    CHECK(c.gyroSequences() == Sequences{1, 1, 1, 1, 2, 3, 4});
    CHECK(c.assembler.packet().gyroscope.sequence == 5);  // Waits for the next accelerometer sample
}

TEST_CASE("Several reports with the highest rate complete the packet together") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 400);
    c.assembler.enable(Report::GYROSCOPE, 400);
    c.assembler.enable(Report::MAGNETOMETER, 100);

    c.mag(1);
    for(int i = 1; i <= 4; i++) {
        c.accel(i);
        c.gyro(i);
    }
    c.mag(2);
    c.gyro(5);
    c.accel(5);

    REQUIRE(c.packets.size() == 5);
    CHECK(c.accelSequences() == Sequences{1, 2, 3, 4, 5});
    CHECK(c.gyroSequences() == Sequences{1, 2, 3, 4, 5});
    std::vector<int32_t> magSequences;
    for(const auto& p : c.packets) magSequences.push_back(p.magneticField.sequence);
    CHECK(magSequences == Sequences{1, 1, 1, 1, 2});
}

TEST_CASE("Reports with rates within a factor of two complete the packet together") {
    // The sensor rounds 480 Hz and 400 Hz to one rate: one packet for each pair, without repeated samples
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 480);
    c.assembler.enable(Report::GYROSCOPE, 400);

    c.accel(1);
    c.gyro(1);
    c.gyro(2);
    c.accel(2);
    c.accel(3);
    c.gyro(3);

    CHECK(c.accelSequences() == Sequences{1, 2, 3});
    CHECK(c.gyroSequences() == Sequences{1, 2, 3});
}

TEST_CASE("A report with half the highest rate or less does not hold back the packets of the faster one") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 200);
    c.assembler.enable(Report::GYROSCOPE, 100);

    c.gyro(1);
    c.accel(1);
    c.accel(2);
    CHECK(c.accelSequences() == Sequences{1, 2});
    CHECK(c.gyroSequences() == Sequences{1, 1});
}

TEST_CASE("One report gives a packet for each sample") {
    Collector c;
    c.assembler.enable(Report::ROTATION_VECTOR, 100);
    for(int i = 1; i <= 3; i++) c.rotation(i);
    REQUIRE(c.packets.size() == 3);
    for(int i = 0; i < 3; i++) CHECK(c.packets[i].rotationVector.sequence == i + 1);
}

TEST_CASE("The sample of a report that is not enabled is kept, but does not complete a packet") {
    Collector c;
    c.assembler.enable(Report::GYROSCOPE, 100);
    c.accel(9);
    CHECK(c.packets.empty());
    c.gyro(1);
    REQUIRE(c.packets.size() == 1);
    CHECK(c.packets[0].acceleroMeter.sequence == 9);
    CHECK_FALSE(c.assembler.isEnabled(Report::ACCELEROMETER));
    CHECK(c.assembler.isEnabled(Report::GYROSCOPE));
    CHECK(c.assembler.rateHz(Report::ACCELEROMETER) == 0);
    CHECK(c.assembler.rateHz(Report::GYROSCOPE) == 100);
}

TEST_CASE("Enabling a report again replaces its rate") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 400);
    c.assembler.enable(Report::GYROSCOPE, 200);
    c.assembler.enable(Report::ACCELEROMETER, 100);
    CHECK(c.assembler.rateHz(Report::ACCELEROMETER) == 100);

    // The gyroscope is now the fastest report: each of its samples completes a packet
    c.accel(1);
    c.gyro(1);
    c.gyro(2);
    CHECK(c.gyroSequences() == Sequences{1, 2});
    CHECK(c.accelSequences() == Sequences{1, 1});
}

TEST_CASE("clear() forgets the reports and the samples") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 100);
    c.assembler.enable(Report::GYROSCOPE, 100);
    c.accel(1);
    c.assembler.clear();
    CHECK_FALSE(c.assembler.isEnabled(Report::ACCELEROMETER));
    CHECK(c.assembler.packet().acceleroMeter.sequence == 0);

    c.assembler.enable(Report::GYROSCOPE, 100);
    c.gyro(1);
    REQUIRE(c.packets.size() == 1);
    CHECK(c.packets[0].acceleroMeter.sequence == 0);
}

TEST_CASE("A report that delivers nothing holds the packets back for 2 s, then they go on without it") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 100);
    c.assembler.enable(Report::GYROSCOPE, 100);

    for(int i = 1; i < 200; i++) c.accel(i);
    CHECK(c.packets.empty());
    CHECK_FALSE(c.assembler.isAbsent(Report::GYROSCOPE));

    c.accel(200);  // 2 s of accelerometer samples without a gyroscope sample
    CHECK(c.assembler.isAbsent(Report::GYROSCOPE));
    CHECK_FALSE(c.assembler.isAbsent(Report::ACCELEROMETER));
    c.accel(201);
    CHECK(c.accelSequences() == Sequences{200, 201});
    CHECK(c.gyroSequences() == Sequences{0, 0});

    // Its first sample brings it back into the packets
    c.gyro(1);
    CHECK_FALSE(c.assembler.isAbsent(Report::GYROSCOPE));
    c.accel(202);
    CHECK(c.accelSequences() == Sequences{200, 201, 202});
    CHECK(c.gyroSequences() == Sequences{0, 0, 1});
}

TEST_CASE("A faster report that delivers nothing does not stop the slower ones") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 100);
    c.assembler.enable(Report::ROTATION_VECTOR, 400);  // RVC4 streams no rotation vector above 200 Hz

    for(int i = 1; i <= 200; i++) c.accel(i);
    CHECK(c.assembler.isAbsent(Report::ROTATION_VECTOR));
    CHECK(c.accelSequences() == Sequences{200});
    for(int i = 201; i <= 203; i++) c.accel(i);
    CHECK(c.accelSequences() == Sequences{200, 201, 202, 203});
}

TEST_CASE("With unknown rates, a report that delivers nothing is absent after 8 samples of another") {
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 0);
    c.assembler.enable(Report::GYROSCOPE, 0);
    for(int i = 1; i <= 7; i++) c.accel(i);
    CHECK(c.packets.empty());
    c.accel(8);
    CHECK(c.assembler.isAbsent(Report::GYROSCOPE));
    CHECK(c.accelSequences() == Sequences{8});
}

TEST_CASE("Each report keeps its rate over a long run with timing jitter") {
    struct Stream {
        Report report;
        uint32_t requestedHz;
        uint32_t deliveredHz;  // The sensor rounds the requested rate
        int64_t phaseUs;
    };
    // Requested and delivered rates of the accelerometer, gyroscope and magnetometer (0: not enabled), and the most that a
    // sample can arrive late, in percent of its period
    const auto [accelRequested, gyroRequested, magRequested, accelDelivered, gyroDelivered, magDelivered, jitterPercent] =
        GENERATE(table<uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, int>({
            {400, 100, 0, 400, 100, 0, 40},
            {100, 400, 0, 100, 400, 0, 40},
            {480, 400, 0, 480, 400, 0, 40},
            {480, 400, 0, 457, 457, 0, 40},  // RVC4: both rates round to one
            {400, 400, 0, 509, 400, 0, 40},  // BNO08x: the accelerometer rounds up, the gyroscope does not
            {200, 200, 0, 200, 200, 0, 40},
            {400, 400, 100, 400, 400, 100, 40},
            {500, 125, 50, 500, 125, 50, 40},
            {50, 50, 50, 57, 57, 50, 0},  // RVC4: the accelerometer and gyroscope round up, the magnetometer does not
            {50, 50, 50, 57, 57, 50, 40},
        }));
    CAPTURE(accelRequested, gyroRequested, magRequested, accelDelivered, gyroDelivered, magDelivered, jitterPercent);

    std::vector<Stream> streams = {{Report::ACCELEROMETER, accelRequested, accelDelivered, 130}, {Report::GYROSCOPE, gyroRequested, gyroDelivered, 70}};
    if(magRequested) streams.push_back({Report::MAGNETOMETER, magRequested, magDelivered, 1000});

    struct Event {
        int64_t arrivalUs;
        Report report;
        int32_t sequence;
        int64_t timeUs;
    };
    std::vector<Event> events;
    uint32_t seed = 12345;
    auto nextRandom = [&seed]() {
        seed = seed * 1103515245u + 12345u;
        return (seed >> 16) & 0x7fff;
    };
    const int64_t durationUs = 2000000;
    for(const auto& s : streams) {
        const int64_t periodUs = 1000000 / s.deliveredHz;
        int32_t sequence = 0;
        for(int64_t t = s.phaseUs; t < durationUs; t += periodUs) {
            const int64_t jitterUs = jitterPercent ? static_cast<int64_t>(nextRandom() % (jitterPercent * 10)) * periodUs / 1000 : 0;
            events.push_back({t + jitterUs, s.report, ++sequence, t});
        }
    }
    std::stable_sort(events.begin(), events.end(), [](const Event& a, const Event& b) { return a.arrivalUs < b.arrivalUs; });

    Collector c;
    for(const auto& s : streams) c.assembler.enable(s.report, s.requestedHz);
    std::map<Report, int32_t> lastSequence;
    for(const auto& e : events) {
        switch(e.report) {
            case Report::ACCELEROMETER:
                c.accel(e.sequence, e.timeUs);
                break;
            case Report::GYROSCOPE:
                c.gyro(e.sequence, e.timeUs);
                break;
            case Report::MAGNETOMETER:
                c.mag(e.sequence, e.timeUs);
                break;
            case Report::ROTATION_VECTOR:
                c.rotation(e.sequence, e.timeUs);
                break;
        }
        lastSequence[e.report] = e.sequence;
    }
    REQUIRE_FALSE(c.packets.empty());

    auto sequencesOf = [&](Report r) {
        std::vector<int32_t> result;
        for(const auto& p : c.packets) {
            switch(r) {
                case Report::ACCELEROMETER:
                    result.push_back(p.acceleroMeter.sequence);
                    break;
                case Report::GYROSCOPE:
                    result.push_back(p.gyroscope.sequence);
                    break;
                case Report::MAGNETOMETER:
                    result.push_back(p.magneticField.sequence);
                    break;
                case Report::ROTATION_VECTOR:
                    result.push_back(p.rotationVector.sequence);
                    break;
            }
        }
        return result;
    };
    uint32_t maxDelivered = 0;
    for(const auto& s : streams) maxDelivered = std::max(maxDelivered, s.deliveredHz);
    for(const auto& s : streams) {
        CAPTURE(static_cast<int>(s.report));
        const auto seq = sequencesOf(s.report);
        CHECK(std::is_sorted(seq.begin(), seq.end()));
        const std::set<int32_t> distinct(seq.begin(), seq.end());
        // From the first packet on, each sample is in a packet: no gaps
        CHECK(static_cast<int32_t>(distinct.size()) == *distinct.rbegin() - *distinct.begin() + 1);
        // The last sample is at most the one that is still waiting for a complete packet
        CHECK(*distinct.rbegin() >= lastSequence[s.report] - 1);
        // Each report keeps its rate: about 2 s of samples
        CHECK(distinct.size() >= static_cast<size_t>(s.deliveredHz * 2 * 0.95));
    }
    // About one packet for each sample of the fastest report
    CHECK(c.packets.size() >= static_cast<size_t>(maxDelivered * 2 * 0.95));
    CHECK(c.packets.size() <= static_cast<size_t>(maxDelivered * 2 * 1.05));
}

TEST_CASE("After the first samples, a report that the sensor delivers slower does not delay the packets of the faster ones") {
    // All requested at 50 Hz; the sensor delivers the accelerometer and gyroscope at 57 Hz, the magnetometer at 50 Hz
    Collector c;
    c.assembler.enable(Report::ACCELEROMETER, 50);
    c.assembler.enable(Report::GYROSCOPE, 50);
    c.assembler.enable(Report::MAGNETOMETER, 50);

    const int64_t fastPeriodUs = 17500;
    const int64_t slowPeriodUs = 20000;
    int32_t fast = 0;
    int32_t slow = 0;
    int checkedPairs = 0;
    for(int64_t nextFastUs = 0, nextSlowUs = 1000; nextFastUs < 2000000;) {
        if(nextSlowUs < nextFastUs) {
            c.mag(++slow, nextSlowUs);
            nextSlowUs += slowPeriodUs;
            continue;
        }
        ++fast;
        c.accel(fast, nextFastUs);
        const size_t packetsBefore = c.packets.size();
        c.gyro(fast, nextFastUs);
        if(nextFastUs > 1000000) {
            // The gyroscope sample completes the packet with its accelerometer sample at once, without waiting for the magnetometer
            REQUIRE(c.packets.size() == packetsBefore + 1);
            CHECK(c.packets.back().acceleroMeter.sequence == fast);
            CHECK(c.packets.back().gyroscope.sequence == fast);
            checkedPairs++;
        }
        nextFastUs += fastPeriodUs;
    }
    CHECK(checkedPairs > 50);
}
