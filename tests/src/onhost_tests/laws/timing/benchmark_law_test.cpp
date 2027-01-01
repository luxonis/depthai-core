#include "../../../helpers/law_test.hpp"
using namespace std::chrono;

namespace {
constexpr int AGE_STEP = 1000;

template <typename Base>
struct WithDeviceClock : Base {
    bool runOnHost() const override {
        return true;
    }
};
template <typename Base>
std::shared_ptr<Base> add(dai::Pipeline& p, bool deviceClock) {
    if(deviceClock) {
        const auto node = std::make_shared<WithDeviceClock<Base>>();
        p.add(node);
        return node;
    }
    const auto node = p.create<Base>();
    node->setRunOnHost(true);
    return node;
}

struct Measured {
    std::vector<std::shared_ptr<dai::BenchmarkReport>> reports;
    std::vector<steady_clock::time_point> before, after;
};
Measured measure(int n, int messages, bool latencies, bool deviceClock) {
    HostPipeline p;
    const auto node = add<dai::node::BenchmarkIn>(p, deviceClock);
    node->sendReportEveryNMessages(static_cast<uint32_t>(n));
    node->measureIndividualLatencies(latencies);
    node->logReportsAsWarnings(false);
    const auto passthrough = node->passthrough.createOutputQueue(1, true);
    const auto reports = node->report.createOutputQueue(static_cast<unsigned>(messages), true);
    p.start();
    Measured m;
    for(int i = 0; i < messages; ++i) {
        const auto message = numbered(i);
        const auto stamp = steady_clock::now() - seconds(AGE_STEP * i);
        deviceClock ? message->setTimestampDevice(stamp) : message->setTimestamp(stamp);
        m.before.push_back(steady_clock::now());
        node->input.send(message);
        bool timedOut = false;
        REQUIRE(passthrough->get<dai::Buffer>(seconds(20), timedOut) == message);
        m.after.push_back(steady_clock::now());
    }
    m.reports = reports->tryGetAll<dai::BenchmarkReport>();
    return m;
}
}  // namespace

TEST_CASE("each report of BenchmarkIn has the latencies, the time and the rate of N messages one after the other") {
    const int n = GENERATE(1, 2, 3, 10, 50);
    const bool deviceClock = GENERATE(false, true);
    CAPTURE(n, deviceClock);
    const auto measured = measure(n, 3 * n + 3, true, deviceClock);
    REQUIRE(measured.reports.size() >= 2);
    int last = -1;
    for(const auto& report : measured.reports) {
        CHECK(report->numMessagesReceived == static_cast<float>(n));
        REQUIRE(report->latencies.size() == static_cast<size_t>(n));
        const auto id = [&](int i) { return static_cast<int>(std::lround(report->latencies[static_cast<size_t>(i)] / AGE_STEP)); };
        const int first = id(0);
        REQUIRE(first > last);
        for(int i = 1; i < n; ++i) CHECK(id(i) == first + i);
        last = id(n - 1);
        double sum = 0;
        for(const float s : report->latencies) sum += s;
        CHECK(report->averageLatency == Catch::Approx(sum / n).epsilon(1.2e-7 * (n + 1)));

        const auto start = static_cast<size_t>(first), stop = start + static_cast<size_t>(n);
        REQUIRE(stop < measured.after.size());
        CHECK(report->timeTotal >= duration<double>(measured.before[stop] - measured.after[start]).count() - 1e-6);
        CHECK(report->timeTotal <= duration<double>(measured.after[stop] - measured.before[start]).count() + 1e-6);
        CHECK(report->fps * report->timeTotal == Catch::Approx(n).epsilon(3 * 1.2e-7));
    }
    const auto withoutLatencies = measure(n, 2 * n + 2, false, deviceClock).reports;
    REQUIRE(withoutLatencies.size() >= 2);
    for(const auto& report : withoutLatencies) CHECK(report->latencies.empty());
}

TEST_CASE("BenchmarkOut repeats its message N times, not faster than its frame rate, and each picture gets a new time stamp") {
    constexpr int COUNT = 5;
    const float fps = GENERATE(-1.0f, 100.0f);
    const bool deviceClock = GENERATE(false, true), picture = GENERATE(true, false);
    CAPTURE(fps, deviceClock, picture);
    Rand r(1);
    const std::shared_ptr<dai::Buffer> message = picture ? frameOf(randomImage(r, 33, 7)) : numbered(0);
    message->setSequenceNum(7);
    const auto start = steady_clock::now();
    message->setTimestamp(start - hours(1));
    message->setTimestampDevice(start - hours(1));

    HostPipeline p;
    const auto node = add<dai::node::BenchmarkOut>(p, deviceClock);
    node->setNumMessagesToSend(COUNT);
    node->setFps(fps);
    const auto out = node->out.createOutputQueue(COUNT + 1, true);
    p.start();
    node->input.send(message);
    node->wait();
    const auto end = steady_clock::now();
    const auto earliest = [&](int i) { return fps > 0 ? start + milliseconds(10 * i - 1) : start; };
    CHECK(end >= earliest(COUNT));
    const auto sent = out->tryGetAll<dai::Buffer>();
    REQUIRE(sent.size() == COUNT);
    for(int i = 0; i < COUNT; ++i) {
        const auto& m = sent[static_cast<size_t>(i)];
        CHECK(m->getSequenceNum() == 7);
        CHECK(std::equal(m->getData().begin(), m->getData().end(), message->getData().begin(), message->getData().end()));
        if(!picture) continue;
        const auto stamp = deviceClock ? m->getTimestampDevice() : m->getTimestamp();
        CHECK(stamp >= earliest(i));
        CHECK(stamp <= end);
    }
}

TEST_CASE("BenchmarkOut without a number of messages repeats its message until the pipeline stops") {
    HostPipeline p;
    const auto node = add<dai::node::BenchmarkOut>(p, false);
    node->setFps(-1);
    const auto out = node->out.createOutputQueue(1, true);
    p.start();
    node->input.send(numbered(7));
    for(int i = 0; i < 100; ++i) {
        bool timedOut = false;
        const auto message = out->get<dai::Buffer>(seconds(20), timedOut);
        REQUIRE(message != nullptr);
        CHECK(message->getSequenceNum() == 7);
    }
}
