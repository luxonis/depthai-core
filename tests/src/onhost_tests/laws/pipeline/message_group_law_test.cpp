#include "../../../helpers/law_test.hpp"
using Source = dai::SyncProperties::TimestampSource;
using std::chrono::nanoseconds;

TEST_CASE("the interval of a group is the largest stamp minus the smallest stamp of the selected clock") {
    Rand r(seeds(50));
    const auto day = 24 * 3600 * static_cast<int64_t>(1000000000);
    const int count = r.integer(0, 6);
    std::vector<std::shared_ptr<dai::Buffer>> messages;
    std::map<Source, std::vector<int64_t>> stamps;
    for(int i = 0; i < count; ++i) {
        const int64_t host = static_cast<int64_t>(r.real(0, day)), device = static_cast<int64_t>(r.real(0, day)),
                      system = static_cast<int64_t>(r.real(0, day / 1000.)) * 1000;
        auto m = numbered(i);
        m->setTimestamp(std::chrono::steady_clock::time_point(nanoseconds(host)));
        m->setTimestampDevice(std::chrono::steady_clock::time_point(nanoseconds(device)));
        stamps[Source::HOST].push_back(host);
        stamps[Source::DEVICE].push_back(device);
        stamps[Source::DEFAULT].push_back(device);
        if(r.integer(0, 1)) {
            m->setTimestampSystem(std::chrono::system_clock::time_point(std::chrono::duration_cast<std::chrono::system_clock::duration>(nanoseconds(system))));
            stamps[Source::SYSTEM].push_back(system);
        }
        messages.push_back(m);
    }
    dai::MessageGroup group, reversed;
    for(int i = 0; i < count; ++i) {
        group.add(std::to_string(i), messages[static_cast<size_t>(i)]);
        reversed.add(std::to_string(count - i), messages[static_cast<size_t>(i)]);
    }
    group.add("not a buffer", std::make_shared<dai::ADatatype>());
    CHECK(group.getTimestampSource() == Source::DEVICE);
    for(const auto source : {Source::HOST, Source::DEVICE, Source::DEFAULT, Source::SYSTEM}) {
        auto& t = stamps[source];
        std::sort(t.begin(), t.end());
        const int64_t interval = t.empty() ? 0 : t.back() - t.front();
        CAPTURE(int(source), count);
        group.setTimestampSource(source);
        reversed.setTimestampSource(source);
        CHECK(group.getIntervalNs() == interval);
        CHECK(reversed.getIntervalNs() == interval);
        CHECK(group.isSynced(interval));
        CHECK(group.isSynced(interval + 1));
        CHECK_FALSE(group.isSynced(interval - 1));
    }
}
