#include "pipeline/DropGroups.hpp"

#include <algorithm>
#include <iterator>

#include "depthai/pipeline/datatype/Buffer.hpp"
#include "pipeline/MessageQueueAccess.hpp"
#include "utility/Logging.hpp"

namespace dai {

namespace {

constexpr auto DROP_WARNING_INTERVAL = std::chrono::seconds(1);
constexpr int64_t DROP_ANSWER_TIMEOUTS = 2;  // a part waits this many group timeouts for GO or DROP, then drops the set itself
constexpr size_t DROP_DECIDED_KEPT = 16;     // decisions the collector keeps to answer late READYs

struct DropDeviceLink {
    std::mutex mtx;
    DropGroups::Send collector;
    std::weak_ptr<DropGroups> groups;
};
DropDeviceLink& deviceLink() {  // the firmware sets it from a static initializer of another file
    static DropDeviceLink link;
    return link;
}

bool sameSlot(int64_t a, int64_t b, int64_t toleranceNs) {
    return a >= b ? a - b <= toleranceNs : b - a <= toleranceNs;
}

std::optional<std::chrono::steady_clock::time_point> expiry(std::chrono::steady_clock::time_point since, int64_t timeoutNs, int64_t timeouts) {
    if(timeoutNs == DropGroup::NO_TIMEOUT) return std::nullopt;
    return since + std::chrono::nanoseconds(timeoutNs * timeouts);
}

}  // namespace

std::shared_ptr<DropGroups> DropGroups::attach(const std::vector<Member>& members, Send toCollector) {
    auto groups = std::make_shared<DropGroups>(members, std::move(toCollector));
    for(const auto& member : members) {
        MessageQueueAccess::setDropGroups(*member.queue, groups, [g = groups.get()]() { g->wake(); });
    }
    return groups;
}

void DropGroups::detach(MessageQueue& queue) {
    MessageQueueAccess::setDropGroups(queue, nullptr, nullptr);
}

DropGroups::DropGroups(const std::vector<Member>& members, Send toCollector) : toCollector(std::move(toCollector)) {
    for(const auto& member : members) {
        auto part = std::find_if(parts.begin(), parts.end(), [&](const auto& p) { return p->group.id == member.group.id; });
        if(part == parts.end()) {
            parts.push_back(std::make_unique<Part>());
            parts.back()->group = member.group;
            part = std::prev(parts.end());
        }
        auto input = std::make_unique<Input>();
        input->queue = member.queue;
        input->part = part->get();
        input->skipped.fill(NO_SLOT);
        (*part)->inputs.push_back(input.get());
        inputs.push_back(std::move(input));
    }
}

std::optional<bool> DropGroups::send(MessageQueue& queue, const std::shared_ptr<ADatatype>& msg, std::optional<std::chrono::milliseconds> timeout) {
    const auto buffer = std::dynamic_pointer_cast<Buffer>(msg);
    if(!buffer) return std::nullopt;
    const int64_t slot = std::chrono::duration_cast<std::chrono::nanoseconds>(buffer->getTimestamp().time_since_epoch()).count();
    std::unique_lock<std::mutex> lock(mtx);
    const auto found = std::find_if(inputs.begin(), inputs.end(), [&](const auto& in) { return in->queue == &queue; });
    if(found == inputs.end()) return std::nullopt;
    Input& in = **found;
    Part& part = *in.part;
    const int64_t tolerance = part.group.toleranceNs;
    if(in.last != NO_SLOT && slot <= in.last + tolerance) {
        warn(part, fmt::format("input '{}' got a frame that is not newer than its previous one, dropped it", queue.getName()));
        return true;
    }
    if(wasSkipped(in, slot)) {  // the rest of its set was dropped already
        in.last = slot;
        return true;
    }
    const auto deadline = timeout ? std::optional<Clock::time_point>(Clock::now() + *timeout) : std::nullopt;
    while(!hasSpace(in)) {
        if(!queue.getBlocking() || queue.getMaxSize() == 0) {
            const auto evict = std::find_if(
                in.held.begin(), in.held.end(), [&](const Held& h) { return part.inFlight == NO_SLOT || !sameSlot(h.slot, part.inFlight, tolerance); });
            if(evict == in.held.end()) {  // nothing to make room with: the new frame's set is lost
                in.last = slot;
                skip(part, slot, true);
                process(part);
                flush(lock);
                return true;
            }
            skip(part, evict->slot, true);
            continue;
        }
        if(queue.isClosed()) return false;
        const auto next = process(part);
        if(hasSpace(in)) break;
        if(deadline && Clock::now() >= *deadline) {
            flush(lock);
            return false;
        }
        flush(lock);  // a READY or a waiting consumer's callback may be what frees the space
        lock.lock();
        if(hasSpace(in) || queue.isClosed()) continue;
        auto until = deadline;
        if(next && (!until || *next < *until)) until = next;
        if(until) {
            spaceFreed.wait_until(lock, *until);
        } else {
            spaceFreed.wait(lock);
        }
    }
    in.held.push_back({slot, msg, Clock::now()});
    in.last = slot;
    process(part);
    flush(lock);
    return true;
}

void DropGroups::answer(int32_t group, int64_t slotNs, bool go) {
    std::unique_lock<std::mutex> lock(mtx);
    const auto found = std::find_if(parts.begin(), parts.end(), [&](const auto& p) { return p->group.id == group; });
    if(found == parts.end()) return;
    Part& part = **found;
    if(!go) {
        skip(part, slotNs, false);
    } else if(part.inFlight != NO_SLOT && sameSlot(part.inFlight, slotNs, part.group.toleranceNs)) {
        const int64_t slot = part.inFlight;
        part.inFlight = NO_SLOT;
        release(part, slot);
    }
    process(part);
    flush(lock);
}

void DropGroups::wake() {
    std::lock_guard<std::mutex> lock(mtx);
    spaceFreed.notify_all();
}

bool DropGroups::hasSpace(const Input& in) const {
    return in.held.size() + in.queue->getSize() < in.queue->getMaxSize();
}

std::optional<DropGroups::Clock::time_point> DropGroups::process(Part& part) {
    const auto now = Clock::now();
    const int64_t tolerance = part.group.toleranceNs;
    while(true) {
        if(part.inFlight != NO_SLOT) {
            const auto giveUp = expiry(part.inFlightSince, part.group.timeoutNs, DROP_ANSWER_TIMEOUTS);
            if(!giveUp || now < *giveUp) return giveUp;
            warn(part, "no GO or DROP from the host in time, dropped the set");
            skip(part, part.inFlight, false);
            continue;
        }
        int64_t slot = NO_SLOT;
        for(const auto* in : part.inputs) {
            if(!in->held.empty() && (slot == NO_SLOT || in->held.front().slot < slot)) slot = in->held.front().slot;
        }
        if(slot == NO_SLOT) return std::nullopt;
        bool complete = true;
        bool lost = false;
        auto since = Clock::time_point::max();
        for(const auto* in : part.inputs) {
            if(!in->held.empty() && in->held.front().slot <= slot + tolerance) {
                since = std::min(since, in->held.front().since);
            } else {
                complete = false;
                lost = lost || (in->last != NO_SLOT && in->last >= slot - tolerance);  // timestamps only grow: it will not get this one
            }
        }
        if(lost) {
            skip(part, slot, true);
        } else if(complete && part.group.spread) {
            part.inFlight = slot;
            part.inFlightSince = now;
            outbox.push_back({drop_rpc::READY, part.group.id, slot});
        } else if(complete) {
            release(part, slot);
        } else {
            const auto expires = expiry(since, part.group.timeoutNs, 1);
            if(!expires || now < *expires) return expires;
            std::string missing;
            for(const auto* in : part.inputs) {
                if(in->held.empty() || in->held.front().slot > slot + tolerance) missing += (missing.empty() ? "'" : ", '") + in->queue->getName() + "'";
            }
            warn(part, fmt::format("no frame on {} within {} ms of the others, dropped the set", missing, part.group.timeoutNs / 1000000));
            skip(part, slot, true);
        }
    }
}

void DropGroups::release(Part& part, int64_t slot) {
    const int64_t tolerance = part.group.toleranceNs;
    const bool complete = std::all_of(
        part.inputs.begin(), part.inputs.end(), [&](const Input* in) { return !in->held.empty() && sameSlot(in->held.front().slot, slot, tolerance); });
    if(!complete) {
        skip(part, slot, false);
        return;
    }
    for(auto* in : part.inputs) {
        auto msg = std::move(in->held.front().msg);
        in->held.pop_front();
        MessageQueueAccess::deliver(*in->queue, msg);
        callbacksDue.emplace_back(in->queue, std::move(msg));
    }
}

void DropGroups::skip(Part& part, int64_t slot, bool tellCollector) {
    const int64_t tolerance = part.group.toleranceNs;
    for(auto* in : part.inputs) {
        in->held.erase(std::remove_if(in->held.begin(), in->held.end(), [&](const Held& h) { return sameSlot(h.slot, slot, tolerance); }), in->held.end());
        if(in->last == NO_SLOT || in->last < slot - tolerance) in->skipped[in->nextSkipped++ % in->skipped.size()] = slot;
    }
    if(part.inFlight != NO_SLOT && sameSlot(part.inFlight, slot, tolerance)) part.inFlight = NO_SLOT;
    if(tellCollector && part.group.spread) outbox.push_back({drop_rpc::SKIP, part.group.id, slot});
    spaceFreed.notify_all();
}

bool DropGroups::wasSkipped(const Input& in, int64_t slot) const {
    return std::any_of(
        in.skipped.begin(), in.skipped.end(), [&](int64_t skipped) { return skipped != NO_SLOT && sameSlot(skipped, slot, in.part->group.toleranceNs); });
}

void DropGroups::warn(Part& part, const std::string& message) {
    const auto now = Clock::now();
    if(now - part.lastWarning < DROP_WARNING_INTERVAL) return;
    part.lastWarning = now;
    logger::warn("Drop group {}: {}", part.group.id, message);
}

void DropGroups::flush(std::unique_lock<std::mutex>& lock) {
    std::vector<Outgoing> out;
    out.swap(outbox);
    std::vector<std::pair<MessageQueue*, std::shared_ptr<ADatatype>>> due;
    due.swap(callbacksDue);
    lock.unlock();
    for(const auto& [queue, msg] : due) MessageQueueAccess::callCallbacks(*queue, msg);
    if(!toCollector) return;
    for(const auto& o : out) toCollector(o.method, o.group, o.slotNs);
}

void DropGroups::setDeviceCollector(Send toCollector) {
    auto& link = deviceLink();
    std::lock_guard<std::mutex> lock(link.mtx);
    link.collector = std::move(toCollector);
}

DropGroups::Send DropGroups::getDeviceCollector() {
    auto& link = deviceLink();
    std::lock_guard<std::mutex> lock(link.mtx);
    return link.collector;
}

void DropGroups::setDeviceGroups(const std::shared_ptr<DropGroups>& groups) {
    auto& link = deviceLink();
    std::lock_guard<std::mutex> lock(link.mtx);
    link.groups = groups;
}

void DropGroups::answerDeviceGroups(int32_t group, int64_t slotNs, bool go) {
    std::shared_ptr<DropGroups> groups;
    {
        auto& link = deviceLink();
        std::lock_guard<std::mutex> lock(link.mtx);
        groups = link.groups.lock();
    }
    if(groups) groups->answer(group, slotNs, go);
}

DropCollector::DropCollector(const std::vector<Group>& groups, Answer answer) : answer(std::move(answer)) {
    for(const auto& group : groups) {
        State state;
        state.config = group;
        for(const auto place : group.places) state.allPlaces |= uint64_t(1) << place;
        states.push_back(std::move(state));
    }
    timeouts = std::thread([this]() { expireOpenSlots(); });
}

DropCollector::~DropCollector() {
    stop();
}

void DropCollector::stop() {
    {
        std::lock_guard<std::mutex> lock(mtx);
        stopping = true;
    }
    wakeUp.notify_all();
    if(timeouts.joinable()) timeouts.join();
}

void DropCollector::ready(size_t place, int32_t group, int64_t slotNs) {
    std::vector<Outgoing> out;
    {
        std::lock_guard<std::mutex> lock(mtx);
        State* state = find(group);
        if(state == nullptr) return;
        const int64_t tolerance = state->config.group.toleranceNs;
        const auto decided = std::find_if(state->decided.begin(), state->decided.end(), [&](const auto& d) { return sameSlot(d.first, slotNs, tolerance); });
        if(decided != state->decided.end()) {
            out.push_back({place, decided->second ? drop_rpc::GO : drop_rpc::DROP, group, slotNs});
        } else {
            const uint64_t bit = uint64_t(1) << place;
            std::vector<int64_t> lost;
            for(const auto& open : state->open) {
                if(open.slot < slotNs - tolerance && (open.ready & bit) == 0) lost.push_back(open.slot);  // a part reports its sets in order
            }
            for(const auto slot : lost) decide(*state, slot, false, out);
            auto open = std::find_if(state->open.begin(), state->open.end(), [&](const Open& o) { return sameSlot(o.slot, slotNs, tolerance); });
            if(open == state->open.end()) {
                state->open.push_back({slotNs, 0, Clock::now()});
                open = std::prev(state->open.end());
                wakeUp.notify_all();
            }
            open->ready |= bit;
            if(open->ready == state->allPlaces) decide(*state, open->slot, true, out);
        }
    }
    send(out);
}

void DropCollector::skip(int32_t group, int64_t slotNs) {
    std::vector<Outgoing> out;
    {
        std::lock_guard<std::mutex> lock(mtx);
        State* state = find(group);
        if(state == nullptr) return;
        const int64_t tolerance = state->config.group.toleranceNs;
        if(std::any_of(state->decided.begin(), state->decided.end(), [&](const auto& d) { return sameSlot(d.first, slotNs, tolerance); })) return;
        decide(*state, slotNs, false, out);
    }
    send(out);
}

DropCollector::State* DropCollector::find(int32_t group) {
    const auto it = std::find_if(states.begin(), states.end(), [&](const State& s) { return s.config.group.id == group; });
    return it == states.end() ? nullptr : &*it;
}

void DropCollector::decide(State& state, int64_t slot, bool go, std::vector<Outgoing>& out) {
    const int64_t tolerance = state.config.group.toleranceNs;
    state.open.erase(std::remove_if(state.open.begin(), state.open.end(), [&](const Open& o) { return sameSlot(o.slot, slot, tolerance); }), state.open.end());
    state.decided.emplace_back(slot, go);
    if(state.decided.size() > DROP_DECIDED_KEPT) state.decided.pop_front();
    for(const auto place : state.config.places) out.push_back({place, go ? drop_rpc::GO : drop_rpc::DROP, state.config.group.id, slot});
}

void DropCollector::send(const std::vector<Outgoing>& out) {
    for(const auto& o : out) answer(o.place, o.method, o.group, o.slotNs);
}

void DropCollector::expireOpenSlots() {
    std::unique_lock<std::mutex> lock(mtx);
    while(!stopping) {
        const auto now = Clock::now();
        auto next = Clock::time_point::max();
        std::vector<Outgoing> out;
        for(auto& state : states) {
            if(state.config.group.timeoutNs == DropGroup::NO_TIMEOUT) continue;
            const auto timeout = std::chrono::nanoseconds(state.config.group.timeoutNs);
            std::vector<int64_t> expired;
            for(const auto& open : state.open) {
                if(now - open.since >= timeout) {
                    expired.push_back(open.slot);
                } else {
                    next = std::min(next, open.since + timeout);
                }
            }
            for(const auto slot : expired) decide(state, slot, false, out);
            if(!expired.empty() && now - state.lastWarning >= DROP_WARNING_INTERVAL) {
                state.lastWarning = now;
                logger::warn("Drop group {}: a set was not ready in every place within {} ms, dropped it", state.config.group.id, timeout.count() / 1000000);
            }
        }
        if(!out.empty()) {
            lock.unlock();
            send(out);
            lock.lock();
            continue;
        }
        if(next == Clock::time_point::max()) {
            wakeUp.wait(lock);
        } else {
            wakeUp.wait_until(lock, next);
        }
    }
}

}  // namespace dai
