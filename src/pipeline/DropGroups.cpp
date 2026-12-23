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
    DropGroups::Send post;
    std::weak_ptr<DropGroups> groups;
};
DropDeviceLink& deviceLink() {  // the firmware sets it from a static initializer of another file
    static DropDeviceLink link;
    return link;
}

bool sameSlot(int64_t a, int64_t b, int64_t toleranceNs) {
    return a >= b ? a - b <= toleranceNs : b - a <= toleranceNs;
}

int64_t slotOf(const Buffer& buffer) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(buffer.getTimestamp().time_since_epoch()).count();
}

std::optional<std::chrono::steady_clock::time_point> expiry(std::chrono::steady_clock::time_point since, int64_t timeoutNs, int64_t timeouts) {
    if(timeoutNs == DropGroupConfig::NO_TIMEOUT) return std::nullopt;
    return since + std::chrono::nanoseconds(timeoutNs * timeouts);
}

}  // namespace

DropGroups::Ring::Ring() : slots() {
    slots.fill({NO_SLOT, 0});
}

bool DropGroups::Ring::has(int64_t slot) const {
    return std::any_of(slots.begin(), slots.end(), [&](const auto& s) { return s.first != NO_SLOT && sameSlot(s.first, slot, s.second); });
}

void DropGroups::Ring::add(int64_t slot, int64_t tolerance) {
    slots[next++ % slots.size()] = {slot, tolerance};
}

std::shared_ptr<DropGroups> DropGroups::attach(const std::vector<Member>& members, const std::vector<Node>& nodes, Send post) {
    auto groups = std::make_shared<DropGroups>(members, nodes, std::move(post));
    for(const auto& in : groups->inputs) {
        std::function<void()> onPop;
        if(in->part != nullptr) onPop = [g = groups.get()]() { g->wake(); };
        MessageQueueAccess::setDropGroups(*in->queue, groups, std::move(onPop));
    }
    return groups;
}

void DropGroups::detach(MessageQueue& queue) {
    MessageQueueAccess::setDropGroups(queue, nullptr, nullptr);
}

DropGroups::DropGroups(const std::vector<Member>& members, const std::vector<Node>& graph, Send post) : post(std::move(post)) {
    for(const auto& member : members) {
        auto part = std::find_if(parts.begin(), parts.end(), [&](const auto& p) { return p->group.id == member.group.id; });
        if(part == parts.end()) {
            parts.push_back(std::make_unique<Part>());
            parts.back()->group = member.group;
            part = std::prev(parts.end());
        }
        Input& in = inputFor(member.queue);
        in.part = part->get();
        (*part)->inputs.push_back(&in);
    }
    nodes.resize(graph.size());
    for(size_t n = 0; n < graph.size(); n++) {
        nodes[n].bridge = graph[n].bridge;
        nodes[n].sends = graph[n].sends;
        for(auto* queue : graph[n].inputs) {
            Input& in = inputFor(queue);
            in.node = n;
            nodes[n].inputs.push_back(&in);
        }
    }
    for(size_t n = 0; n < graph.size(); n++) {
        for(auto* queue : graph[n].consumers) {
            const auto found = byQueue.find(queue);
            if(found == byQueue.end()) {
                nodes[n].alwaysWanted = true;
                continue;
            }
            nodes[n].consumers.push_back(found->second);
            found->second->sources.push_back(n);
        }
    }
    for(auto& node : nodes) {
        node.linked = static_cast<size_t>(std::count_if(node.inputs.begin(), node.inputs.end(), [](const Input* in) { return !in->sources.empty(); }));
    }
}

DropGroups::Input& DropGroups::inputFor(MessageQueue* queue) {
    const auto found = byQueue.find(queue);
    if(found != byQueue.end()) return *found->second;
    inputs.push_back(std::make_unique<Input>());
    inputs.back()->queue = queue;
    byQueue[queue] = inputs.back().get();
    return *inputs.back();
}

std::optional<bool> DropGroups::send(MessageQueue& queue, const std::shared_ptr<ADatatype>& msg, std::optional<std::chrono::milliseconds> timeout) {
    const auto buffer = std::dynamic_pointer_cast<Buffer>(msg);
    if(!buffer) return std::nullopt;
    std::unique_lock<std::mutex> lock(mtx);
    const auto found = byQueue.find(&queue);
    if(found == byQueue.end()) return std::nullopt;
    Input& in = *found->second;
    const int64_t slot = slotOf(*buffer);
    const auto sent = in.part != nullptr ? std::optional<bool>(hold(in, slot, msg, timeout, lock)) : admit(in, slot);
    flush(lock);
    return sent;
}

std::optional<bool> DropGroups::admit(Input& in, int64_t slot) {
    if(in.skipped.has(slot)) return true;  // nobody wants it
    MessageQueue& queue = *in.queue;
    if(!queue.getBlocking()) {  // makes room as the queue would, and walks on from each frame it evicts
        while(queue.getMaxSize() > 0 && queue.getSize() >= queue.getMaxSize()) {
            const auto evicted = MessageQueueAccess::popQueued(queue);
            if(!evicted) break;
            if(const auto old = std::dynamic_pointer_cast<Buffer>(evicted)) lose(in, slotOf(*old), 0, Way::DOWN);
        }
    }
    return std::nullopt;
}

bool DropGroups::hold(
    Input& in, int64_t slot, const std::shared_ptr<ADatatype>& msg, std::optional<std::chrono::milliseconds> timeout, std::unique_lock<std::mutex>& lock) {
    Part& part = *in.part;
    const int64_t tolerance = part.group.toleranceNs;
    if(in.last != NO_SLOT && slot <= in.last + tolerance) {
        warn(part, fmt::format("input '{}' got a frame that is not newer than its previous one, dropped it", in.queue->getName()));
        return true;
    }
    if(part.dropped.has(slot)) {  // the rest of its set was dropped already
        in.last = slot;
        return true;
    }
    const auto deadline = timeout ? std::optional<Clock::time_point>(Clock::now() + *timeout) : std::nullopt;
    while(!hasSpace(in)) {
        if(!in.queue->getBlocking() || in.queue->getMaxSize() == 0) {
            const auto evict = std::find_if(
                in.held.begin(), in.held.end(), [&](const Held& h) { return part.inFlight == NO_SLOT || !sameSlot(h.slot, part.inFlight, tolerance); });
            if(evict == in.held.end()) {  // nothing to make room with: the new frame's set is lost
                in.last = slot;
                skip(part, slot, true);
                return true;
            }
            skip(part, evict->slot, true);
            continue;
        }
        if(in.queue->isClosed()) return false;
        const auto next = process(part);
        if(hasSpace(in)) break;
        if(deadline && Clock::now() >= *deadline) {  // the set of a frame that an input could not take is lost
            in.last = slot;
            skip(part, slot, true);
            return false;
        }
        flush(lock);  // a READY or a waiting consumer's callback may be what frees the space
        lock.lock();
        const auto freed = [&]() { return hasSpace(in) || in.queue->isClosed(); };
        auto until = deadline;
        if(next && (!until || *next < *until)) until = next;
        if(until) {
            spaceFreed.wait_until(lock, *until, freed);
        } else {
            spaceFreed.wait(lock, freed);
        }
    }
    in.held.push_back({slot, msg, Clock::now()});
    in.last = slot;
    return true;
}

void DropGroups::refused(MessageQueue& queue, const std::shared_ptr<ADatatype>& msg) {
    const auto buffer = std::dynamic_pointer_cast<Buffer>(msg);
    if(!buffer) return;
    std::unique_lock<std::mutex> lock(mtx);
    const auto found = byQueue.find(&queue);
    if(found == byQueue.end() || found->second->part != nullptr) return;
    lose(*found->second, slotOf(*buffer), 0, Way::DOWN);
    flush(lock);
}

void DropGroups::receive(uint16_t method, int64_t id, int64_t slotNs, int64_t toleranceNs) {
    std::unique_lock<std::mutex> lock(mtx);
    if(method == drop_rpc::GO || method == drop_rpc::DROP) applyDecision(id, slotNs, method == drop_rpc::GO);
    if(method == drop_rpc::DOWN || method == drop_rpc::UP) continueWalk(id, slotNs, toleranceNs, method == drop_rpc::DOWN);
    if(method == drop_rpc::TOLERANCE) {
        for(auto& part : parts) {
            if(part->group.id == id) part->group.toleranceNs = toleranceNs;  // the frames it holds are matched with it from now on
        }
    }
    flush(lock);
}

void DropGroups::applyDecision(int64_t group, int64_t slot, bool go) {
    const auto found = std::find_if(parts.begin(), parts.end(), [&](const auto& p) { return p->group.id == group; });
    if(found == parts.end()) return;
    Part& part = **found;
    if(!go) {
        skip(part, slot, false);
    } else if(part.inFlight != NO_SLOT && sameSlot(part.inFlight, slot, part.group.toleranceNs)) {
        const int64_t inFlight = part.inFlight;
        part.inFlight = NO_SLOT;
        release(part, inFlight);
    }
}

void DropGroups::continueWalk(int64_t bridge, int64_t slot, int64_t tolerance, bool down) {
    for(auto& node : nodes) {
        if(node.bridge != bridge || node.sends == down) continue;  // DOWN reaches a receiving end, UP a sending end
        node.crossed.add(slot, tolerance);
        for(auto* in : down ? node.consumers : node.inputs) lose(*in, slot, tolerance, down ? Way::DOWN : Way::UP);
    }
}

void DropGroups::wake() {
    std::lock_guard<std::mutex> lock(mtx);
    spaceFreed.notify_all();
}

bool DropGroups::hasSpace(const Input& in) {
    return in.held.size() + in.queue->getSize() < in.queue->getMaxSize();
}

bool DropGroups::holdsSlot(const Input& in, int64_t slot, int64_t tolerance) {
    return !in.held.empty() && in.held.front().slot <= slot + tolerance;
}

DropGroups::Set DropGroups::oldestSet(const Part& part) {
    Set set;
    for(const auto* in : part.inputs) {
        if(!in->held.empty() && (set.slot == NO_SLOT || in->held.front().slot < set.slot)) set.slot = in->held.front().slot;
    }
    if(set.slot == NO_SLOT) return set;
    const int64_t tolerance = part.group.toleranceNs;
    for(const auto* in : part.inputs) {
        if(holdsSlot(*in, set.slot, tolerance)) {
            set.since = std::min(set.since, in->held.front().since);
        } else {
            set.complete = false;
            set.lost = set.lost || (in->last != NO_SLOT && in->last >= set.slot - tolerance);  // timestamps only grow: it will not get this one
        }
    }
    return set;
}

std::optional<DropGroups::Clock::time_point> DropGroups::process(Part& part) {
    const auto now = Clock::now();
    while(true) {
        if(part.inFlight != NO_SLOT) {
            const auto giveUp = expiry(part.inFlightSince, part.group.timeoutNs, DROP_ANSWER_TIMEOUTS);
            if(!giveUp || now < *giveUp) return giveUp;
            warn(part, "no GO or DROP from the host in time, dropped the set");
            skip(part, part.inFlight, false);
            continue;
        }
        const auto set = oldestSet(part);
        if(set.slot == NO_SLOT) return std::nullopt;
        if(set.lost) {
            skip(part, set.slot, true);
        } else if(set.complete && part.group.spread) {
            part.inFlight = set.slot;
            part.inFlightSince = now;
            outbox.push_back({drop_rpc::READY, part.group.id, set.slot, 0});
        } else if(set.complete) {
            release(part, set.slot);
        } else {
            const auto expires = expiry(set.since, part.group.timeoutNs, 1);
            if(!expires || now < *expires) return expires;
            std::string missing;
            for(const auto* in : part.inputs) {
                if(!holdsSlot(*in, set.slot, part.group.toleranceNs)) missing += (missing.empty() ? "'" : ", '") + in->queue->getName() + "'";
            }
            warn(part, fmt::format("no frame on {} within {} ms of the others, dropped the set", missing, part.group.timeoutNs / 1000000));
            skip(part, set.slot, true);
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
    part.released = slot;
}

void DropGroups::skip(Part& part, int64_t slot, bool tellCollector) {
    const int64_t tolerance = part.group.toleranceNs;
    const bool again = part.dropped.has(slot);
    if(!again) part.dropped.add(slot, tolerance);
    for(auto* in : part.inputs) {
        in->held.erase(std::remove_if(in->held.begin(), in->held.end(), [&](const Held& h) { return sameSlot(h.slot, slot, tolerance); }), in->held.end());
    }
    if(part.inFlight != NO_SLOT && sameSlot(part.inFlight, slot, tolerance)) part.inFlight = NO_SLOT;
    spaceFreed.notify_all();
    if(again) return;
    if(tellCollector && part.group.spread) outbox.push_back({drop_rpc::SKIP, part.group.id, slot, 0});
    for(auto* in : part.inputs) walkOn(*in, slot, tolerance, Way::DOWN);
}

void DropGroups::lose(Input& in, int64_t slot, int64_t tolerance, Way way) {
    if(in.part != nullptr) {
        Part& part = *in.part;
        const int64_t own = part.group.toleranceNs;
        if(part.dropped.has(slot) || (part.released != NO_SLOT && slot <= part.released + own)) return;  // a set handed out is never taken back
        if(way == Way::DOWN && in.last != NO_SLOT && in.last >= slot - own) return;                      // it has the frame or is past it: process() decides
        if(way == Way::UP
           && std::any_of(part.inputs.begin(), part.inputs.end(), [&](const Input* m) { return m->node == NO_NODE || wanted(nodes[m->node], slot); })) {
            return;  // someone still wants the rest of the set
        }
        if(part.inFlight != NO_SLOT && sameSlot(part.inFlight, slot, own)) {
            outbox.push_back({drop_rpc::SKIP, part.group.id, slot, 0});  // the host decides for a set in flight
            return;
        }
        skip(part, slot, true);
        return;
    }
    if(in.skipped.has(slot)) return;
    in.skipped.add(slot, tolerance);
    MessageQueueAccess::removeQueued(*in.queue, [&](const std::shared_ptr<ADatatype>& msg) {
        const auto buffer = std::dynamic_pointer_cast<Buffer>(msg);
        return buffer && sameSlot(slotOf(*buffer), slot, tolerance);
    });
    walkOn(in, slot, tolerance, way);
}

void DropGroups::walkOn(Input& in, int64_t slot, int64_t tolerance, Way way) {
    if(in.node == NO_NODE) return;
    WalkNode& node = nodes[in.node];
    if(way == Way::DOWN
       && (in.part != nullptr
           || (node.linked == 1 && !in.sources.empty()))) {  // the node will not make the slot: a group input or its only linked input lost it
        if(node.bridge >= 0 && node.sends) {
            cross(node, drop_rpc::DOWN, slot, tolerance);
        } else {
            for(auto* consumer : node.consumers) lose(*consumer, slot, tolerance, Way::DOWN);
        }
    }
    for(const auto source : in.sources) {
        WalkNode& from = nodes[source];
        if(wanted(from, slot)) continue;
        if(from.bridge >= 0 && !from.sends) {
            cross(from, drop_rpc::UP, slot, tolerance);
        } else {
            for(auto* input : from.inputs) lose(*input, slot, tolerance, Way::UP);
        }
    }
}

bool DropGroups::wanted(const WalkNode& node, int64_t slot) {
    return node.alwaysWanted || std::any_of(node.consumers.begin(), node.consumers.end(), [&](const Input* c) {
               return c->part != nullptr ? !c->part->dropped.has(slot) : !c->skipped.has(slot);
           });
}

void DropGroups::cross(WalkNode& node, uint16_t method, int64_t slot, int64_t tolerance) {
    if(node.crossed.has(slot)) return;
    node.crossed.add(slot, tolerance);
    outbox.push_back({method, node.bridge, slot, tolerance});
}

void DropGroups::warn(Part& part, const std::string& message) {
    const auto now = Clock::now();
    if(now - part.lastWarning < DROP_WARNING_INTERVAL) return;
    part.lastWarning = now;
    logger::warn("Drop group {}: {}", part.group.id, message);
}

void DropGroups::flush(std::unique_lock<std::mutex>& lock) {
    for(auto& part : parts) process(*part);  // a walk can have decided the sets of other parts
    std::vector<Outgoing> out;
    out.swap(outbox);
    std::vector<std::pair<MessageQueue*, std::shared_ptr<ADatatype>>> due;
    due.swap(callbacksDue);
    lock.unlock();
    for(const auto& [queue, msg] : due) MessageQueueAccess::callCallbacks(*queue, msg);
    if(!post) return;
    for(const auto& o : out) post(o.method, o.id, o.slotNs, o.toleranceNs);
}

void DropGroups::setDeviceLink(Send post) {
    auto& link = deviceLink();
    std::lock_guard<std::mutex> lock(link.mtx);
    link.post = std::move(post);
}

DropGroups::Send DropGroups::getDeviceLink() {
    auto& link = deviceLink();
    std::lock_guard<std::mutex> lock(link.mtx);
    return link.post;
}

void DropGroups::setDeviceGroups(const std::shared_ptr<DropGroups>& groups) {
    auto& link = deviceLink();
    std::lock_guard<std::mutex> lock(link.mtx);
    link.groups = groups;
}

void DropGroups::receiveOnDevice(uint16_t method, int64_t id, int64_t slotNs, int64_t toleranceNs) {
    std::shared_ptr<DropGroups> groups;
    {
        auto& link = deviceLink();
        std::lock_guard<std::mutex> lock(link.mtx);
        groups = link.groups.lock();
    }
    if(groups) groups->receive(method, id, slotNs, toleranceNs);
}

DropCollector::DropCollector(const std::vector<Group>& groups, Answer answer) : answer(std::move(answer)) {
    for(const auto& group : groups) {
        State state;
        state.config = group;
        for(const auto place : group.places) state.allPlaces |= static_cast<uint64_t>(1) << place;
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
            const uint64_t bit = static_cast<uint64_t>(1) << place;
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

void DropCollector::setTolerance(int32_t group, int64_t toleranceNs) {
    std::lock_guard<std::mutex> lock(mtx);
    if(State* state = find(group)) state->config.group.toleranceNs = toleranceNs;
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
            if(state.config.group.timeoutNs == DropGroupConfig::NO_TIMEOUT) continue;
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
