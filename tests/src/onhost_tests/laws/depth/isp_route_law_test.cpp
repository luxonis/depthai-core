#include <set>

#include "../../../helpers/law_test.hpp"
#include "camera/IspRouteAllocator.hpp"  // Of the RVC4 firmware: a user sees the routes only as cameras that start or are refused
using dai::IspRouteAllocator;
using dai::IspSensorRequest;
using Fleet = std::vector<IspSensorRequest>;
constexpr double LIMIT = 650e6;  // Pixels per second of a shared IFE and of the BPS
constexpr int BPS = 3;

namespace {

double load(const IspSensorRequest& q) {
    return static_cast<double>(q.width) * q.height * q.fps;
}
struct Isp {
    std::array<bool, 3> own{}, shared{};
    std::array<double, 4> loads{};  // IFE 0, 1, 2 and BPS
    std::set<std::string> inputs;
    int raw = 0;               // Cameras that use an IFE-lite alone
    bool sfeConflict = false;  // An own IFE and the SFE with its number are both in use

    int freeLites() const {
        return 2 - raw - static_cast<int>(inputs.count("ife-lite0") + inputs.count("ife-lite1"));
    }
    bool sfeUsed(int n) const {
        return inputs.count("sfe" + std::to_string(n));
    }
    bool freeIfe(int n) const {
        return !own[n] && !shared[n] && !sfeUsed(n);  // An own IFE needs the SFE with its number
    }
    int freeInputs() const {
        return freeLites() + (!own[0] && !sfeUsed(0)) + (!own[1] && !sfeUsed(1));
    }
    bool take(const std::string& route, double pixels) {  // Is each part of the route free?
        bool good = true;
        if(route.rfind("full-ife:", 0) == 0) {
            for(size_t i = 9; i < route.size(); i += 2) {
                const int n = route[i] - '0';
                good = good && !own[n] && !shared[n];
                sfeConflict |= sfeUsed(n);
                own[n] = true;
            }
            return good;
        }
        const auto input = route.substr(0, route.find('+'));
        good = inputs.insert(input).second;
        sfeConflict |= (input == "sfe0" && own[0]) || (input == "sfe1" && own[1]);
        for(size_t i = input.size(); i < route.size(); i += route[i + 1] == 'b' ? 4 : 5) {
            const int n = route[i + 1] == 'b' ? BPS : route[i + 4] - '0';
            if(n != BPS) good = good && !own[n], shared[n] = true;
            loads[n] += pixels;
            good = good && loads[n] <= LIMIT;
        }
        return good;
    }
    // Is there a plan with at least this many cameras on an own IFE and at most this many on the BPS? Tries all plans
    bool fits(const Fleet& fleet, int wantOwn, int maxBps, size_t i = 0, int sharing = 0) const {
        if(sharing > freeInputs()) return false;
        if(i == fleet.size()) return wantOwn <= 0;
        for(int n : {0, 1, 2}) {
            auto next = *this;
            next.own[n] = true;
            if(freeIfe(n) && next.fits(fleet, wantOwn - 1, maxBps, i + 1, sharing)) return true;
        }
        for(int n : {0, 1, BPS}) {  // IFE 2 cannot be shared
            auto next = *this;
            if(n != BPS) next.shared[n] = true;
            next.loads[n] += load(fleet[i]);
            const bool good = (n == BPS ? maxBps > 0 : !own[n]) && next.loads[n] <= LIMIT;
            if(good && next.fits(fleet, wantOwn, maxBps - (n == BPS), i + 1, sharing + 1)) return true;
        }
        return false;
    }
};
struct Manual {  // A route of the user, before it is a text
    std::string input;
    std::vector<int> ifes;
    bool bps = false;
    std::string canonical() const {
        std::string text = input.empty() ? "full-ife:" : input;
        for(int n : ifes) text += (!input.empty() ? "+ife" : text.back() == ':' ? "" : ",") + std::to_string(n);
        return text + (bps ? "+bps" : "");
    }
    std::string spell(Rand& r) const {  // Upper case, spaces, '-' and '_' and the kind of the separator are free, and "bsp" is a known typing error
        std::string text;
        for(char c : canonical().substr(input.empty() ? 9 : 0)) {
            if(c == '-' && r.integer(0, 1)) continue;
            if(c == '+' || c == ',')
                text += std::array{"+", ",", " + ", ",+"}[r.integer(0, 3)];
            else
                text += r.integer(0, 1) ? static_cast<char>(std::toupper(c)) : c;
            if(!r.integer(0, 5)) text += std::array{' ', '-', '_'}[r.integer(0, 2)];
        }
        return text;
    }
};
struct Camera {
    IspSensorRequest request;
    std::optional<Manual> manual;
};
Manual randomManual(Rand& r) {
    Manual m;
    if(r.integer(0, 1)) m.input = std::array{"ife-lite0", "ife-lite1", "sfe0", "sfe1"}[r.integer(0, 3)];
    for(int n = 0; n < (m.input.empty() ? 3 : 2); ++n)
        if(r.integer(0, 1)) m.ifes.push_back(n);
    m.bps = !m.input.empty() && (m.ifes.empty() || r.integer(0, 1));
    if(m.input.empty() && m.ifes.empty()) m.ifes = {r.integer(0, 2)};
    return m;
}
Camera randomCamera(Rand& r, int socket, bool manual) {
    Camera c;
    auto& q = c.request;
    q.socket = socket;
    const int a = r.integer(0, 9), b = r.integer(0, 6);  // Small cameras are more frequent
    q.width = std::array<uint32_t, 7>{640, 1000, 2592, 5000, 5760, 5761, 8000}[std::min(a, b)];
    q.height = q.width == 1000 ? 1000 : q.width * 3 / 4;
    q.fps =
        q.width == 1000 ? std::array{65.f, 130.f, 325.f, 650.f}[r.integer(0, 3)] : std::array{1.f, 10.f, 30.f, 60.f}[r.integer(0, 3)];  // Parts of the limit
    q.rawOnly = !r.integer(0, 7);
    if(manual) {
        do c.manual = randomManual(r);
        while(c.manual->input.rfind("sfe", 0) == 0);  // The allocator does not reserve the IFE of a manual SFE
        (c.manual->input.empty() ? q.manualFullIfe : q.manualSharedIsp) = c.manual->spell(r);
    }
    return c;
}
auto fields(const dai::IspRouteDecision& d) {
    return std::tie(d.canonical, d.error, d.automatic, d.fullIfe, d.sharedIsp);
}

}  // namespace

TEST_CASE("the ISP routes use no part twice and stay below the limits, and no plan with more own IFEs or with less use of the BPS exists") {
    std::map<std::string, int> seen;
    const unsigned first = seeds(4) * 1000;
    for(unsigned seed = first; seed < first + 1000; ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        std::vector<Camera> cameras;
        const int manuals = std::max(0, r.integer(-2, 2));
        for(int i = r.integer(0, 7); i > 0; --i) cameras.push_back(randomCamera(r, i, i <= manuals));
        const auto kind = [](const Camera& c) {  // One IFE can process a width of 5760
            return c.manual ? "0 manual" : c.request.rawOnly ? "1 raw" : c.request.width > 5760 ? "2 wide" : "3 normal";
        };
        std::sort(cameras.begin(), cameras.end(), [&](const auto& a, const auto& b) { return std::string(kind(a)) < kind(b); });
        Fleet fleet, normal;
        std::map<std::string, int> count;
        for(const auto& c : cameras) fleet.push_back(c.request), ++count[kind(c)];
        const auto got = IspRouteAllocator::allocate(fleet);
        REQUIRE(got.size() == fleet.size());
        std::shuffle(fleet.begin(), fleet.end(), r.g);
        if(count["1 raw"] < 2)  // The first raw camera of the list gets the last IFE-lite
            for(const auto& [socket, answer] : IspRouteAllocator::allocate(fleet)) CHECK(fields(answer) == fields(got.at(socket)));

        const bool direct = !count["0 manual"] && !count["2 wide"] && count["3 normal"] <= 3;
        Isp isp, before;  // Before the normal cameras
        int own = 0, bps = 0;
        std::set<std::string> errors;
        double refusedWide = 0;  // The allocator refuses the largest one first
        for(const auto& c : cameras) {
            const auto& answer = got.at(c.request.socket);
            const std::string type = kind(c), &route = answer.canonical;
            const bool good = answer.error.empty(), usesBps = route.find("bps") != std::string::npos;
            CAPTURE(type, c.request.socket, route, answer.error);
            ++seen[type + (good ? "" : " refused")];
            CHECK(answer.automatic == !c.manual);
            if(c.manual) {
                CHECK((good && route == c.manual->canonical()));
                CHECK((answer.fullIfe == c.request.manualFullIfe && answer.sharedIsp == c.request.manualSharedIsp));
                isp.take(route, load(c.request));
            } else if(type == "1 raw") {
                CHECK((route == "realtime" && good == (isp.freeLites() > 0)));
                isp.raw += good;
            } else {
                if(type == "3 normal") normal.push_back(c.request), errors.insert(answer.error);
                CHECK((route == "realtime") == direct);
                CHECK(route.empty() == !good);
                if(type == "2 wide" && !good) refusedWide = std::max(refusedWide, load(c.request));
                if(direct || !good) continue;
                const bool sfeUsed = before.sfeUsed(0) || before.sfeUsed(1);
                CHECK(isp.take(route, load(c.request)));
                if(!sfeUsed) CHECK_FALSE(isp.sfeConflict);  // Left out: the allocator can give the IFE of an SFE input to another camera
                if(normal.empty()) before = isp;
                CHECK(isp.freeLites() >= 0);
                CHECK(route == (answer.fullIfe.empty() ? answer.sharedIsp : "full-ife:" + answer.fullIfe));
                if(type == "2 wide") CHECK((usesBps || answer.fullIfe.size() == 3));  // Two IFEs
                if(type == "3 normal") own += answer.sharedIsp.empty(), bps += usesBps;
            }
            if(normal.empty()) before = isp;
        }
        if(refusedWide > 0) {  // It had no two IFEs and no place on the BPS
            CHECK(before.freeIfe(0) + before.freeIfe(1) + before.freeIfe(2) < 2);
            CHECK((before.freeInputs() == 0 || before.loads[BPS] + refusedWide > LIMIT));
        }
        if(direct || normal.empty() || before.sfeUsed(0) || before.sfeUsed(1)) continue;  // Left out: see above
        REQUIRE(errors.size() == 1);                                                      // All or none
        if(count["0 manual"]) continue;                                                   // Next to a manual route the allocator does not try all plans
        CAPTURE(own, bps);
        if(!errors.count("")) {
            if(refusedWide == 0) CHECK_FALSE(before.fits(normal, 0, 9));  // Left out: a wide camera with another route can make room
            continue;
        }
        ++seen[bps ? "BPS" : "no BPS"];
        CHECK_FALSE(before.fits(normal, own + 1, bps ? 9 : 0));
        if(bps) CHECK_FALSE((before.fits(normal, 0, 0) || before.fits(normal, own, bps - 1)));
    }
    for(const char* each : {"0 manual", "1 raw", "1 raw refused", "2 wide", "2 wide refused", "3 normal", "3 normal refused", "BPS", "no BPS"}) {
        CAPTURE(each);
        CHECK(seen[each] > 0);
    }
}

TEST_CASE("each spelling of a route of the user has the same code, and each other route has another code") {
    std::map<int32_t, std::string> routes;
    for(unsigned seed = 0; seed < 1000; ++seed) {
        Rand r(seed);
        const auto m = randomManual(r);
        const auto encode = m.input.empty() ? dai::encodeFullIfeRoute : dai::encodeSharedIspRoute;
        const auto text = m.spell(r), plain = m.canonical().substr(m.input.empty() ? 9 : 0);
        CAPTURE(seed, text, plain);
        const auto got = encode(text);
        REQUIRE(got);
        CHECK(got == encode(plain));
        CHECK(routes.emplace(*got, plain).first->second == plain);
        CHECK(dai::ispRouteUsesBps(*got) == m.bps);
        CHECK(dai::ispRouteHasDedicatedFullIfe(*got) == m.input.empty());
    }
    CHECK(routes.size() == 7 + 4 * 7);  // Each choice of 3 IFEs, and each input with each choice of IFE 0, IFE 1 and BPS
    for(const char* bad : {"", "+", "3", "/", "ife0", "0,3", "00", "0,x"}) CHECK_FALSE(dai::encodeFullIfeRoute(bad));
    for(const char* bad : {"", "sfe0", "sfe0+", "sfe3+ife0", "ife0+sfe0", "sfe0+ife3", "sfe0+ife0+x"}) CHECK_FALSE(dai::encodeSharedIspRoute(bad));
}

TEST_CASE("the allocator answers for the sensors that are registered now") {
    auto& allocator = IspRouteAllocator::getInstance();
    std::map<int, IspSensorRequest> now;
    Rand r(1);
    int unknown = 0;
    for(int step = 0; step < 1000; ++step) {
        CAPTURE(step);
        const int socket = r.integer(0, 7);
        if(r.integer(0, 1)) {
            now[socket] = randomCamera(r, socket, !r.integer(0, 5)).request;
            allocator.registerSensor(now[socket]);
        } else {
            now.erase(socket);
            allocator.unregisterSensor(socket);
        }
        if(r.integer(0, 1)) continue;  // Two changes, one question
        Fleet fleet;
        for(const auto& [s, request] : now) fleet.push_back(request);
        const auto want = IspRouteAllocator::allocate(fleet);
        for(int s = 0; s < 8; ++s) {
            const auto got = allocator.resolve(s);
            if(now.count(s)) {
                CHECK(fields(got) == fields(want.at(s)));
            } else {
                CHECK((got.canonical.empty() && !got.error.empty()));
                ++unknown;
            }
        }
    }
    CHECK(unknown > 100);
}
