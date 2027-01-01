#include <filesystem>

#include "depthai/beta/device/LocalCalibrationOrigin.hpp"
#include "rig.hpp"
using dai::MultiDeviceExtrinsics;
using dai::beta::MultiDeviceCalibrationHandler;
using Graph = std::vector<MultiDeviceExtrinsics>;

namespace {
struct Forest {
    std::vector<std::string> id;
    std::vector<Pose> world;
    std::vector<S> socket;
    std::vector<size_t> tree;
    std::vector<std::pair<size_t, size_t>> edges;

    explicit Forest(Rand& r) {
        const size_t count = static_cast<size_t>(r.integer(2, 10));
        for(size_t i = 0; i < count; ++i) {
            const bool alone = i == 0 || r.integer(0, 4) == 0;
            const size_t parent = alone ? i : r.g() % i;
            id.push_back(std::to_string(r.g()));
            world.push_back(randomPose(r, 1000));
            socket.push_back(static_cast<S>(r.integer(0, 9)));
            tree.push_back(alone ? i : tree[parent]);
            if(!alone) edges.push_back(r.integer(0, 1) ? std::make_pair(i, parent) : std::make_pair(parent, i));
        }
        for(size_t i = edges.size(); i > 1; --i) std::swap(edges[i - 1], edges[r.g() % i]);
    }
    size_t indexOf(const std::string& device) const {
        return static_cast<size_t>(std::find(id.begin(), id.end(), device) - id.begin());
    }
    std::optional<size_t> originOf(size_t device) const {
        size_t smallest = device, size = 0;
        for(size_t i = 0; i < id.size(); ++i) {
            if(tree[i] != tree[device]) continue;
            ++size;
            if(id[i] < id[smallest]) smallest = i;
        }
        return size > 1 ? std::make_optional(smallest) : std::nullopt;
    }
};
MultiDeviceExtrinsics edge(
    const std::string& from, S fromSocket, const std::string& to, S toSocket, const dai::Extrinsics& link = {IDENTITY, {1, 0, 0}, S::CAM_A}) {
    MultiDeviceExtrinsics e{from, fromSocket, link};
    e.extrinsics.toDeviceId = to, e.extrinsics.toCameraSocket = toSocket;
    return e;
}
double linkError(const dai::Extrinsics& got, const Pose& expected, bool specification) {
    return poseError(dai::matrix::toVecMatrix4x4(got.getTransformationMatrix(specification, Unit::CENTIMETER)), expected.of(specification));
}
}  // namespace

TEST_CASE("a multi-device graph gives the true pose of each device in the frame of the smallest id") {
    Rand r(seeds(60));
    const double tolerance = 0.05;
    const Forest f(r);
    Graph graph;
    for(const auto& [a, b] : f.edges) {
        const auto unit = UNITS_PER_CM[static_cast<size_t>(r.integer(0, 4))];
        graph.push_back(edge(f.id[a], f.socket[a], f.id[b], f.socket[b], linkOf(relative(f.world[a], f.world[b]), f.socket[b], unit)));
    }
    const auto check = [&](const MultiDeviceCalibrationHandler& h) {
        CHECK(h.getGraph().size() == graph.size());
        for(size_t d = 0; d < f.id.size(); ++d) {
            const auto pose = h.getExtrinsicsToOrigin(f.id[d], f.socket[d]);
            const auto origin = f.originOf(d);
            REQUIRE(pose.has_value() == origin.has_value());
            CHECK(h.getDeviceSocket(f.id[d]) == (pose ? std::make_optional(f.socket[d]) : std::nullopt));
            if(!pose) continue;
            CHECK(linkError(*pose, relative(f.world[d], f.world[*origin]), false) < tolerance);
            CHECK((pose->toDeviceId == f.id[*origin] && pose->toCameraSocket == f.socket[*origin] && pose->lengthUnit == Unit::METER));
        }
        for(const auto& e : h.getGraph()) {
            const auto expected = relative(f.world[f.indexOf(e.fromDeviceId)], f.world[f.indexOf(e.extrinsics.toDeviceId)]);
            CHECK(largest({linkError(e.extrinsics, expected, false), linkError(e.extrinsics, expected, true)}) < tolerance);
        }
    };
    const MultiDeviceCalibrationHandler h(graph);
    check(h);
    CHECK(MultiDeviceCalibrationHandler(Graph(graph.rbegin(), graph.rend())).toJson() == h.toJson());
    check(MultiDeviceCalibrationHandler::fromJson(h.toJson()));
    MultiDeviceCalibrationHandler wire;
    REQUIRE(dai::utility::deserialize<dai::SerializationType::JSON>(dai::utility::serialize<dai::SerializationType::JSON>(h), wire));
    check(wire);
    dai::Pipeline p(false);
    p.setMultiDeviceCalibration(graph);
    for(const auto type : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON}) {
        dai::GlobalProperties properties;
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(p.getGlobalProperties(), type), properties, type));
        REQUIRE(properties.multiDeviceCalibration);
        check(MultiDeviceCalibrationHandler(*properties.multiDeviceCalibration));
        dai::beta::MultiDeviceCalibrationResult result, copy;
        result.graph = h.getGraph();
        result.passed = true, result.dataConfidence = r.real(0, 1), result.sampsonError = r.real(0, 1), result.info = "text";
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(result, type), copy, type));
        REQUIRE(copy.getHandler());
        check(*copy.getHandler());
        CHECK((copy.passed && copy.dataConfidence == result.dataConfidence && copy.sampsonError == result.sampsonError && copy.info == result.info));
        copy.graph.reset();
        CHECK_FALSE(copy.getHandler());
    }
}

TEST_CASE("extrinsics are equal in each unit, and differ when one part differs") {
    dai::Extrinsics a(IDENTITY, {100, 200, 300}, S::CAM_A);
    a.toDeviceId = "a", a.specTranslation = {1, 2, 3};
    for(const auto& [unit, perCm] : UNITS_PER_CM) {
        const auto b = a.withLengthUnit(unit);
        CAPTURE(unit);
        CHECK(b.isEqualExtrinsics(a, 1e-2f));
        CHECK_THAT(b.translation.z / perCm, WithinAbs(300, 1e-3));
        CHECK_THAT(b.specTranslation.z / perCm, WithinAbs(3, 1e-5));
        CHECK((b.lengthUnit == unit && b.toDeviceId == "a" && b.toCameraSocket == S::CAM_A && b.rotationMatrix == IDENTITY));
    }
    const std::vector<std::function<void(dai::Extrinsics&)>> changes = {[](auto& e) { e.rotationMatrix[1][2] = 0.01f; },
                                                                        [](auto& e) { e.translation.x = 101; },
                                                                        [](auto& e) { e.translation.z = -300; },
                                                                        [](auto& e) { e.toCameraSocket = S::CAM_B; },
                                                                        [](auto& e) { e.toDeviceId = "b"; },
                                                                        [](auto& e) { e.lengthUnit = Unit::FOOT; }};
    for(const auto& change : changes) {
        auto b = a;
        change(b);
        CHECK_FALSE(b.isEqualExtrinsics(a, 1e-3f));
        CHECK_FALSE(a.isEqualExtrinsics(b, 1e-3f));
    }
}

TEST_CASE("extrinsics with a matrix of a wrong size are refused") {
    const Rows m = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    CHECK(dai::Extrinsics(m, S::CAM_A).getInverseRotationMatrix() == IDENTITY);
    for(size_t row = 0; row < 6; ++row) {
        CAPTURE(row);
        const auto damage = [row](Rows all) {
            if(row < all.size())
                all[row].pop_back();
            else if(row == all.size())
                all.pop_back();
            else
                all.clear();
            return all;
        };
        CHECK_THROWS_WITH(dai::Extrinsics(damage(m), S::CAM_A), ContainsSubstring("must be 4x4"));
        CHECK_THROWS_AS(dai::Extrinsics(damage(IDENTITY), {}, S::CAM_A), std::runtime_error);
        dai::Extrinsics e(m, S::CAM_A);
        e.rotationMatrix = damage(IDENTITY);
        CHECK_FALSE(e.hasValidRotationMatrix());
        CHECK_THROWS_AS(e.getTransformationMatrix(), std::runtime_error);
        CHECK_THROWS_AS(e.getInverseRotationMatrix(), std::runtime_error);
    }
}

TEST_CASE("a graph file holds centimeters") {
    const MultiDeviceCalibrationHandler h(Graph{edge("b", S::CAM_B, "a", S::CAM_A, {IDENTITY, {1, 2, 3}, S::CAM_A, Unit::METER})});
    const auto link = h.toJson()["graph"][0]["extrinsics"];
    CHECK(link["translation"] == nlohmann::json{{"x", 100.f}, {"y", 200.f}, {"z", 300.f}});
    CHECK(link["lengthUnit"] == static_cast<int>(Unit::CENTIMETER));
    const auto file = std::filesystem::temp_directory_path() / ("law" + std::to_string(std::random_device{}()) + ".json");
    REQUIRE(h.toJsonFile(file));
    const auto read = [&] { return MultiDeviceCalibrationHandler(file).toJson(); };
    CHECK(read() == h.toJson());
    std::filesystem::remove(file);
    CHECK_THROWS_AS(read(), std::runtime_error);
    CHECK_THROWS_AS(MultiDeviceCalibrationHandler::fromJson(nlohmann::json::object()), nlohmann::json::exception);
}

TEST_CASE("a pipeline refuses a graph with one wrong property by name and keeps the graph it has") {
    const auto between = [](const std::string& from, const std::string& to) { return edge(from, S::CAM_A, to, S::CAM_A); };
    const Graph valid = {between("a", "b"), between("b", "c")};
    dai::Pipeline p(false);
    CHECK_FALSE(p.getMultiDeviceCalibration());
    p.setMultiDeviceCalibration({});
    CHECK(p.getMultiDeviceCalibration()->empty());
    p.setMultiDeviceCalibration(valid);
    const std::vector<std::pair<std::function<void(Graph&)>, std::string>> rows = {
        {[](Graph& g) { g[0].fromDeviceId = ""; }, "source device ID"},
        {[](Graph& g) { g[0].fromSocket = S::AUTO; }, "source socket"},
        {[](Graph& g) { g[1].extrinsics.toDeviceId = ""; }, "destination device ID"},
        {[](Graph& g) { g[1].extrinsics.toCameraSocket = S::AUTO; }, "destination socket"},
        {[](Graph& g) { g[0].extrinsics.lengthUnit = Unit::CUSTOM; }, "length unit"},
        {[](Graph& g) { g[0].extrinsics.rotationMatrix[0][0] = 2; }, "rotation"},
        {[](Graph& g) { g[0].extrinsics.rotationMatrix[0][0] = -1; }, "rotation"},
        {[](Graph& g) { g[0].extrinsics.rotationMatrix.pop_back(); }, "rotation"},
        {[](Graph& g) { g[0].extrinsics.translation.y = NAN; }, "extrinsics translation"},
        {[](Graph& g) { g[0].extrinsics.specTranslation.z = INFINITY; }, "specification translation"},
        {[](Graph& g) { g[0].extrinsics.toDeviceId = "a"; }, "different devices"},
        {[](Graph& g) { g.push_back(g[0]); }, "Duplicate"},
        {[&](Graph& g) { g.push_back(between("b", "a")); }, "Duplicate"},
        {[](Graph& g) { g[1].fromSocket = S::CAM_B; }, "multiple local"},
        {[](Graph& g) { g.push_back(g[0]), g[2].fromSocket = S::CAM_B; }, "multiple local"},
        {[&](Graph& g) { g.push_back(between("c", "a")); }, "cycle"}};
    for(const auto& [change, word] : rows) {
        auto graph = valid;
        change(graph);
        CHECK_THROWS_MATCHES(p.setMultiDeviceCalibration(graph), std::invalid_argument, Catch::Matchers::MessageMatches(ContainsSubstring(word)));
        CHECK(p.getMultiDeviceCalibration()->size() == 2);
    }
    CHECK_THROWS_AS(MultiDeviceCalibrationHandler(valid).getExtrinsicsToOrigin("a", S::CAM_B), std::invalid_argument);
    p.clearMultiDeviceCalibration();
    CHECK_FALSE(p.getMultiDeviceCalibration());
}

TEST_CASE("the local origin is the end of the chain on RVC4 and the smallest socket on RVC2") {
    const std::array<S, 3> sockets = {S::CAM_B, S::CAM_D, S::CAM_E};
    const std::array<S, 4> targets = {S::AUTO, S::CAM_B, S::CAM_D, S::CAM_E};
    std::map<S, int> accepted;
    using Answer = std::pair<S, std::string>;
    const auto read = [](const std::function<S()>& get) -> Answer {
        try {
            return {get(), ""};
        } catch(const std::runtime_error& error) {
            return {S::AUTO, error.what()};
        }
    };
    for(size_t n = 0; n < 64 * 8; ++n) {
        dai::EepromData data;
        for(size_t i = 0; i < 3; ++i)
            if(n >> i & 1) data.cameraData[sockets[i]].extrinsics = dai::Extrinsics(IDENTITY, {1, 0, 0}, targets[n >> (3 + 2 * i) & 3]);
        const auto present = [&](S s) { return data.cameraData.count(s) > 0; };
        const auto endOfChain = [&](S at) -> Answer {
            for(int step = 0; step < 4; ++step) {
                if(!present(at)) return {S::AUTO, "Invalid camera link"};
                const S next = data.cameraData[at].extrinsics.toCameraSocket;
                if(next == S::AUTO) return {at, ""};
                at = next;
            }
            return {S::AUTO, "Cyclic extrinsics"};
        };
        const auto first = std::find_if(sockets.begin(), sockets.end(), present);
        for(const bool rvc2 : {false, true}) {
            const auto local = dai::beta::describeLocalCalibration(data, rvc2 ? dai::Platform::RVC2 : dai::Platform::RVC4);
            for(const S s : sockets) {
                CAPTURE(n, rvc2, s);
                const Answer smallest = first == sockets.end() ? Answer{S::AUTO, "No camera data"} : Answer{*first, ""};
                const auto [origin, problem] = rvc2 ? smallest : endOfChain(s);
                const auto [answer, error] = read([&] { return local.originOf(s); });
                CHECK(answer == origin);
                CHECK(error.empty() == problem.empty());
                CHECK_THAT(error, ContainsSubstring(problem));
                const auto byHandler = [&] {
                    S found = S::AUTO;
                    dai::CalibrationHandler(data).getExtrinsicsToOrigin(s, false, found);
                    return found;
                };
                if(!rvc2) {
                    const auto [byHandlerOrigin, byHandlerError] = read(byHandler);
                    CHECK(byHandlerOrigin == origin);
                    CHECK(byHandlerError.empty() == problem.empty());
                }
                const MultiDeviceCalibrationHandler h(Graph{edge("other", S::CAM_A, "this", s)});
                std::string message;
                try {
                    h.validateLocalOrigin("this", local);
                } catch(const std::runtime_error& refused) {
                    message = refused.what();
                }
                const auto name = dai::toString(origin) + (rvc2 ? " (lowest-id socket)" : " (extrinsics chain root)");
                CHECK(message.empty() == (present(s) && origin == s));
                if(!present(s)) CHECK_THAT(message, ContainsSubstring("requires local calibration socket " + dai::toString(s)));
                if(present(s) && origin != s && origin != S::AUTO) {
                    CHECK_THAT(message, ContainsSubstring("graph expects socket " + dai::toString(s) + ", local calibration resolves to " + name));
                    auto withoutRule = local;
                    withoutRule.originRule = nullptr;
                    CHECK_THROWS_WITH(h.validateLocalOrigin("this", withoutRule), ContainsSubstring("resolves to " + dai::toString(origin) + "."));
                }
                accepted[s] += message.empty();
                CHECK_NOTHROW(h.validateLocalOrigin("not in the graph", local));
                CHECK_THROWS_WITH(h.validateLocalOrigin("this", dai::beta::describeLocalCalibration(std::nullopt, dai::Platform::RVC4)),
                                  ContainsSubstring("requires local calibration data"));
            }
        }
    }
    for(const S s : sockets) CHECK(accepted[s] > 20);
}
