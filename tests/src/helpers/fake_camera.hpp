#pragma once
// A camera without hardware, in the process of the test: it answers the device search and speaks the device side of XLink over TCP.
// It runs no nodes: the test answers the remote calls and makes the messages of the device.
// Linux only: there each 127.x.y.z is a local address. Each FakeCamera takes its own, so programs that run at the same time do not see each other.
//
//   FakeCamera camera;                                  // Declare it before the device and the pipeline
//   camera.on("getUsbSpeed", dai::UsbSpeed::SUPER);     // The answer to a remote call: a value, or a function of the arguments that can throw
//   dai::Device device(camera.info());                  // Not dai::Device(): it searches for a real camera
//   ...
//   camera.send(FakeCamera::streamOf(*output), frame);  // A message from the output of a device node to its output queue
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <condition_variable>
#include <cstring>
#include <depthai/depthai.hpp>
#include <depthai/pipeline/datatype/StreamMessageParser.hpp>
#include <depthai/xlink/XLinkConstants.hpp>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <thread>

inline const int noReplay = unsetenv("DEPTHAI_REPLAY");  // A build for replay tests sets it for all tests: the device would play a recording

class FakeCamera {
   public:
    using Json = nlohmann::json;
    using Bytes = std::vector<uint8_t>;
    using Answer = std::function<Json(const Json& args)>;
    struct Call {
        std::string name;
        Json args;
    };
    struct RawError {  // An answer that throws it: the remote call itself fails, as for a function that the firmware does not have
        std::string text;
    };

    const XLinkPlatform_t platform;
    std::string ip, id;
    std::atomic<int> pings{0}, sessions{0}, resets{0};     // sessions: links that a host opened
    std::atomic<XLinkDeviceState_t> state{X_LINK_BOOTED};  // What the device search says
    std::atomic<bool> pipelineRunning{false};
    std::atomic<bool> waiting{false};       // It has a packet, but it is silent
    std::atomic<bool> visible{false};       // Answer a search without an address, also before the first session
    std::atomic<int> searches{0};           // That it answered
    std::atomic<int> interfaces{1};         // Networks between the camera and the host: it answers a search on each
    std::atomic<int64_t> clockOffsetNs{0};  // Clock of the camera minus clock of the host
    Bytes assetStorage;                     // Of the last pipeline

    explicit FakeCamera(XLinkPlatform_t platform = X_LINK_RVC4) : platform(platform) {
        for(auto name : {"DEPTHAI_DISABLE_STARTUP_NOTIFICATIONS", "DEPTHAI_DISABLE_CRASHDUMP_COLLECTION"}) setenv(name, "1", 1);
        setenv("DEPTHAI_TELEMETRY", "0", 0);  // Nothing goes to the servers of Luxonis
        std::random_device random;
        for(int i = 0; i < 100 && listener < 0; ++i) {
            const auto address = (127u << 24) | (random() % 0xFFFF00u + 2);
            close(search);
            search = bound(SOCK_DGRAM, address, 11491, false);
            if(search >= 0) listener = bound(SOCK_STREAM, address, 11490, true);
            const in_addr a{htonl(address)};
            ip = inet_ntoa(a);
        }
        broadcast = bound(SOCK_DGRAM, INADDR_LOOPBACK | 0xFFFFFFu, 11491, true);
        if(listener < 0 || broadcast < 0) throw std::runtime_error("no free loopback address");
        std::ostringstream name;
        name << "FAKE" << std::hex << std::uppercase << random() << random();
        id = name.str();
        setDefaults();
        searchThread = std::thread([this] { answerSearches(); });
        sessionThread = std::thread([this] { acceptHosts(); });
    }
    FakeCamera(const FakeCamera&) = delete;
    ~FakeCamera() {
        end();
        sessionThread.join();
        searchThread.join();
        for(int s : {listener, search, broadcast}) close(s);
    }

    dai::DeviceInfo info() const {  // Keep the id: without an id the host takes the first camera that answers
        return {ip, id, state, X_LINK_TCP_IP, platform, X_LINK_SUCCESS};
    }

    void on(const std::string& name, Answer answer) {
        std::lock_guard<std::mutex> lock(mtx);
        names[hash(name)] = name;
        answers[name] = std::move(answer);
    }
    void on(const std::string& name, const Json& value) {
        on(name, Answer([value](const Json&) { return value; }));
        std::lock_guard<std::mutex> lock(mtx);
        defaults[name] = value;  // The firmware sends a value of the right type also with an error
    }
    std::vector<Call> calls(const std::string& name = "") const {
        std::lock_guard<std::mutex> lock(mtx);
        std::vector<Call> found;
        for(const auto& c : log)
            if(name.empty() || c.name == name) found.push_back(c);
        return found;
    }
    Json lastArgs(const std::string& name) const {
        const auto all = calls(name);
        return all.empty() ? Json() : all.back().args;
    }

    void setCalibration(const dai::CalibrationHandler& calibration) {
        for(auto name : {"getCalibration", "readFromEeprom", "readFromEepromFactory"}) on(name, Json::array({true, "", calibration.getEepromData()}));
    }
    // One mode for each size. The first size is the size of the sensor
    static dai::CameraFeatures sensor(dai::CameraBoardSocket socket, dai::CameraSensorType type, const std::vector<std::pair<int, int>>& sizes) {
        dai::CameraFeatures f;
        f.socket = socket, f.sensorName = "FAKE", f.width = sizes.at(0).first, f.height = sizes.at(0).second, f.supportedTypes = {type};
        for(const auto& [w, h] : sizes) {
            dai::CameraSensorConfig config;
            config.width = w, config.height = h, config.minFps = 1, config.maxFps = 120, config.type = type, config.fov = dai::Rect(0, 0, 1, 1, true);
            f.configs.push_back(config);
        }
        return f;
    }

    // Streams: send() and receive() wait for the host. False or empty: the link is down
    bool send(const std::string& stream, const Bytes& data) {
        std::unique_lock<std::mutex> lock(mtx);
        auto& s = streams[stream];
        if(!s.open) {
            s.open = true;
            Header h = {};
            h.type = CREATE_STREAM_REQ, h.size = dai::device::XLINK_USB_BUFFER_MAX_SIZE * 16;
            strncpy(h.name, stream.c_str(), sizeof(h.name) - 1);
            write(h);
        }
        const int session = sessions;
        changed.wait(lock, [&] { return isLost(session) || (s.id && s.inFlight < 32); });
        if(isLost(session)) return false;
        ++s.inFlight;
        Header h = {};
        h.type = WRITE_REQ, h.stream = *s.id, h.size = static_cast<uint32_t>(data.size());
        return write(h, data.data());
    }
    bool send(const std::string& stream, const std::shared_ptr<dai::ADatatype>& message) {
        const auto data = message->data->getData();
        const auto metadata = dai::StreamMessageParser::serializeMetadata(message);
        Bytes all(data.begin(), data.end());
        all.insert(all.end(), metadata.begin(), metadata.end());
        return send(stream, all);
    }
    std::optional<Bytes> receive(const std::string& stream) {
        std::unique_lock<std::mutex> lock(mtx);
        auto& s = streams[stream];
        const int session = sessions;
        changed.wait(lock, [&] { return isLost(session) || !s.packets.empty(); });
        if(isLost(session)) return std::nullopt;
        const auto data = std::move(s.packets.front());
        s.packets.pop_front();
        Header h = {};
        h.type = READ_REL_REQ, h.stream = *s.id, h.size = static_cast<uint32_t>(data.size());
        write(h);
        return data;
    }
    std::shared_ptr<dai::ADatatype> receiveMessage(const std::string& stream) {
        const auto data = receive(stream);
        return data ? dai::StreamMessageParser::parseMessage(*data) : nullptr;
    }
    void sendLogs(const std::vector<dai::LogMessage>& messages) {
        send(dai::device::XLINK_CHANNEL_LOG, dai::utility::serialize(messages));
    }

    // For a thread that plays a device node: while(camera.waitForHost()) while(const auto data = camera.receive(stream)) ...
    bool waitForHost() {  // False: the camera ended
        std::unique_lock<std::mutex> lock(mtx);
        changed.wait(lock, [this] { return stopping || (online && socket >= 0); });
        return !stopping;
    }

    bool waitForPipeline(int& seen) {  // The next start of a pipeline, `seen` is the number of the last one. False: the camera ended
        std::unique_lock<std::mutex> lock(mtx);
        changed.wait(lock, [&] { return stopping || starts > seen; });
        seen = starts;
        return !stopping;
    }

    void waitForEnd(std::chrono::milliseconds limit) {  // Until the host closes the link
        std::unique_lock<std::mutex> lock(mtx);
        changed.wait_for(lock, limit, [&, session = sessions.load()] { return isLost(session); });
    }
    void drop() {  // The cable is out: the host gets no message. The camera stays away until restore()
        online = false;
        std::lock_guard<std::mutex> lock(mtx);
        if(socket >= 0) shutdown(socket, SHUT_RDWR);
        changed.notify_all();
    }
    void restore() {
        online = true;
    }
    void setSilent(bool on) {  // The link is open, but the camera does not answer
        std::lock_guard<std::mutex> lock(mtx);
        silent = on;
        changed.notify_all();
    }
    void end() {  // The camera is away for ever: waitForHost() returns false
        stopping = true;
        drop();
    }

    // Names of the streams of a pipeline: host -> input of a device node, output of a device node -> output queue
    static std::string streamOf(const dai::Node::Input& in) {
        return "__x_" + std::to_string(in.getParent().id) + "_" + in.getGroup() + "_" + in.getName();
    }
    static std::string streamOf(const dai::Node::Output& out) {
        return "__x_" + std::to_string(out.getParent().id) + "_" + out.getName();
    }
    dai::PipelineSchema schema() const {
        return lastArgs("setPipelineSchema").at(0).get<dai::PipelineSchema>();
    }
    std::map<std::string, Bytes> assets() const {  // "/pipeline/<key>" and "/node/<id>/<key>"
        std::map<std::string, Bytes> found;
        const auto all = lastArgs("setAssets");
        if(all.is_null()) return found;
        for(const auto& [name, a] : all.at(0).at("map").items()) {
            const auto start = assetStorage.begin() + a.at("offset").get<int>();
            found[name] = Bytes(start, start + a.at("size").get<int>());
        }
        return found;
    }

   private:
    enum Type : uint32_t {  // XLink/XLinkPrivateDefines.h
        WRITE_REQ,
        READ_REQ,
        READ_REL_REQ,
        CREATE_STREAM_REQ,
        CLOSE_STREAM_REQ,
        PING_REQ,
        RESET_REQ,
        REQUEST_LAST,
        READ_REL_SPEC_REQ = 24,
        READ_REL_SPEC_RESP = 27
    };
    struct Header {
        int32_t id;
        uint32_t type;
        char name[52];
        uint32_t tnsec, tsecLow, tsecHigh, stream, size, flags;  // Bit 0 of the flags: the request was good
    };
    struct Stream {
        bool open = false;  // For send()
        std::optional<uint32_t> id;
        int inFlight = 0;
        std::deque<Bytes> packets;
    };

    std::atomic<bool> online{true}, stopping{false};
    int search = -1, listener = -1, broadcast = -1, nextId = 1, starts = 0;
    std::atomic<int> socket{-1};
    bool silent = false;
    mutable std::mutex mtx;
    std::condition_variable changed;
    std::map<uint64_t, std::string> names;
    std::map<std::string, Answer> answers;
    std::map<std::string, Json> defaults;
    std::map<std::string, Stream> streams;
    std::vector<Call> log;
    std::thread searchThread, sessionThread;

    static uint64_t hash(const std::string& name) {  // nanorpc::core::hash_id
        uint64_t h = 1125899906842597;
        for(char c : name) h = 31 * h + c;
        return h;
    }
    static int bound(int type, uint32_t address, uint16_t port, bool shared) {
        const int s = ::socket(AF_INET, type, 0), on = 1;
        if(shared) setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
        sockaddr_in a = {};
        a.sin_family = AF_INET, a.sin_port = htons(port), a.sin_addr.s_addr = htonl(address);
        if(bind(s, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0 && (type == SOCK_DGRAM || listen(s, 8) == 0)) return s;
        close(s);
        return -1;
    }

    void setDefaults() {
        for(auto name : {"setLogLevel", "setSystemInformationLoggingRate", "enableCrashDump", "setTimesync", "onInit", "setPipelineSchema", "setAssets"})
            on(name, Json());
        on("getMxId", id);
        on("getOSVersion", "1.50.0");
        on("isRunning", true);
        on("sum", [](const Json& args) {  // The host uses it as an echo after a late answer
            int64_t sum = 0;
            for(const auto& n : args.at(0)) sum += n.get<int64_t>();
            return Json(sum);
        });
        on("hasCrashDump", false);
        on("getExternalFrameSyncRole", dai::ExternalFrameSyncRole::AUTO_DETECT);
        for(auto name : {"getCalibration", "readFromEeprom", "readFromEepromFactory"}) on(name, Json::array({false, "No calibration", dai::EepromData{}}));
        on("getConnectedCameraFeatures", std::vector<dai::CameraFeatures>{});
        on("isPipelineRunning", [this](const Json&) { return pipelineRunning.load(); });
        on("waitForDeviceReady", Json::array({true, ""}));
        on("buildPipeline", Json::array({true, ""}));
        on("startPipeline", [this](const Json&) {
            std::lock_guard<std::mutex> lock(mtx);
            pipelineRunning = true, ++starts;
            changed.notify_all();
            return Json();
        });
        on("readAssetStorageFromXLink", [this](const Json& args) {
            assetStorage.clear();
            while(assetStorage.size() < args.at(1)) {
                const auto part = receive(args.at(0));
                if(!part) throw std::runtime_error("the link is down");
                assetStorage.insert(assetStorage.end(), part->begin(), part->end());
            }
            return Json();
        });
    }

    static bool isBare(const std::string& name) {  // These calls have no {ok, error, value} around the value
        static const std::set<std::string> bare = {"clearCrashDump",
                                                   "getCrashDump",
                                                   "getEthernetLinkDuplex",
                                                   "getProperties",
                                                   "getState",
                                                   "overrideCameraFeatures",
                                                   "readCcmEepromRaw",
                                                   "setCalibration",
                                                   "setCameraTuningBlob",
                                                   "setProperties",
                                                   "setSippBufferSize",
                                                   "setCameraSocketTuningBlobs",
                                                   "writeCcmEepromRaw",
                                                   "setSippDmaBufferSize",
                                                   "setXLinkRateLimit",
                                                   "setMultiDeviceCalibration"};
        return bare.count(name) > 0;
    }

    Json execute(const Json& request) {  // nanorpc: {protocol, 1 = request, function, arguments} -> {protocol, 2 = response, 1 = good, value}
        Call call{"?" + request.at(2).dump(), request.at(3)};
        Answer answer;
        Json fallback;
        {
            std::lock_guard<std::mutex> lock(mtx);
            const auto name = names.find(request.at(2).get<uint64_t>());
            if(name != names.end()) call.name = name->second, answer = answers.at(call.name), fallback = defaults[call.name];
            log.push_back(call);
        }
        try {
            if(!answer) throw RawError{"Function not found."};
            try {
                const Json value = answer(call.args);
                return Json::array({1, 2, 1, isBare(call.name) ? value : Json::array({true, "", value})});
            } catch(const RawError&) {
                throw;
            } catch(const std::exception& e) {
                if(isBare(call.name)) throw;
                return Json::array({1, 2, 1, Json::array({false, e.what(), fallback})});
            }
        } catch(const RawError& e) {
            return Json::array({1, 2, 0, e.text});
        } catch(const std::exception& e) {
            return Json::array({1, 2, 0, e.what()});
        }
    }

    bool isLost(int session) const {
        return socket < 0 || sessions != session;
    }

    // The caller has the lock. False: the socket is closed. The read of the session finds this too
    bool write(Header h, const uint8_t* data = nullptr) {
        const auto now = std::chrono::steady_clock::now().time_since_epoch().count() + clockOffsetNs;
        const uint64_t seconds = now / 1000000000;
        h.tnsec = now % 1000000000, h.tsecLow = static_cast<uint32_t>(seconds), h.tsecHigh = seconds >> 32;
        if(h.id == 0) h.id = nextId++;
        const auto all = [this](const uint8_t* p, size_t n) {
            ssize_t k = 1;
            for(; n > 0 && k > 0; p += k, n -= k) k = std::max<ssize_t>(0, ::send(socket, p, n, MSG_NOSIGNAL));
            return k > 0;
        };
        return all(reinterpret_cast<const uint8_t*>(&h), sizeof(h)) && (data == nullptr || all(data, h.size));
    }

    void session(int s) {
        Header h;
        while(recv(s, &h, sizeof(h), MSG_WAITALL) == sizeof(h)) {
            Bytes data(h.type == WRITE_REQ ? h.size : 0);
            if(!data.empty() && recv(s, data.data(), data.size(), MSG_WAITALL) != static_cast<ssize_t>(data.size())) return;
            std::unique_lock<std::mutex> lock(mtx);
            waiting = silent;
            changed.wait(lock, [this] { return !silent || !online; });
            waiting = false;
            const bool restart = data == Bytes{1, 0, 0, 0} && streams[dai::device::XLINK_CHANNEL_WATCHDOG].id == h.stream;  // For the bootloader
            const std::string name(h.name, strnlen(h.name, sizeof(h.name)));
            if(h.type == CREATE_STREAM_REQ || h.type == CREATE_STREAM_REQ + REQUEST_LAST + 1) {
                for(auto& [other, stream] : streams)
                    if(other != name && stream.id == h.stream) stream = {};  // The host gives the number of a closed stream to a new one
                streams[name].id = h.stream;
            }
            for(auto& [streamName, stream] : streams) {
                if(stream.id != h.stream) continue;
                if(h.type == READ_REL_REQ || h.type == READ_REL_SPEC_REQ) --stream.inFlight;
                if(h.type != WRITE_REQ) continue;
                if(streamName == dai::device::XLINK_CHANNEL_WATCHDOG) {
                    ++pings;
                    Header release = {};
                    release.type = READ_REL_REQ, release.stream = h.stream, release.size = h.size;
                    write(release);
                } else {
                    stream.packets.push_back(std::move(data));
                    break;  // Only one stream has this number
                }
            }
            if(h.type == RESET_REQ) ++resets;  // Before the answer: the host can continue after it
            if(h.type < REQUEST_LAST || h.type == READ_REL_SPEC_REQ) {
                Header response = h;
                response.type = h.type == READ_REL_SPEC_REQ ? READ_REL_SPEC_RESP : h.type + REQUEST_LAST + 1, response.flags = 1;
                write(response);
            }
            changed.notify_all();
            if(restart || h.type == RESET_REQ) return;
        }
    }

    void acceptHosts() {
        while(!stopping) {
            pollfd p = {listener, POLLIN, 0};
            if(poll(&p, 1, 5) <= 0) continue;
            const int s = accept(listener, nullptr, nullptr), on = 1;
            setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
            {
                std::lock_guard<std::mutex> lock(mtx);
                for(auto& [name, stream] : streams) stream = {};
                ++sessions;
                socket = s;
            }
            changed.notify_all();
            if(online) {
                std::thread rpc([this] {
                    const auto stream = dai::device::XLINK_CHANNEL_MAIN_RPC;
                    while(const auto request = receive(stream))
                        if(!send(stream, Json::to_msgpack(execute(Json::from_msgpack(*request))))) break;
                });
                session(s);
                {
                    std::lock_guard<std::mutex> lock(mtx);
                    socket = -1;
                }
                changed.notify_all();
                rpc.join();
                pipelineRunning = false;
            }
            std::lock_guard<std::mutex> lock(mtx);
            socket = -1;
            close(s);
        }
    }

    void answerSearches() {
        struct Reply {  // The two forms of the answer: XLink, src/pc/protocols/tcpip_host.cpp
            uint32_t command;
            char id[32];
            uint32_t state, protocol, platform, ports;
        } reply = {};
        strncpy(reply.id, id.c_str(), sizeof(reply.id) - 1);
        const bool rvc2 = platform == X_LINK_MYRIAD_X;
        reply.command = rvc2 ? 1 : 4, reply.protocol = 4, reply.platform = 4;
        while(!stopping) {
            pollfd sockets[2] = {{search, POLLIN, 0}, {broadcast, POLLIN, 0}};
            poll(sockets, 2, 20);
            for(const auto& p : sockets) {
                uint32_t command = 0;
                sockaddr_in from = {};
                socklen_t length = sizeof(from);
                if(!(p.revents & POLLIN) || recvfrom(p.fd, &command, sizeof(command), 0, reinterpret_cast<sockaddr*>(&from), &length) != 4) continue;
                const bool asked = p.fd == search || visible || (sessions > 0 && socket < 0);  // A host stops a search at 64 answers, also of other programs
                if(!online || !asked) continue;
                if(command == 3) state = X_LINK_BOOTLOADER;  // The host asks for a restart
                if(command != 1) continue;
                static const std::map<XLinkDeviceState_t, uint32_t> states = {{X_LINK_BOOTED, 1},
                                                                              {X_LINK_UNBOOTED, 2},
                                                                              {X_LINK_BOOTLOADER, 3},
                                                                              {X_LINK_FLASH_BOOTED, 4},
                                                                              {X_LINK_GATE, 5},
                                                                              {X_LINK_GATE_BOOTED, 6},
                                                                              {X_LINK_GATE_SETUP, 7}};
                reply.state = states.at(state), ++searches;
                for(int n = 0; n < interfaces; ++n)
                    sendto(search, &reply, rvc2 ? offsetof(Reply, protocol) : sizeof(reply), 0, reinterpret_cast<sockaddr*>(&from), length);
            }
        }
    }
};
