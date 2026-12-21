#include "DaiPtp.hpp"

#include <fcntl.h>
#include <linux/net_tstamp.h>
#include <linux/sockios.h>
#include <net/if.h>
#include <poll.h>
#include <signal.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <spdlog/spdlog.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>

#include "Timesync.hpp"
#include "camera/LuxonisSidechannel.hpp"
#include "pipeline/PipelineBuilder.hpp"
#include "utilities/PtpUtils.hpp"

namespace dai {
namespace gate {
namespace {

namespace dai_ptp {
enum Method : uint16_t { QUERY = 16, START = 17 };
enum Status : uint16_t { OK = 0, OS_PTP = 1, OLD_OS = 2 };
enum Os : uint8_t { OS_OFF = 0, OS_FRAMES = 1, OS_NO_FRAMES = 2 };  // /etc/luxonis-ptp.conf: no PTP, PTP for frames, PTP only
enum Role : uint8_t { NONE = 0, MASTER = 1, SLAVE = 2 };
enum State : uint8_t { STOPPED = 0, STARTING = 1, LOCKED = 2, FAILED = 3 };  // LOCKED: serving / slave within 1 us
#pragma pack(push, 1)
struct Info {  // QUERY reply
    uint8_t os;
    uint8_t role;
    uint8_t state;
    uint8_t domain;
    uint8_t mac[6];        // this device's eth0
    uint8_t masterMac[6];  // a slave's master
    int64_t offsetNs;      // a slave's last |offset|, -1 = none yet
};
struct Start {  // START call: run in this role (ptp4l restarts if role, domain or master differ, or it stopped)
    uint8_t role;
    uint8_t domain;
    uint8_t masterMac[6];
};
#pragma pack(pop)
static_assert(sizeof(Info) <= sizeof(Timesync::RpcPayload) && sizeof(Start) <= sizeof(Timesync::RpcPayload), "wire format");
}  // namespace dai_ptp

constexpr const char* kIface = "eth0";
constexpr const char* kConfPath = "/tmp/depthai-ptp4l.conf";
constexpr const char* kPtp4l = "/usr/sbin/ptp4l";
constexpr long long kLockedNs = 1000;
constexpr int kLockedSamples = 4;  // in a row within kLockedNs: 0.5 s at 8 Hz

void ptpLog(spdlog::level::level_enum level, const std::string& msg) {
    auto logger = PipelineBuilder::getInstance().getSystemLogger();
    if(logger) {
        logger->log(level, "PTP | {}", msg);
    } else {
        printf("PTP | %s\n", msg.c_str());
    }
}

std::string macString(const uint8_t* mac) {
    char s[18];
    snprintf(s, sizeof(s), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return s;
}

void readMac(uint8_t* mac) {
    std::ifstream f(std::string("/sys/class/net/") + kIface + "/address");
    std::string s;
    unsigned v[6] = {};
    if(f >> s && sscanf(s.c_str(), "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
        for(int i = 0; i < 6; i++) mac[i] = static_cast<uint8_t>(v[i]);
    }
}

bool setNicRole(bool master) {
    const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if(fd < 0) return false;
    struct ifreq ifr = {};
    strncpy(ifr.ifr_name, kIface, IFNAMSIZ - 1);
    struct hwtstamp_config cfg = {};
    cfg.tx_type = HWTSTAMP_TX_ON;
    cfg.rx_filter = master ? HWTSTAMP_FILTER_PTP_V2_DELAY_REQ : HWTSTAMP_FILTER_PTP_V2_SYNC;
    ifr.ifr_data = reinterpret_cast<char*>(&cfg);
    const bool ok = ioctl(fd, SIOCSHWTSTAMP, &ifr) == 0;
    const int err = errno;
    close(fd);
    if(!ok) ptpLog(spdlog::level::err, std::string("setting the NIC's PTP role failed: ") + strerror(err));
    return ok;
}

std::string configText(const dai_ptp::Start& s) {
    std::string c = "[global]\n";
    c += "domainNumber " + std::to_string(s.domain) + "\n";
    c += "network_transport L2\n"
         "time_stamping hardware\n"
         "ptp_minor_version 0\n"  // r8125 does not stamp PTP v2.1
         "tx_timestamp_timeout 300\n"
         "logAnnounceInterval -2\n"
         "logSyncInterval -3\n"
         "logMinDelayReqInterval -3\n"
         "step_threshold 1.0\n"  // a master that jumped (rebooted) is stepped to, not slewed
         "summary_interval -3\n"  // every Sync's offset (the lock check)
         "logging_level 6\n"
         "uds_address /var/run/ptp4l-dai\n"
         "uds_ro_address /var/run/ptp4l-dai-ro\n";
    if(s.role == dai_ptp::MASTER) {
        c += "serverOnly 1\n"
             "BMCA noop\n"
             "unicast_listen 1\n"
             "inhibit_multicast_service 1\n"
             "hybrid_e2e 1\n";  // Delay_Resp goes unicast only with it
    } else {
        c += "clientOnly 1\n"
             "clock_servo linreg\n"
             "unicast_master_table 1\n"
             "unicast_req_duration 60\n"  // linuxptp renews a grant at 3/4 of it: a restarted master is back within 45 s
             "\n[unicast_master_table]\n"
             "table_id 1\n"
             "logQueryInterval -2\n"
             "L2 "
             + macString(s.masterMac) + "\n";
    }
    return c;
}

class Instance {
   public:
    static Instance& get() {
        static Instance i;
        return i;
    }

    dai_ptp::Info info() {
        dai_ptp::Info info = {};
        info.os = getPtpServiceEnabled() ? (getPtpEnabled() ? dai_ptp::OS_FRAMES : dai_ptp::OS_NO_FRAMES) : dai_ptp::OS_OFF;
        std::lock_guard<std::mutex> lock(mtx);
        if(!macRead) {
            readMac(mac);
            macRead = true;
        }
        memcpy(info.mac, mac, sizeof(info.mac));
        info.role = wanted.role;
        info.domain = wanted.domain;
        memcpy(info.masterMac, wanted.masterMac, sizeof(info.masterMac));
        info.state = stateLocked();
        info.offsetNs = offsetNs;
        return info;
    }

    void request(const dai_ptp::Start& s) {
        std::call_once(threadOnce, [this] {
            wakeFd = eventfd(0, EFD_CLOEXEC);
            std::thread([this] { run(); }).detach();  // forks ptp4l and lives as long as the firmware (PDEATHSIG)
        });
        {
            std::lock_guard<std::mutex> lock(mtx);
            wanted = s;
            failed = false;
        }
        const uint64_t one = 1;
        if(write(wakeFd, &one, sizeof(one)) < 0) ptpLog(spdlog::level::err, "could not wake the PTP thread");
    }

    bool running() {
        std::lock_guard<std::mutex> lock(mtx);
        return wanted.role != dai_ptp::NONE && !failed;
    }

   private:
    uint8_t stateLocked() const {
        if(failed) return dai_ptp::FAILED;
        if(child < 0) return wanted.role == dai_ptp::NONE ? dai_ptp::STOPPED : dai_ptp::STARTING;
        if(current.role == dai_ptp::MASTER) return portState == "MASTER" ? dai_ptp::LOCKED : dai_ptp::STARTING;
        return portState == "SLAVE" && lockedSamples >= kLockedSamples ? dai_ptp::LOCKED : dai_ptp::STARTING;
    }

    void run() {
        std::string buf;
        for(;;) {
            struct pollfd fds[2] = {{wakeFd, POLLIN, 0}, {outFd, POLLIN, 0}};
            if(poll(fds, outFd >= 0 ? 2 : 1, -1) < 0) {
                if(errno != EINTR) ptpLog(spdlog::level::err, std::string("poll failed: ") + strerror(errno));
                continue;
            }
            if(fds[0].revents & POLLIN) {
                uint64_t v;
                if(read(wakeFd, &v, sizeof(v)) == sizeof(v)) apply();
            }
            if(outFd >= 0 && fds[1].revents != 0) {
                char chunk[1024];
                const ssize_t n = read(outFd, chunk, sizeof(chunk));
                if(n > 0) {
                    buf.append(chunk, static_cast<size_t>(n));
                    size_t pos;
                    while((pos = buf.find('\n')) != std::string::npos) {
                        onLine(buf.substr(0, pos));
                        buf.erase(0, pos + 1);
                    }
                } else if(n == 0 || (errno != EAGAIN && errno != EINTR)) {
                    buf.clear();
                    reap();
                }
            }
        }
    }

    void apply() {
        dai_ptp::Start s;
        {
            std::lock_guard<std::mutex> lock(mtx);
            s = wanted;
            if(child >= 0 && memcmp(&s, &current, sizeof(s)) == 0) return;
        }
        stopChild();
        if(s.role == dai_ptp::NONE) return;
        bool ok = setNicRole(s.role == dai_ptp::MASTER);
        if(ok) {
            std::ofstream f(kConfPath, std::ios::trunc);
            f << configText(s);
            f.close();
            ok = static_cast<bool>(f);
            if(!ok) ptpLog(spdlog::level::err, std::string("could not write ") + kConfPath);
        }
        ok = ok && startChild();
        std::lock_guard<std::mutex> lock(mtx);
        current = s;
        failed = !ok;
        if(ok) {
            ptpLog(spdlog::level::info,
                s.role == dai_ptp::MASTER ? fmt::format("ptp4l started as master, domain {}", s.domain)
                                          : fmt::format("ptp4l started as slave of {}, domain {}", macString(s.masterMac), s.domain));
        }
    }

    bool startChild() {
        int fds[2];
        if(pipe2(fds, O_CLOEXEC) != 0) {
            ptpLog(spdlog::level::err, std::string("pipe failed: ") + strerror(errno));
            return false;
        }
        static const char* const argv[] = {"ptp4l", "-i", kIface, "-f", kConfPath, "-m", "-q", nullptr};
        const pid_t parent = getpid();
        const pid_t pid = fork();
        if(pid == 0) {
            prctl(PR_SET_PDEATHSIG, SIGTERM);
            if(getppid() != parent) _exit(1);
            sigset_t none;
            sigemptyset(&none);
            sigprocmask(SIG_SETMASK, &none, nullptr);
            dup2(fds[1], STDOUT_FILENO);
            dup2(fds[1], STDERR_FILENO);
            execv(kPtp4l, const_cast<char* const*>(argv));
            _exit(127);
        }
        close(fds[1]);
        if(pid < 0) {
            close(fds[0]);
            ptpLog(spdlog::level::err, std::string("fork failed: ") + strerror(errno));
            return false;
        }
        fcntl(fds[0], F_SETFL, fcntl(fds[0], F_GETFL) | O_NONBLOCK);
        std::lock_guard<std::mutex> lock(mtx);
        child = pid;
        outFd = fds[0];
        portState.clear();
        lockedSamples = 0;
        offsetNs = -1;
        return true;
    }

    void stopChild() {
        pid_t pid;
        {
            std::lock_guard<std::mutex> lock(mtx);
            pid = child;
        }
        if(pid < 0) return;
        kill(pid, SIGTERM);
        bool gone = false;
        for(int i = 0; i < 100 && !gone; i++) {  // 1 s
            gone = waitpid(pid, nullptr, WNOHANG) == pid;
            if(!gone) usleep(10000);
        }
        if(!gone) {
            kill(pid, SIGKILL);
            waitpid(pid, nullptr, 0);
        }
        std::lock_guard<std::mutex> lock(mtx);
        close(outFd);
        outFd = -1;
        child = -1;
    }

    void reap() {
        pid_t pid;
        {
            std::lock_guard<std::mutex> lock(mtx);
            pid = child;
        }
        int status = 0;
        if(pid >= 0) waitpid(pid, &status, 0);
        ptpLog(spdlog::level::err, fmt::format("ptp4l exited ({})", WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status)));
        std::lock_guard<std::mutex> lock(mtx);
        close(outFd);
        outFd = -1;
        child = -1;
        failed = true;
    }

    void onLine(const std::string& line) {
        const auto colon = line.find("]: ");
        const std::string msg = colon == std::string::npos ? line : line.substr(colon + 3);
        long long offset = 0;
        int servo = 0;
        auto level = spdlog::level::debug;
        {
            std::lock_guard<std::mutex> lock(mtx);
            const auto to = msg.find(" to ");
            const auto on = msg.find(" on ", to == std::string::npos ? 0 : to);
            if(msg.rfind("port ", 0) == 0 && to != std::string::npos && on != std::string::npos) {
                portState = msg.substr(to + 4, on - to - 4);  // "port 1 (eth0): UNCALIBRATED to SLAVE on MASTER_CLOCK_SELECTED"
                lockedSamples = 0;
                level = spdlog::level::info;
            } else if(sscanf(msg.c_str(), "master offset %lld s%d", &offset, &servo) == 2) {
                offsetNs = std::llabs(offset);
                lockedSamples = servo == 2 && offsetNs < kLockedNs ? lockedSamples + 1 : 0;
            } else if(msg.find("timed out") != std::string::npos || msg.find("FAULT") != std::string::npos
                      || msg.find("failed") != std::string::npos) {
                level = spdlog::level::warn;
            }
        }
        ptpLog(level, "ptp4l: " + msg);
    }

    std::mutex mtx;
    std::once_flag threadOnce;
    int wakeFd = -1;
    dai_ptp::Start wanted = {};   // from the host
    dai_ptp::Start current = {};  // the running ptp4l's
    bool failed = false;
    pid_t child = -1;
    int outFd = -1;
    std::string portState;
    int lockedSamples = 0;  // servo-locked offsets within kLockedNs in a row
    long long offsetNs = -1;
    uint8_t mac[6] = {};
    bool macRead = false;
};

uint16_t onPtpCall(uint16_t method, const Timesync::RpcPayload& in, Timesync::RpcPayload& out) {
    if(method == dai_ptp::QUERY) {
        const auto info = Instance::get().info();
        memcpy(out.data(), &info, sizeof(info));
        return dai_ptp::OK;
    }
    if(method == dai_ptp::START) {
        dai_ptp::Start s;
        memcpy(&s, in.data(), sizeof(s));
        if(getPtpServiceEnabled()) return dai_ptp::OS_PTP;  // the OS runs ptp4l on this NIC
        const auto* camx = LuxonisSidechannel::tryGetInstance();
        if(camx == nullptr || !camx->parallelCameraStart) {
            ptpLog(spdlog::level::warn, "depthai's PTP needs a newer OS");
            return dai_ptp::OLD_OS;
        }
        Instance::get().request(s);
        return dai_ptp::OK;
    }
    return Timesync::RPC_UNKNOWN_METHOD;
}
[[maybe_unused]] const bool ptpRegistered = [] {
    Timesync::addRpcHandler(onPtpCall);
    return true;
}();

}  // namespace

bool getDaiPtpRunning() {
    return Instance::get().running();
}

}  // namespace gate
}  // namespace dai
