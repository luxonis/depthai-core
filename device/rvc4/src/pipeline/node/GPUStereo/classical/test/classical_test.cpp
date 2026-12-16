// Standalone test harness for the classical stereo engine (not part of the firmware build).
//
//   classical_test src   --mode gpucpu|gpuonly [--size 1280x800]          print the formatted OpenCL source
//   classical_test run   --mode M --list frames.txt --outdir DIR [--stream] [--fif N] [--cache DIR]
//        frames.txt: one "id left.npy right.npy [fx baseline_mm]" per line (uint8 HxW .npy or raw .u8 + --size)
//        default: each frame alone (reset() + process(), the reference's run() on a fresh pipeline);
//        --stream: the whole list through submit()/wait() with N pipelines (history of frame k = k - N).
//        writes DIR/<id>_disp.npy, DIR/<id>_conf.npy (float32).
//   classical_test bench --mode M --list frames.txt [--frames 100] [--fif N] [--cache DIR]
//        throughput (frames-in-flight path), single-frame latency (process()), process CPU cores.
#include <CL/cl.h>
#include <sys/resource.h>
#include <sys/stat.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "../ClassicalStereo.hpp"

using classical::ClassicalStereo;
using classical::Config;
using classical::Mode;
using classical::Result;

namespace {

struct Img {
    int w = 0, h = 0;
    std::vector<uint8_t> px;
};

std::vector<char> readFile(const std::string& p) {
    std::ifstream f(p, std::ios::binary);
    if(!f) throw std::runtime_error("cannot open " + p);
    return std::vector<char>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// .npy (uint8, 2D, C order) or raw .u8 (size from --size)
Img loadImage(const std::string& p, int rw, int rh) {
    std::vector<char> b = readFile(p);
    Img im;
    if(b.size() > 10 && std::memcmp(b.data(), "\x93NUMPY", 6) == 0) {
        int major = (unsigned char)b[6];
        size_t hl, off;
        if(major == 1) {
            hl = (unsigned char)b[8] | ((unsigned char)b[9] << 8);
            off = 10;
        } else {
            hl = (unsigned char)b[8] | ((unsigned char)b[9] << 8) | ((unsigned char)b[10] << 16) | ((size_t)(unsigned char)b[11] << 24);
            off = 12;
        }
        std::string hdr(b.data() + off, hl);
        if(hdr.find("'|u1'") == std::string::npos) throw std::runtime_error(p + ": expected uint8 .npy");
        if(hdr.find("'fortran_order': True") != std::string::npos) throw std::runtime_error(p + ": fortran order");
        size_t s = hdr.find("'shape': (");
        if(s == std::string::npos) throw std::runtime_error(p + ": no shape");
        if(std::sscanf(hdr.c_str() + s + 10, "%d, %d", &im.h, &im.w) != 2) throw std::runtime_error(p + ": bad shape");
        size_t data = off + hl;
        if(b.size() - data != (size_t)im.w * im.h) throw std::runtime_error(p + ": size mismatch");
        im.px.assign(b.begin() + data, b.end());
    } else {
        if(b.size() != (size_t)rw * rh) throw std::runtime_error(p + ": raw size mismatch (use --size)");
        im.w = rw;
        im.h = rh;
        im.px.assign(b.begin(), b.end());
    }
    return im;
}

void saveNpyF32(const std::string& p, const float* d, int w, int h) {
    std::ostringstream hs;
    hs << "{'descr': '<f4', 'fortran_order': False, 'shape': (" << h << ", " << w << "), }";
    std::string hdr = hs.str();
    size_t tot = 10 + hdr.size() + 1;
    hdr.append((64 - tot % 64) % 64, ' ');
    hdr += '\n';
    std::ofstream f(p, std::ios::binary);
    f.write("\x93NUMPY\x01\x00", 8);
    uint16_t hl = (uint16_t)hdr.size();
    f.write(reinterpret_cast<const char*>(&hl), 2);
    f.write(hdr.data(), (std::streamsize)hdr.size());
    f.write(reinterpret_cast<const char*>(d), (std::streamsize)sizeof(float) * w * h);
    if(!f) throw std::runtime_error("write failed: " + p);
}

struct Frame {
    std::string id;
    Img l, r;
    float fx = 0, bl = 0;
};

std::vector<Frame> loadList(const std::string& list, int rw, int rh) {
    std::ifstream f(list);
    if(!f) throw std::runtime_error("cannot open " + list);
    std::vector<Frame> v;
    std::string line;
    while(std::getline(f, line)) {
        if(line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        Frame fr;
        std::string lp, rp;
        ss >> fr.id >> lp >> rp;
        ss >> fr.fx >> fr.bl;
        fr.l = loadImage(lp, rw, rh);
        fr.r = loadImage(rp, rw, rh);
        if(fr.l.w != fr.r.w || fr.l.h != fr.r.h) throw std::runtime_error(fr.id + ": left/right size differ");
        v.push_back(std::move(fr));
    }
    if(v.empty()) throw std::runtime_error("empty list " + list);
    return v;
}

void mkdirs(const std::string& p) {
    for(size_t i = 1; i <= p.size(); i++)
        if(i == p.size() || p[i] == '/') mkdir(p.substr(0, i).c_str(), 0755);
}

double cpuSeconds() {
    rusage u{};
    getrusage(RUSAGE_SELF, &u);
    return u.ru_utime.tv_sec + u.ru_utime.tv_usec * 1e-6 + u.ru_stime.tv_sec + u.ru_stime.tv_usec * 1e-6;
}

double nowMs() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

struct ClEnv {
    cl_context ctx = nullptr;
    cl_device_id dev = nullptr;
    std::string name;
    ClEnv() {
        cl_uint np = 0;
        if(clGetPlatformIDs(0, nullptr, &np) != CL_SUCCESS || !np) throw std::runtime_error("no OpenCL platform");
        std::vector<cl_platform_id> ps(np);
        clGetPlatformIDs(np, ps.data(), nullptr);
        for(cl_device_type t : {(cl_device_type)CL_DEVICE_TYPE_GPU, (cl_device_type)CL_DEVICE_TYPE_ALL}) {  // GPU first (as minicl)
            for(auto p : ps) {
                cl_uint nd = 0;
                if(clGetDeviceIDs(p, t, 0, nullptr, &nd) == CL_SUCCESS && nd) {
                    std::vector<cl_device_id> ds(nd);
                    clGetDeviceIDs(p, t, nd, ds.data(), nullptr);
                    dev = ds[0];
                    break;
                }
            }
            if(dev) break;
        }
        if(!dev) throw std::runtime_error("no OpenCL device");
        char b[256] = {0};
        clGetDeviceInfo(dev, CL_DEVICE_NAME, sizeof b - 1, b, nullptr);
        name = b;
        cl_int err = 0;
        ctx = clCreateContext(nullptr, 1, &dev, nullptr, nullptr, &err);  // no perf / priority hints (as the reference)
        if(err != CL_SUCCESS) throw std::runtime_error("clCreateContext " + std::to_string(err));
    }
    ~ClEnv() {
        if(ctx) clReleaseContext(ctx);
    }
};

std::string arg(int argc, char** argv, const char* k, const char* def = "") {
    for(int i = 2; i + 1 < argc; i++)
        if(!std::strcmp(argv[i], k)) return argv[i + 1];
    return def;
}
bool flag(int argc, char** argv, const char* k) {
    for(int i = 2; i < argc; i++)
        if(!std::strcmp(argv[i], k)) return true;
    return false;
}

Config makeConfig(int argc, char** argv, int w, int h) {
    Config c;
    std::string m = arg(argc, argv, "--mode", "gpucpu");
    if(m == "gpucpu")
        c.mode = Mode::GPU_CPU;
    else if(m == "gpuonly")
        c.mode = Mode::GPU_ONLY;
    else
        throw std::runtime_error("--mode gpucpu|gpuonly");
    c.width = w;
    c.height = h;
    c.framesInFlight = std::atoi(arg(argc, argv, "--fif", "0").c_str());
    c.kernelCacheDir = arg(argc, argv, "--cache", "");
    c.cpuThreads = std::atoi(arg(argc, argv, "--cpu-threads", "1").c_str());
    c.contextPerPipeline = !flag(argc, argv, "--shared-ctx");
    return c;
}

void parseSize(const std::string& s, int& w, int& h) {
    if(std::sscanf(s.c_str(), "%dx%d", &w, &h) != 2) throw std::runtime_error("--size WxH");
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if(argc < 2) {
            std::cerr << "usage: classical_test src|run|bench [options] (see source header)\n";
            return 2;
        }
        std::string cmd = argv[1];
        int rw = 1280, rh = 800;
        parseSize(arg(argc, argv, "--size", "1280x800"), rw, rh);
        if(cmd == "src") {
            std::cout << ClassicalStereo::kernelSource(makeConfig(argc, argv, rw, rh));
            return 0;
        }
        std::vector<Frame> frames = loadList(arg(argc, argv, "--list"), rw, rh);
        const int W = frames[0].l.w, H = frames[0].l.h;
        ClEnv env;
        Config cfg = makeConfig(argc, argv, W, H);
        double tb = nowMs();
        ClassicalStereo eng(env.ctx, env.dev, cfg);
        std::printf("device %s, %dx%d, mode %s, frames in flight %d, wave path %s, init %.0f ms\n", env.name.c_str(), W, H,
                    cfg.mode == Mode::GPU_CPU ? "gpucpu" : "gpuonly", eng.framesInFlight(), eng.adrenoWavePath() ? "qcom" : "portable", nowMs() - tb);
        std::printf("%s; %zu MiB per pipeline, budget %zu MiB, frames in flight %d of %d\n", eng.geometryInfo().c_str(), eng.pipelineBytes() >> 20,
                    eng.memoryBudget() >> 20, eng.framesInFlight(), eng.requestedFramesInFlight());
        if(cmd == "run") {
            std::string outdir = arg(argc, argv, "--outdir", ".");
            mkdirs(outdir);
            Result r;
            if(flag(argc, argv, "--stream")) {
                eng.reset();
                size_t next = 0, got = 0;
                while(got < frames.size()) {
                    while(next < frames.size() && eng.submit(frames[next].l.px.data(), frames[next].r.px.data(), frames[next].fx, frames[next].bl, next)) next++;
                    eng.wait(r);
                    const Frame& f = frames[r.userTag];
                    saveNpyF32(outdir + "/" + f.id + "_disp.npy", r.disparity.data(), r.width, r.height);
                    saveNpyF32(outdir + "/" + f.id + "_conf.npy", r.confidence.data(), r.width, r.height);
                    got++;
                }
            } else {
                for(const Frame& f : frames) {
                    eng.reset();
                    r = eng.process(f.l.px.data(), f.r.px.data(), f.fx, f.bl);
                    saveNpyF32(outdir + "/" + f.id + "_disp.npy", r.disparity.data(), r.width, r.height);
                    saveNpyF32(outdir + "/" + f.id + "_conf.npy", r.confidence.data(), r.width, r.height);
                    size_t valid = 0;
                    for(float d : r.disparity) valid += d > 0;
                    std::printf("%s: %.1f ms, valid %.1f %%\n", f.id.c_str(), r.latencyMs, 100.0 * valid / r.disparity.size());
                }
            }
            auto s = eng.stats();
            std::printf("done (%llu frames, cpu sgm avg %.2f ms, last D_eff %d)\n", (unsigned long long)s.frames, s.cpuSgmMsAvg, s.lastDeff);
            return 0;
        }
        if(cmd == "bench") {
            const int N = std::atoi(arg(argc, argv, "--frames", "100").c_str());
            Result r;
            // warm-up: every pipeline once
            for(int i = 0; i < 2 * eng.framesInFlight(); i++) {
                const Frame& f = frames[i % frames.size()];
                while(!eng.submit(f.l.px.data(), f.r.px.data(), f.fx, f.bl, i)) eng.wait(r);
            }
            while(eng.wait(r)) {
            }
            // throughput through the frames-in-flight path
            double lat = 0, latMax = 0;
            double c0 = cpuSeconds(), t0 = nowMs();
            int next = 0, got = 0;
            while(got < N) {
                while(next < N) {
                    const Frame& f = frames[next % frames.size()];
                    if(!eng.submit(f.l.px.data(), f.r.px.data(), f.fx, f.bl, next)) break;
                    next++;
                }
                eng.wait(r);
                lat += r.latencyMs;
                latMax = std::max(latMax, r.latencyMs);
                got++;
            }
            double t1 = nowMs(), c1 = cpuSeconds();
            const double msPerFrame = (t1 - t0) / N, cores = (c1 - c0) / ((t1 - t0) * 1e-3);
            // single-frame latency (process(), nothing else in flight)
            const int NL = std::min(N, 30);
            double sl = 0, sc0 = cpuSeconds(), st0 = nowMs();
            for(int i = 0; i < NL; i++) {
                const Frame& f = frames[i % frames.size()];
                Result x = eng.process(f.l.px.data(), f.r.px.data(), f.fx, f.bl);
                sl += x.latencyMs;
            }
            double st1 = nowMs(), sc1 = cpuSeconds();
            auto s = eng.stats();
            std::printf("BENCH mode=%s fif=%d frames=%d: %.2f ms/frame (%.1f FPS), cores %.2f, stream latency avg %.1f ms (max %.1f)\n",
                        cfg.mode == Mode::GPU_CPU ? "gpucpu" : "gpuonly", eng.framesInFlight(), N, msPerFrame, 1000.0 / msPerFrame, cores, lat / N, latMax);
            std::printf("BENCH single-frame latency (process) avg %.1f ms over %d, cores %.2f; cpu sgm avg %.2f ms\n", sl / NL, NL,
                        (sc1 - sc0) / ((st1 - st0) * 1e-3), s.cpuSgmMsAvg);
            return 0;
        }
        std::cerr << "unknown command " << cmd << "\n";
        return 2;
    } catch(const std::exception& e) {
        std::cerr << "ERROR: " << e.what() << "\n";
        return 1;
    }
}
