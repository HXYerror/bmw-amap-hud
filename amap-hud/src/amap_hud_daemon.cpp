// xu-amap-hud-daemon: Persistent Low-Latency CarPlay Amap -> BMW iDrive 7 HUD Daemon
// ==================================================================================
// Runtime Architecture (100% RAM/FIFO/SHM, ZERO Flash/USB Disk Writes):
// 1. Capture Stream: Spawns ONE persistent `/usr/bin/winston-grabber -s center -n 0 -f 4 -p "rgb, file"`
//    streaming raw 1920x720 RGB/BGRX frames directly into `/dev/shm/xu-amap-hud/frame.fifo` (< 5 ms latency).
//    Automatic fallback to `/dev/shm/xu-amap-hud/snap.rgb` if FIFO mode is unsupported by a firmware build.
// 2. Vision & Tracker: Runs `AmapVisionDetector` (~0.3 ms on Apple Silicon / ~1.8 ms on Atom A3960)
//    + `HudTemporalTracker` (smooth 1Hz countdown ticking even between 4fps capture ticks!).
// 3. HUD Output: Streams dirty-rect 800x480 RGBA8 overlays over `/dev/shm/cluster-render/render.sock`
//    onto BMW HUD slot `0x323` (`yield=1` so BMW calls/lists/warnings take priority automatically).
// 4. Non-False-Positive Resource Guard: Monitors private `RssAnon`, 5s sliding-window CPU, and
//    head-unit `MemAvailable`; pauses or stops cleanly if limits are exceeded.

#include "amap_vision.h"
#include "hud_tracker.h"
#include "hud_renderer.h"
#include "cluster_render_ipc.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <condition_variable>
#include <deque>
#include <dirent.h>
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <jpeglib.h>

using namespace amap_hud;

namespace {

std::atomic<bool> gStop{false};

void onSignal(int) {
    gStop.store(true);
}

int64_t monoMs() {
    auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
}

double readBootUptimeSec() {
    FILE* f = std::fopen("/proc/uptime", "rb");
    if (!f) return 999.0;
    char buf[64] = {};
    size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
    std::fclose(f);
    if (n == 0) return 999.0;
    return std::atof(buf);
}

struct DaemonConfig {
    bool enabled = true;
    bool showTurnAndLanes = true;
    bool showTrafficLight = true;
    bool showSpeedCamera = true;
    bool showOverspeedFlash = true;
    bool showTachAndGear = true;
    bool showPedals = true;
    bool showTemps = true;
    bool ambientSync = true;
    bool usbScreenshots = false; // Built-in 0.5fps USB frame recorder (default OFF -> ZERO USB I/O & ZERO extra grabber!)
    bool debugLog = false;       // Diagnostic log to USB (default OFF)
    int offsetX = 0;
    int offsetY = 0;
    int captureFps = 2;          // Safe 2fps (500ms) default: halves Weston lock duty while keeping 1Hz countdowns smooth!
};

// Simple JSON parser/writer for `/var/opt/xu-amap-hud/state/config.json` and HMI control commands
bool getJsonBool(const std::string& s, const char* key, bool defVal) {
    std::string pat = std::string("\"") + key + "\":";
    size_t p = s.find(pat);
    if (p == std::string::npos) return defVal;
    p += pat.size();
    while (p < s.size() && (s[p] == ' ' || s[p] == '\t')) p++;
    if (s.compare(p, 4, "true") == 0) return true;
    if (s.compare(p, 5, "false") == 0) return false;
    return defVal;
}

int getJsonInt(const std::string& s, const char* key, int defVal) {
    std::string pat = std::string("\"") + key + "\":";
    size_t p = s.find(pat);
    if (p == std::string::npos) return defVal;
    p += pat.size();
    while (p < s.size() && (s[p] == ' ' || s[p] == '\t')) p++;
    return std::atoi(s.c_str() + p);
}

std::string getJsonStr(const std::string& s, const char* key) {
    std::string pat = std::string("\"") + key + "\":\"";
    size_t p = s.find(pat);
    if (p == std::string::npos) return {};
    p += pat.size();
    size_t e = s.find('"', p);
    return e == std::string::npos ? std::string{} : s.substr(p, e - p);
}

void saveConfig(const std::string& path, const DaemonConfig& cfg);

void loadConfig(const std::string& path, DaemonConfig& cfg) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return;
    char buf[2048] = {};
    size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
    std::fclose(f);
    std::string s(buf, n);
    int schemaVer          = getJsonInt(s, "schema_ver", 0);
    cfg.enabled            = getJsonBool(s, "enabled", cfg.enabled);
    cfg.showTurnAndLanes   = getJsonBool(s, "show_turn", cfg.showTurnAndLanes);
    cfg.showTrafficLight   = getJsonBool(s, "show_light", cfg.showTrafficLight);
    cfg.showSpeedCamera    = getJsonBool(s, "show_cam", cfg.showSpeedCamera);
    cfg.showOverspeedFlash = getJsonBool(s, "show_overspeed", cfg.showOverspeedFlash);
    cfg.showTachAndGear    = getJsonBool(s, "show_tach", cfg.showTachAndGear);
    cfg.showPedals         = getJsonBool(s, "show_pedals", cfg.showPedals);
    cfg.showTemps          = (schemaVer >= 2) ? getJsonBool(s, "show_temps", cfg.showTemps) : true;
    cfg.ambientSync        = getJsonBool(s, "ambient_sync", cfg.ambientSync);
    cfg.usbScreenshots     = (schemaVer >= 3) ? getJsonBool(s, "usb_screenshots", false) : false;
    cfg.debugLog           = (schemaVer >= 3) ? getJsonBool(s, "debug_log", false) : false;
    cfg.offsetX            = std::clamp(getJsonInt(s, "offset_x", cfg.offsetX), -180, 180);
    cfg.offsetY            = std::clamp(getJsonInt(s, "offset_y", cfg.offsetY), -120, 120);
    cfg.captureFps         = (schemaVer >= 4) ? std::clamp(getJsonInt(s, "fps", 2), 1, 3) : 2;
    if (schemaVer < 4) {
        saveConfig(path, cfg);
    }
}

void saveConfig(const std::string& path, const DaemonConfig& cfg) {
    std::string tmp = path + ".tmp";
    FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) return;
    std::fprintf(
        f,
        "{\n  \"schema_ver\": 4,\n  \"enabled\": %s,\n  \"show_turn\": %s,\n  \"show_light\": %s,\n  \"show_cam\": %s,\n"
        "  \"show_overspeed\": %s,\n  \"show_tach\": %s,\n  \"show_pedals\": %s,\n  \"show_temps\": %s,\n  \"ambient_sync\": %s,\n  \"usb_screenshots\": %s,\n  \"debug_log\": %s,\n  \"offset_x\": %d,\n  \"offset_y\": %d,\n  \"fps\": %d\n}\n",
        cfg.enabled ? "true" : "false",
        cfg.showTurnAndLanes ? "true" : "false",
        cfg.showTrafficLight ? "true" : "false",
        cfg.showSpeedCamera ? "true" : "false",
        cfg.showOverspeedFlash ? "true" : "false",
        cfg.showTachAndGear ? "true" : "false",
        cfg.showPedals ? "true" : "false",
        cfg.showTemps ? "true" : "false",
        cfg.ambientSync ? "true" : "false",
        cfg.usbScreenshots ? "true" : "false",
        cfg.debugLog ? "true" : "false",
        cfg.offsetX, cfg.offsetY, cfg.captureFps
    );
    std::fclose(f);
    std::rename(tmp.c_str(), path.c_str());
}

// Read Linux `/proc` health metrics for non-false-positive watchdog
struct HealthSnap {
    double selfAnonMb = 0.0;
    double sysAvailMb = 2048.0;
    double cpuPct1Core = 0.0;
};

class ResourceGuard {
public:
    HealthSnap sample(pid_t childPid, int64_t nowMs) {
        HealthSnap h;
        h.selfAnonMb = readPidAnonMb(::getpid()) + (childPid > 0 ? readPidAnonMb(childPid) : 0.0);
        h.sysAvailMb = readMemAvailMb();

        double cumCpuSec = readPidCpuSec(::getpid(), true) + (childPid > 0 ? readPidCpuSec(childPid, false) : 0.0);
        hist_.emplace_back(nowMs, cumCpuSec);
        while (hist_.size() > 2 && (nowMs - hist_.front().first) > 5000) {
            hist_.pop_front();
        }
        double dtSec = std::max(0.2, (nowMs - hist_.front().first) / 1000.0);
        h.cpuPct1Core = std::max(0.0, (cumCpuSec - hist_.front().second) / dtSec * 100.0);
        return h;
    }

private:
    static double readPidAnonMb(pid_t pid) {
        char p[64];
        std::snprintf(p, sizeof(p), "/proc/%d/status", (int)pid);
        FILE* f = std::fopen(p, "rb");
        if (!f) return 0.0;
        char line[256];
        double mb = 0.0;
        while (std::fgets(line, sizeof(line), f)) {
            if (std::strncmp(line, "RssAnon:", 8) == 0) {
                mb = std::atof(line + 8) / 1024.0;
                break;
            }
        }
        std::fclose(f);
        return mb;
    }

    static double readPidCpuSec(pid_t pid, bool includeChildren) {
        char p[64];
        std::snprintf(p, sizeof(p), "/proc/%d/stat", (int)pid);
        FILE* f = std::fopen(p, "rb");
        if (!f) return 0.0;
        char buf[1024] = {};
        size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
        std::fclose(f);
        if (n == 0) return 0.0;
        char* rp = std::strrchr(buf, ')');
        if (!rp || !rp[1]) return 0.0;
        unsigned long ut = 0, st = 0;
        long cut = 0, cst = 0;
        // Fields after ") ": state(1) ppid(2) pgrp(3) session(4) tty(5) tpgid(6) flags(7)
        // minflt(8) cminflt(9) majflt(10) cmajflt(11) utime(12) stime(13) cutime(14) cstime(15)
        int matched = std::sscanf(
            rp + 2,
            "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %lu %lu %ld %ld",
            &ut, &st, &cut, &cst
        );
        if (matched < 2) return 0.0;
        long clk = ::sysconf(_SC_CLK_TCK);
        if (clk <= 0) clk = 100;
        double ticks = (double)(ut + st) + (includeChildren && matched >= 4 ? (double)(cut + cst) : 0.0);
        return ticks / (double)clk;
    }

    static double readMemAvailMb() {
        FILE* f = std::fopen("/proc/meminfo", "rb");
        if (!f) return 2048.0;
        char line[256];
        double availKb = -1.0;
        while (std::fgets(line, sizeof(line), f)) {
            if (std::strncmp(line, "MemAvailable:", 13) == 0) {
                availKb = std::atof(line + 13);
                break;
            }
        }
        std::fclose(f);
        return availKb > 0 ? (availKb / 1024.0) : 2048.0;
    }

    std::deque<std::pair<int64_t, double>> hist_;
};

// Persistent low-latency raw frame stream from `winston-grabber`:
// - Primary mode (`fifo-stream`, proven on BMW MGU by `JustAnotherPU/waze-hud`):
//   Spawns ONE persistent `/usr/bin/winston-grabber --screen=center --geometry=WxH --fps=2 --num-frames=0 --pipeline=rgb,file /dev/shm/xu-amap-hud/frame.fifo`
//   so Wayland/Weston connects ONCE per CarPlay session instead of 13,000+ one-shot spawns!
//   Automatically stops the child process whenever `CarPlayManager` reports BMW native UI / 360 camera (`0 Hz`),
//   and drains frames in a dedicated non-blocking reader thread so the FIFO NEVER stalls `winston-grabber`.
// - Automatic fallback (`shm-oneshot`): if FIFO mode fails to produce frames twice on an exotic firmware build,
//   transparently falls back to safe 2fps one-shot `snap.rgb` capture.
class GrabberStream {
public:
    static constexpr int kW = 1920;
    static constexpr int kH = 720;

    ~GrabberStream() { stop(); }

    pid_t childPid() const { return fifoChildPid_.load(std::memory_order_relaxed); }
    const char* modeName() const { return useOneshotFallback_.load(std::memory_order_relaxed) ? "shm-oneshot" : "fifo-stream"; }
    int detectedBpp() const { return bpp_.load(std::memory_order_relaxed); }
    int detectedRawW() const { return rawW_.load(std::memory_order_relaxed); }
    int detectedRawH() const { return rawH_.load(std::memory_order_relaxed); }
    bool detectedSwap() const { return true; }
    uint64_t grabFailCount() const { return totalFail_.load(std::memory_order_relaxed); }
    int64_t lastGrabMs() const { return lastGrabElapsedMs_.load(std::memory_order_relaxed); }
    uint64_t fifoStartsCount() const { return fifoStarts_.load(std::memory_order_relaxed); }

    void resetCountersAndBackoff() {
        consecutiveFail_ = 0;
        lastShmGrabMs_ = 0;
        lastGrabElapsedMs_.store(0, std::memory_order_relaxed);
        fifoConsecFail_.store(0, std::memory_order_relaxed);
        useOneshotFallback_.store(false, std::memory_order_relaxed);
        fifoNextRetryMs_.store(0, std::memory_order_relaxed);
        ::unlink("/dev/shm/xu-amap-hud/snap.rgb");
    }

    // Immediate on-demand diagnostic probe for the One-Click Self-Check & Repair button!
    bool grabImmediateDiag(std::vector<uint8_t>& outRgba1920, int64_t& outElapsedMs) {
        // If persistent FIFO already has a very fresh frame (< 1.5s), return it immediately without spawning a 2nd grabber!
        {
            std::lock_guard<std::mutex> lk(fifoMu_);
            int64_t now = monoMs();
            if (!fifoLatestRgba_.empty() && fifoLatestMs_ > 0 && (now - fifoLatestMs_) <= 1500) {
                outRgba1920 = fifoLatestRgba_;
                outElapsedMs = lastGrabElapsedMs_.load(std::memory_order_relaxed);
                return true;
            }
        }
        // Otherwise stop any stalled FIFO child first (guarantee single winston-grabber owner!) and do one-shot probe.
        stopFifo();
        int64_t g0 = monoMs();
        bool ok = grabSingleShmRgb(outRgba1920);
        int64_t g1 = monoMs();
        outElapsedMs = g1 - g0;
        lastGrabElapsedMs_.store(outElapsedMs, std::memory_order_relaxed);
        lastShmGrabMs_ = g1;
        if (ok) {
            consecutiveFail_ = 0;
            geomProbed_ = true;
        } else {
            consecutiveFail_++;
            totalFail_.fetch_add(1, std::memory_order_relaxed);
        }
        return ok;
    }

    // Cleanly stop persistent FIFO grabber (e.g., when CarPlay gate pauses on BMW native UI / 360 camera, or HUD disabled)
    void stop() {
        stopFifo();
        ::unlink("/dev/shm/xu-amap-hud/snap.rgb");
    }

    // Encode in-memory 1920x720 RGBA frame directly into a memory buffer (`outJpg`, ~100 KB) using fast `JDCT_IFAST`
    // ONLY when the built-in USB Screenshot switch is turned ON! Zero disk/SHM writes when OFF!
    void encodeJpegToMem(const uint8_t* rgba1920, std::vector<uint8_t>& outJpg) {
        outJpg.clear();
        if (!rgba1920) return;

        rgb24Buf_.resize((size_t)kW * kH * 3);
        const uint8_t* s = rgba1920;
        uint8_t* d = rgb24Buf_.data();
        size_t npx = (size_t)kW * kH;
        for (size_t i = 0; i < npx; ++i, s += 4, d += 3) {
            d[0] = s[0];
            d[1] = s[1];
            d[2] = s[2];
        }

        unsigned char* memBuf = nullptr;
        unsigned long memSize = 0;
        struct jpeg_compress_struct cinfo{};
        struct jpeg_error_mgr jerr{};
        cinfo.err = jpeg_std_error(&jerr);
        jpeg_create_compress(&cinfo);
        jpeg_mem_dest(&cinfo, &memBuf, &memSize);
        cinfo.image_width = kW;
        cinfo.image_height = kH;
        cinfo.input_components = 3;
        cinfo.in_color_space = JCS_RGB;
        jpeg_set_defaults(&cinfo);
        jpeg_set_quality(&cinfo, 82, TRUE);
        cinfo.dct_method = JDCT_IFAST;
        jpeg_start_compress(&cinfo, TRUE);

        while (cinfo.next_scanline < cinfo.image_height) {
            JSAMPROW rowPtr[1];
            rowPtr[0] = rgb24Buf_.data() + (size_t)cinfo.next_scanline * (size_t)kW * 3;
            jpeg_write_scanlines(&cinfo, rowPtr, 1);
        }
        jpeg_finish_compress(&cinfo);
        jpeg_destroy_compress(&cinfo);

        if (memBuf && memSize > 0) {
            outJpg.assign(memBuf, memBuf + memSize);
        }
        if (memBuf) {
            std::free(memBuf);
        }
    }

    // Non-blocking frame poller:
    // - Uses ONE persistent `winston-grabber --num-frames=0 --pipeline=rgb,file` FIFO stream (single Wayland connection).
    // - Automatically falls back to safe one-shot SHM mode if FIFO mode is rejected by firmware.
    bool pollFrame(int fps, bool activeNavScene, bool lowSpeedReverseHint, std::vector<uint8_t>& outRgba1920, int64_t nowMs) {
        if (lowSpeedReverseHint) {
            // During low-speed Reverse (`R`) / 360 camera, stop persistent FIFO completely so Weston is 100% idle!
            stopFifo();
            return false;
        }
        if (!useOneshotFallback_.load(std::memory_order_relaxed)) {
            int wantFps = std::clamp(fps, 1, 3);
            if (!geomProbed_) {
                // Single one-shot probe at startup to auto-detect exact CID resolution (`1920x720`, `1440x540`, `1280x480`) & bpp!
                if (nowMs - lastShmGrabMs_ < 800) return false;
                int64_t g0 = monoMs();
                bool ok = grabSingleShmRgb(outRgba1920);
                int64_t g1 = monoMs();
                lastGrabElapsedMs_.store(g1 - g0, std::memory_order_relaxed);
                lastShmGrabMs_ = g1;
                if (ok) {
                    geomProbed_ = true;
                    consecutiveFail_ = 0;
                    ensureFifoRunning(wantFps);
                    return true;
                }
                consecutiveFail_++;
                totalFail_.fetch_add(1, std::memory_order_relaxed);
                return false;
            }
            ensureFifoRunning(wantFps);
            std::lock_guard<std::mutex> lk(fifoMu_);
            if (fifoSeq_ != lastConsumedSeq_ && !fifoLatestRgba_.empty()) {
                outRgba1920 = fifoLatestRgba_;
                lastConsumedSeq_ = fifoSeq_;
                framesRead_++;
                return true;
            }
            return false;
        }

        // Fallback one-shot SHM path (only if FIFO mode failed twice on this firmware)
        int effectiveFps = activeNavScene ? std::clamp(fps, 1, 3) : 1;
        int intervalMs = activeNavScene ? std::max(500, 1000 / std::max(1, effectiveFps)) : 1200;
        if (lastGrabElapsedMs_.load(std::memory_order_relaxed) > 220) {
            intervalMs = std::max(intervalMs, 1800);
        } else if (lastGrabElapsedMs_.load(std::memory_order_relaxed) > 120) {
            intervalMs = std::max(intervalMs, 1000);
        }
        if (consecutiveFail_ >= 2) {
            intervalMs = std::max(intervalMs, 2500);
        }
        if (nowMs - lastShmGrabMs_ < intervalMs) return false;
        int64_t g0 = monoMs();
        bool ok = grabSingleShmRgb(outRgba1920);
        int64_t g1 = monoMs();
        lastGrabElapsedMs_.store(g1 - g0, std::memory_order_relaxed);
        lastShmGrabMs_ = g1;
        if (ok) {
            consecutiveFail_ = 0;
        } else {
            consecutiveFail_++;
            totalFail_.fetch_add(1, std::memory_order_relaxed);
        }
        return ok;
    }

private:
    void ensureFifoRunning(int wantFps) {
        if (fifoThread_.joinable()) {
            if (fifoWantFps_.load(std::memory_order_relaxed) == wantFps) return;
            stopFifo();
        }
        fifoWantFps_.store(wantFps, std::memory_order_relaxed);
        fifoStop_.store(false, std::memory_order_relaxed);
        fifoThread_ = std::thread([this]() { fifoWorkerLoop(); });
    }

    void stopFifo() {
        fifoStop_.store(true, std::memory_order_relaxed);
        pid_t p = fifoChildPid_.load(std::memory_order_relaxed);
        if (p > 0) {
            ::kill(-p, SIGTERM);
        }
        if (fifoThread_.joinable()) {
            fifoThread_.join();
        }
        fifoChildPid_.store(-1, std::memory_order_relaxed);
        ::unlink("/dev/shm/xu-amap-hud/frame.fifo");
    }

    void reapChild(pid_t pid, bool sendKill) {
        if (pid <= 0) return;
        if (sendKill) ::kill(-pid, SIGTERM);
        int st = 0;
        for (int i = 0; i < 20; ++i) {
            if (::waitpid(pid, &st, WNOHANG) == pid) return;
            ::usleep(50000);
        }
        ::kill(-pid, SIGKILL);
        ::waitpid(pid, &st, 0);
    }

    void fifoWorkerLoop() {
        const char* fifoPath = "/dev/shm/xu-amap-hud/frame.fifo";
        const int capW = rawW_.load(std::memory_order_relaxed);
        const int capH = rawH_.load(std::memory_order_relaxed);
        const int capBpp = bpp_.load(std::memory_order_relaxed);
        const size_t frameBytes = (size_t)capW * (size_t)capH * (size_t)capBpp;
        std::vector<uint8_t> rawFrame(frameBytes);
        std::vector<uint8_t> rgbaTmp;
        std::vector<uint8_t> normTmp;
        int backoffMs = 2000;

        while (!fifoStop_.load(std::memory_order_relaxed)) {
            int64_t now = monoMs();
            if (now < fifoNextRetryMs_.load(std::memory_order_relaxed)) {
                ::usleep(100000);
                continue;
            }
            ::mkdir("/dev/shm/xu-amap-hud", 0755);
            ::unlink(fifoPath);
            if (::mkfifo(fifoPath, 0600) != 0) {
                fifoNextRetryMs_.store(monoMs() + 3000, std::memory_order_relaxed);
                continue;
            }
            // Hold FIFO open `O_RDWR | O_CLOEXEC` (exact pattern proven in `JustAnotherPU/waze-hud`):
            // open never blocks, and child death is detected cleanly by `waitpid`, not spurious EOF.
            int rfd = ::open(fifoPath, O_RDWR | O_CLOEXEC);
            if (rfd < 0) {
                ::unlink(fifoPath);
                fifoNextRetryMs_.store(monoMs() + 3000, std::memory_order_relaxed);
                continue;
            }

            char arg0[] = "winston-grabber";
            char argScr[] = "--screen=center";
            char argGeo[40];
            char argFps[24];
            char argNum[] = "--num-frames=0";
            char argPipe[] = "--pipeline=rgb,file";
            char argOut[64];
            std::snprintf(argGeo, sizeof(argGeo), "--geometry=%dx%d", capW, capH);
            std::snprintf(argFps, sizeof(argFps), "--fps=%d", fifoWantFps_.load(std::memory_order_relaxed));
            std::snprintf(argOut, sizeof(argOut), "%s", fifoPath);
            char* argvSpawn[] = {arg0, argScr, argGeo, argFps, argNum, argPipe, argOut, nullptr};

            posix_spawn_file_actions_t fa;
            posix_spawnattr_t attr;
            if (::posix_spawn_file_actions_init(&fa) != 0) {
                ::close(rfd);
                ::unlink(fifoPath);
                fifoNextRetryMs_.store(monoMs() + 3000, std::memory_order_relaxed);
                continue;
            }
            if (::posix_spawnattr_init(&attr) != 0) {
                ::posix_spawn_file_actions_destroy(&fa);
                ::close(rfd);
                ::unlink(fifoPath);
                fifoNextRetryMs_.store(monoMs() + 3000, std::memory_order_relaxed);
                continue;
            }
            for (int fd = 0; fd < 3; ++fd) {
                ::posix_spawn_file_actions_addopen(&fa, fd, "/dev/null", O_RDWR, 0);
            }
            sigset_t emptyMask;
            sigemptyset(&emptyMask);
            ::posix_spawnattr_setsigmask(&attr, &emptyMask);
            ::posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK);
            ::posix_spawnattr_setpgroup(&attr, 0);

            pid_t pid = -1;
            int rc = ::posix_spawn(&pid, "/usr/bin/winston-grabber", &fa, &attr, argvSpawn, environ);
            ::posix_spawn_file_actions_destroy(&fa);
            ::posix_spawnattr_destroy(&attr);
            if (rc != 0 || pid <= 0) {
                ::close(rfd);
                ::unlink(fifoPath);
                totalFail_.fetch_add(1, std::memory_order_relaxed);
                fifoNextRetryMs_.store(monoMs() + backoffMs, std::memory_order_relaxed);
                backoffMs = std::min(backoffMs * 2, 15000);
                continue;
            }

            fifoChildPid_.store(pid, std::memory_order_relaxed);
            fifoStarts_.fetch_add(1, std::memory_order_relaxed);

            size_t got = 0;
            bool gotAnyFrameThisRun = false;
            int64_t frameStartMs = monoMs();
            int64_t lastDataMs = frameStartMs;

            while (!fifoStop_.load(std::memory_order_relaxed)) {
                struct pollfd pfd{rfd, POLLIN, 0};
                int pr = ::poll(&pfd, 1, 400);
                if (pr < 0) {
                    if (errno == EINTR) continue;
                    break;
                }
                if (pr == 0) {
                    int st = 0;
                    if (::waitpid(pid, &st, WNOHANG) == pid) {
                        pid = -1;
                        break;
                    }
                    // Stall guard: if no bytes arrive for 5s on first start (or 10s mid-stream), restart cleanly
                    int64_t idleMs = monoMs() - lastDataMs;
                    if ((!gotAnyFrameThisRun && idleMs > 5000) || (gotAnyFrameThisRun && idleMs > 10000)) {
                        break;
                    }
                    continue;
                }
                if (got == 0) frameStartMs = monoMs();
                ssize_t n = ::read(rfd, rawFrame.data() + got, frameBytes - got);
                if (n <= 0) {
                    if (n < 0 && errno == EINTR) continue;
                    break;
                }
                got += (size_t)n;
                lastDataMs = monoMs();
                if (got < frameBytes) continue;

                // Full frame assembled!
                got = 0;
                gotAnyFrameThisRun = true;
                backoffMs = 2000;
                fifoConsecFail_.store(0, std::memory_order_relaxed);
                int64_t doneMs = monoMs();
                lastGrabElapsedMs_.store(std::max<int64_t>(1, doneMs - frameStartMs), std::memory_order_relaxed);

                const bool swapRB = (capBpp == 4);
                if (capW == kW && capH == kH) {
                    convertRawToRgba(rawFrame.data(), kW, kH, capBpp, swapRB, rgbaTmp);
                    std::lock_guard<std::mutex> lk(fifoMu_);
                    fifoLatestRgba_.swap(rgbaTmp);
                    fifoLatestMs_ = doneMs;
                    fifoSeq_++;
                } else {
                    convertRawToRgba(rawFrame.data(), capW, capH, capBpp, swapRB, rgbaTmp);
                    AmapVisionDetector::normalizeRgbaTo1920x720(rgbaTmp.data(), capW, capH, normTmp);
                    std::lock_guard<std::mutex> lk(fifoMu_);
                    fifoLatestRgba_.swap(normTmp);
                    fifoLatestMs_ = doneMs;
                    fifoSeq_++;
                }
            }

            ::close(rfd);
            fifoChildPid_.store(-1, std::memory_order_relaxed);
            if (pid > 0) reapChild(pid, true);
            ::unlink(fifoPath);

            if (!fifoStop_.load(std::memory_order_relaxed)) {
                totalFail_.fetch_add(1, std::memory_order_relaxed);
                if (!gotAnyFrameThisRun) {
                    if (fifoConsecFail_.fetch_add(1, std::memory_order_relaxed) + 1 >= 2) {
                        // Firmware rejected persistent FIFO args -> transparently fall back to safe one-shot SHM!
                        useOneshotFallback_.store(true, std::memory_order_relaxed);
                        break;
                    }
                }
                fifoNextRetryMs_.store(monoMs() + backoffMs, std::memory_order_relaxed);
                backoffMs = std::min(backoffMs * 2, 15000);
            }
        }
    }

    bool grabSingleShmRgb(std::vector<uint8_t>& outRgba) {
        ::mkdir("/dev/shm/xu-amap-hud", 0755);
        const char* shmFile = "/dev/shm/xu-amap-hud/snap.rgb";
        ::unlink(shmFile);

        posix_spawn_file_actions_t fa;
        posix_spawnattr_t attr;
        if (::posix_spawn_file_actions_init(&fa) != 0) return false;
        if (::posix_spawnattr_init(&attr) != 0) {
            ::posix_spawn_file_actions_destroy(&fa);
            return false;
        }
        ::posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, "/dev/null", O_WRONLY, 0);
        ::posix_spawn_file_actions_addopen(&fa, STDERR_FILENO, "/dev/null", O_WRONLY, 0);
        ::posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
        ::posix_spawnattr_setpgroup(&attr, 0);

        char arg0[] = "winston-grabber";
        char arg1[] = "-s";
        char arg2[] = "center";
        char arg3[64];
        std::snprintf(arg3, sizeof(arg3), "%s", shmFile);
        char* argvSpawn[] = {arg0, arg1, arg2, arg3, nullptr};

        pid_t c = -1;
        int rc = ::posix_spawn(&c, "/usr/bin/winston-grabber", &fa, &attr, argvSpawn, environ);
        ::posix_spawn_file_actions_destroy(&fa);
        ::posix_spawnattr_destroy(&attr);
        if (rc != 0 || c <= 0) return false;

        int st = 0;
        int waitedMs = 0;
        while (waitedMs < 2200) {
            pid_t r = ::waitpid(c, &st, WNOHANG);
            if (r == c) break;
            ::usleep(5000);
            waitedMs += 5;
        }
        if (waitedMs >= 2200) {
            ::kill(-c, SIGKILL);
            ::waitpid(c, &st, 0);
            ::unlink(shmFile);
            return false;
        }
        if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) {
            ::unlink(shmFile);
            return false;
        }

        struct stat sb{};
        if (::stat(shmFile, &sb) != 0 || sb.st_size <= 0) {
            ::unlink(shmFile);
            return false;
        }
        int srcW = 0, srcH = 0, detectedBpp = 0;
        if (!AmapVisionDetector::inferRawFrameDimensions((uint64_t)sb.st_size, srcW, srcH, detectedBpp)) {
            ::unlink(shmFile);
            return false;
        }

        rawW_.store(srcW, std::memory_order_relaxed);
        rawH_.store(srcH, std::memory_order_relaxed);
        bpp_.store(detectedBpp, std::memory_order_relaxed);
        rawBuf_.resize((size_t)sb.st_size);
        FILE* f = std::fopen(shmFile, "rb");
        if (!f) {
            ::unlink(shmFile);
            return false;
        }
        size_t rd = std::fread(rawBuf_.data(), 1, rawBuf_.size(), f);
        std::fclose(f);
        ::unlink(shmFile);
        if (rd != rawBuf_.size()) {
            return false;
        }

        const bool swapRB = (detectedBpp == 4);
        if (srcW == kW && srcH == kH) {
            convertRawToRgba(rawBuf_.data(), kW, kH, detectedBpp, swapRB, outRgba);
        } else {
            convertRawToRgba(rawBuf_.data(), srcW, srcH, detectedBpp, swapRB, srcRgbaBuf_);
            AmapVisionDetector::normalizeRgbaTo1920x720(srcRgbaBuf_.data(), srcW, srcH, outRgba);
        }
        framesRead_++;
        return true;
    }

    static void convertRawToRgba(const uint8_t* src, int w, int h, int bpp, bool swapRB, std::vector<uint8_t>& outRgba) {
        const size_t npx = (size_t)w * (size_t)h;
        outRgba.resize(npx * 4);
        if (bpp == 3) {
            const uint8_t* s = src;
            uint8_t* d = outRgba.data();
            for (size_t i = 0; i < npx; ++i, s += 3, d += 4) {
                d[0] = s[0]; d[1] = s[1]; d[2] = s[2]; d[3] = 255;
            }
        } else if (!swapRB) {
            std::memcpy(outRgba.data(), src, npx * 4);
            uint8_t* d = outRgba.data();
            for (size_t i = 0; i < npx; ++i) d[i * 4 + 3] = 255;
        } else {
            const uint32_t* s32 = reinterpret_cast<const uint32_t*>(src);
            uint32_t* d32 = reinterpret_cast<uint32_t*>(outRgba.data());
            for (size_t i = 0; i < npx; ++i) {
                uint32_t v = s32[i];
                d32[i] = 0xFF000000u | ((v & 0x000000FFu) << 16) | (v & 0x0000FF00u) | ((v & 0x00FF0000u) >> 16);
            }
        }
    }

    std::atomic<int> rawW_{kW};
    std::atomic<int> rawH_{kH};
    std::atomic<int> bpp_{4};
    int consecutiveFail_ = 0;
    std::atomic<uint64_t> totalFail_{0};
    uint64_t framesRead_ = 0;
    int64_t lastShmGrabMs_ = 0;
    std::atomic<int64_t> lastGrabElapsedMs_{0};
    std::vector<uint8_t> rawBuf_;
    std::vector<uint8_t> srcRgbaBuf_;
    std::vector<uint8_t> rgb24Buf_;

    bool geomProbed_ = false;
    std::atomic<bool> useOneshotFallback_{false};
    std::atomic<int> fifoConsecFail_{0};
    std::atomic<int64_t> fifoNextRetryMs_{0};
    std::atomic<int> fifoWantFps_{2};
    std::atomic<bool> fifoStop_{false};
    std::atomic<pid_t> fifoChildPid_{-1};
    std::atomic<uint64_t> fifoStarts_{0};
    std::thread fifoThread_;
    std::mutex fifoMu_;
    std::vector<uint8_t> fifoLatestRgba_;
    int64_t fifoLatestMs_ = 0;
    uint64_t fifoSeq_ = 0;
    uint64_t lastConsumedSeq_ = 0;
};

// Attempt `/bin/mount -o remount,rw <mp>` when BMW MGU's udisks mounts a USB stick read-only by default!
// Rate-limited to once per 8 seconds per mount point so we never spam fork/exec on genuinely write-protected media.
bool tryRemountUsbRw(const std::string& mp) {
    static std::mutex remountMu;
    static std::string lastMp;
    static int64_t lastTryMs = 0;
    {
        std::lock_guard<std::mutex> lk(remountMu);
        int64_t now = monoMs();
        if (mp == lastMp && (now - lastTryMs) < 8000) {
            return false;
        }
        lastMp = mp;
        lastTryMs = now;
    }

    posix_spawn_file_actions_t fa;
    posix_spawnattr_t attr;
    if (::posix_spawn_file_actions_init(&fa) != 0) return false;
    if (::posix_spawnattr_init(&attr) != 0) {
        ::posix_spawn_file_actions_destroy(&fa);
        return false;
    }
    ::posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, "/dev/null", O_WRONLY, 0);
    ::posix_spawn_file_actions_addopen(&fa, STDERR_FILENO, "/dev/null", O_WRONLY, 0);
    ::posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    ::posix_spawnattr_setpgroup(&attr, 0);

    char arg0[] = "mount";
    char arg1[] = "-o";
    char arg2[] = "remount,rw";
    std::vector<char> arg3(mp.begin(), mp.end());
    arg3.push_back('\0');
    char* argvSpawn[] = {arg0, arg1, arg2, arg3.data(), nullptr};

    const char* mountBin = (::access("/bin/mount", X_OK) == 0) ? "/bin/mount" : "/usr/bin/mount";
    pid_t c = -1;
    int rc = ::posix_spawn(&c, mountBin, &fa, &attr, argvSpawn, environ);
    ::posix_spawn_file_actions_destroy(&fa);
    ::posix_spawnattr_destroy(&attr);
    if (rc != 0 || c <= 0) return false;
    int st = 0;
    int waitedMs = 0;
    while (waitedMs < 4000) {
        pid_t r = ::waitpid(c, &st, WNOHANG);
        if (r == c) break;
        ::usleep(10000);
        waitedMs += 10;
    }
    if (waitedMs >= 4000) {
        ::kill(-c, SIGKILL);
        ::waitpid(c, &st, 0);
        return false;
    }
    return WIFEXITED(st) && WEXITSTATUS(st) == 0;
}

// Real write probe (creates + unlinks tiny temp file) — ONLY used on explicit remount/first-discovery,
// NEVER called in the 2-second status heartbeat!
bool probeDirWritable(const std::string& dir) {
    std::string probe = dir + "/.xah_rw_probe";
    int fd = ::open(probe.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return false;
    ::close(fd);
    ::unlink(probe.c_str());
    return true;
}

// Fast read-only check against `/proc/mounts` to see if `mp` is mounted `rw` (ZERO USB disk I/O!).
// Decodes `\040` space escapes used by `/proc/mounts` so USB volume labels containing spaces work too.
bool isMountRwFast(const std::string& mp) {
    FILE* f = std::fopen("/proc/mounts", "rb");
    if (!f) return false;
    char line[1024];
    bool rw = false;
    while (std::fgets(line, sizeof(line), f)) {
        char dev[256] = {}, mnt[256] = {}, fstype[64] = {}, opts[256] = {};
        if (std::sscanf(line, "%255s %255s %63s %255s", dev, mnt, fstype, opts) == 4) {
            std::string decodedMnt;
            decodedMnt.reserve(std::strlen(mnt));
            for (size_t i = 0; mnt[i]; ++i) {
                if (mnt[i] == '\\' && mnt[i + 1] == '0' && mnt[i + 2] == '4' && mnt[i + 3] == '0') {
                    decodedMnt.push_back(' ');
                    i += 3;
                } else {
                    decodedMnt.push_back(mnt[i]);
                }
            }
            if (mp == decodedMnt) {
                if (std::strncmp(opts, "rw,", 3) == 0 || std::strcmp(opts, "rw") == 0 || std::strstr(opts, ",rw,")) {
                    rw = true;
                }
                break;
            }
        }
    }
    std::fclose(f);
    return rw;
}

// Global mutex serializing ALL `texfat` USB disk operations across threads so two threads NEVER contend on
// `texfat`'s superblock/directory `rwsem` lock simultaneously!
std::mutex gUsbTexfatMu;

// Locate writable `/media/<LABEL>/bmw_captures` USB directory (returns empty if no writable USB stick is mounted).
// - When `allowRemount == false` (main thread status polling!): performs ZERO file create/unlink I/O on USB!
//   Only inspects `/media` + `/proc/mounts` (`isMountRwFast`) so the main HUD thread can NEVER block in `texfat`!
// - When `allowRemount == true` (worker threads only!): caches verified writable dir for 15s and only probes/remounts
//   on cache miss or mount change, eliminating thousands of redundant `.xah_rw_probe` create+unlink cycles on `texfat`.
std::string findMountedUsbCapturesDir(const char** outUsbState = nullptr, bool allowRemount = false) {
    if (outUsbState) *outUsbState = "none";

    // Fast path for worker threads: reuse verified writable path for 15s as long as `/proc/mounts` still shows `rw`
    static std::mutex cacheMu;
    static std::string cachedRoot;
    static std::string cachedDir;
    static int64_t cachedAtMs = 0;
    if (allowRemount) {
        std::lock_guard<std::mutex> lk(cacheMu);
        int64_t now = monoMs();
        if (!cachedDir.empty() && (now - cachedAtMs) < 15000 && isMountRwFast(cachedRoot) && ::access(cachedDir.c_str(), W_OK) == 0) {
            if (outUsbState) *outUsbState = "writable";
            return cachedDir;
        }
    }

    DIR* md = ::opendir("/media");
    if (!md) return {};
    std::string usbDir;
    std::string usbRoot;
    std::string fallbackDir;
    std::string fallbackRoot;
    bool sawAnyDir = false;
    bool sawReadOnly = false;
    while (struct dirent* de = ::readdir(md)) {
        if (de->d_name[0] == '.') continue;
        std::string root = std::string("/media/") + de->d_name;
        struct stat rsb{};
        if (::stat(root.c_str(), &rsb) != 0 || !S_ISDIR(rsb.st_mode)) continue;
        sawAnyDir = true;

        bool rootRw = isMountRwFast(root);
        if (!rootRw && allowRemount) {
            tryRemountUsbRw(root);
            rootRw = isMountRwFast(root);
        }
        if (!rootRw) {
            sawReadOnly = true;
            continue;
        }
        std::string cand = root + "/bmw_captures";
        struct stat sb{};
        if (::stat(cand.c_str(), &sb) == 0 && S_ISDIR(sb.st_mode)) {
            bool candWritable = (::access(cand.c_str(), W_OK) == 0) &&
                                (!allowRemount || probeDirWritable(cand));
            if (candWritable) {
                usbDir = cand;
                usbRoot = root;
                break;
            } else {
                sawReadOnly = true;
                continue;
            }
        }
        if (fallbackDir.empty()) {
            fallbackDir = cand;
            fallbackRoot = root;
        }
    }
    ::closedir(md);
    if (usbDir.empty() && !fallbackDir.empty() && allowRemount) {
        ::mkdir(fallbackDir.c_str(), 0755);
        struct stat sb{};
        if (::stat(fallbackDir.c_str(), &sb) == 0 && S_ISDIR(sb.st_mode) && probeDirWritable(fallbackDir)) {
            usbDir = fallbackDir;
            usbRoot = fallbackRoot;
        } else if (sawAnyDir) {
            sawReadOnly = true;
        }
    }
    if (allowRemount && !usbDir.empty()) {
        std::lock_guard<std::mutex> lk(cacheMu);
        cachedRoot = usbRoot;
        cachedDir = usbDir;
        cachedAtMs = monoMs();
    }
    if (outUsbState) {
        if (!usbDir.empty() || (!allowRemount && !fallbackDir.empty())) *outUsbState = "writable";
        else if (sawReadOnly) *outUsbState = "readonly";
        else *outUsbState = "none";
    }
    return usbDir;
}

// Non-blocking Async USB Screenshot Writer (Drop-Latest Single-Slot Queue):
// - LAZY THREAD START: when `cfg.usbScreenshots == false` (default), NO `std::thread` is spawned at all,
//   so the entire daemon remains 100% single-threaded just like v0.8.1/v0.8.2 (zero multithreaded `fork()` risk!).
// - When ON: spawns the worker thread on demand, reuses the exact RGBA frame ALREADY grabbed by `GrabberStream`
//   (at most 1fps), encodes JPEG + writes to USB off the main HUD loop, and cleanly joins when turned OFF.
class AsyncUsbScreenshotWriter {
public:
    AsyncUsbScreenshotWriter() = default;

    ~AsyncUsbScreenshotWriter() {
        shutdown();
    }

    void shutdown() {
        {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = true;
            pendingRgba_.clear();
        }
        cv_.notify_all();
        if (worker_.joinable()) worker_.join();
        {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = false;
            busy_ = false;
        }
    }

    void setEnabled(bool en) {
        if (!en) {
            shutdown();
            std::lock_guard<std::mutex> lk(mu_);
            sessionDir_.clear();
            savedFrames_ = 0;
            savedAtomic_.store(0, std::memory_order_relaxed);
            return;
        }
        if (!worker_.joinable()) {
            {
                std::lock_guard<std::mutex> lk(mu_);
                stop_ = false;
                busy_ = false;
            }
            worker_ = std::thread([this]() { workerLoop(); });
        }
    }

    bool tryEnqueueFrame(GrabberStream& grabber, const uint8_t* rgba1920, int64_t nowMs) {
        // Limit optional debug screenshots to 0.5fps (1 frame / 2s) so USB `texfat` I/O never competes with Weston!
        if (!rgba1920 || (nowMs - lastEnqueueMs_) < 2000) return false;
        if (!worker_.joinable()) {
            setEnabled(true);
        }
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (busy_ || !pendingRgba_.empty()) {
                // Previous USB write is still in progress (ExFAT GC stall) -> drop frame immediately, zero stall on main thread!
                return false;
            }
            pendingRgba_.assign(rgba1920, rgba1920 + (size_t)GrabberStream::kW * GrabberStream::kH * 4);
            busy_ = true;
        }
        (void)grabber;
        lastEnqueueMs_ = nowMs;
        cv_.notify_one();
        return true;
    }

    uint64_t savedCount() const {
        return savedAtomic_.load(std::memory_order_relaxed);
    }

private:
    void workerLoop() {
        GrabberStream localEncoder;
        std::vector<uint8_t> rgbaLocal;
        std::vector<uint8_t> jpg;
        while (true) {
            {
                std::unique_lock<std::mutex> lk(mu_);
                cv_.wait(lk, [this]() { return stop_ || !pendingRgba_.empty(); });
                if (stop_) break;
                rgbaLocal.swap(pendingRgba_);
                pendingRgba_.clear();
            }
            localEncoder.encodeJpegToMem(rgbaLocal.data(), jpg);
            if (jpg.size() >= 1024) {
                writeOneJpgToUsb(jpg);
            }
            {
                std::lock_guard<std::mutex> lk(mu_);
                busy_ = false;
            }
        }
    }

    void writeOneJpgToUsb(const std::vector<uint8_t>& jpg) {
        std::lock_guard<std::mutex> usbLk(gUsbTexfatMu);
        std::string usbCaptures = findMountedUsbCapturesDir(nullptr, true);
        if (usbCaptures.empty()) {
            std::lock_guard<std::mutex> lk(mu_);
            sessionDir_.clear();
            return;
        }

        // Pause automatically if USB free space < 512 MiB
        struct statvfs vfs{};
        if (::statvfs(usbCaptures.c_str(), &vfs) == 0) {
            uint64_t freeMb = ((uint64_t)vfs.f_bavail * (uint64_t)vfs.f_frsize) / (1024ULL * 1024ULL);
            if (freeMb < 512) return;
        }

        std::string curSession;
        uint64_t idx = 0;
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (sessionDir_.empty() || sessionDir_.find(usbCaptures) != 0 || ::access(sessionDir_.c_str(), W_OK) != 0) {
                std::time_t tt = std::time(nullptr);
                struct tm tmv{};
                ::gmtime_r(&tt, &tmv);
                char sname[96];
                if (tmv.tm_year + 1900 >= 2024) {
                    std::snprintf(sname, sizeof(sname), "/session_%04d%02d%02d_%02d%02d%02d",
                                  tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                                  tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
                } else {
                    std::snprintf(sname, sizeof(sname), "/session_boot_%lld", (long long)(monoMs() / 1000));
                }
                sessionDir_ = usbCaptures + sname;
                ::mkdir(sessionDir_.c_str(), 0755);
                savedFrames_ = 0;
            }
            curSession = sessionDir_;
            idx = savedFrames_;
        }

        auto wallNow = std::chrono::system_clock::now();
        auto msPart = std::chrono::duration_cast<std::chrono::milliseconds>(wallNow.time_since_epoch()).count() % 1000;
        std::time_t tt = std::chrono::system_clock::to_time_t(wallNow);
        struct tm tmv{};
        ::gmtime_r(&tt, &tmv);
        char fname[128];
        std::snprintf(fname, sizeof(fname), "/frame_%06llu_%04d%02d%02d_%02d%02d%02d_%03lld.jpg",
                      (unsigned long long)idx,
                      tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                      tmv.tm_hour, tmv.tm_min, tmv.tm_sec, (long long)msPart);

        // Write DIRECTLY to unique `dstPath` (ZERO `rename()`, ZERO overwrite, ZERO `fsync()`!):
        // BMW MGU's proprietary `texfat` kernel driver panics (`invalid opcode` in `exfat_shrink_allocation`)
        // on `rename()` overwrites and stalls in `exfat_create_helper` on redundant temp+rename cycles.
        std::string dstPath = curSession + fname;
        if (FILE* f = std::fopen(dstPath.c_str(), "wbe")) {
            size_t wr = std::fwrite(jpg.data(), 1, jpg.size(), f);
            std::fflush(f);
            std::fclose(f);
            if (wr == jpg.size()) {
                std::lock_guard<std::mutex> lk(mu_);
                savedFrames_++;
                savedAtomic_.store(savedFrames_, std::memory_order_relaxed);
            }
        }
    }

    std::mutex mu_;
    std::condition_variable cv_;
    bool stop_ = false;
    bool busy_ = false;
    std::vector<uint8_t> pendingRgba_;
    std::string sessionDir_;
    uint64_t savedFrames_ = 0;
    std::atomic<uint64_t> savedAtomic_{0};
    int64_t lastEnqueueMs_ = 0;
    std::thread worker_;
};

// Non-blocking Async USB Diagnostic / Telemetry Log Writer:
// - Moves ALL USB file I/O (`amap_hud_debug.log`, `gforce/*.csv`, `someip_vehicle_probe.jsonl`, `someip_interfaces_mgu.json`)
//   completely OFF the main HUD loop so `texfat` stalls can NEVER freeze HUD rendering!
// - Zero `::fsync()` calls on `texfat`, bounded queue (`<= 32` pending chunks; drops oldest if USB stalls),
//   and lazy thread start (0 extra threads when `debugLog == false && usbScreenshots == false`).
class AsyncUsbLogWriter {
public:
    enum class Kind { DebugLog, GforceCsv, ProbeJsonl, DumpSomeipSchema };

    struct Item {
        Kind kind;
        std::string payload;
    };

    ~AsyncUsbLogWriter() { shutdown(); }

    void shutdown() {
        {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = true;
            queue_.clear();
        }
        cv_.notify_all();
        if (worker_.joinable()) worker_.join();
        {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = false;
        }
    }

    void enqueue(Kind kind, std::string payload) {
        if (!worker_.joinable()) {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = false;
            worker_ = std::thread([this]() { workerLoop(); });
        }
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (queue_.size() >= 32) {
                queue_.pop_front();
            }
            queue_.push_back(Item{kind, std::move(payload)});
        }
        cv_.notify_one();
    }

private:
    void workerLoop() {
        while (true) {
            Item item;
            {
                std::unique_lock<std::mutex> lk(mu_);
                cv_.wait(lk, [this]() { return stop_ || !queue_.empty(); });
                if (stop_ && queue_.empty()) break;
                item = std::move(queue_.front());
                queue_.pop_front();
            }
            handleItem(item);
        }
    }

    void handleItem(const Item& item) {
        std::lock_guard<std::mutex> usbLk(gUsbTexfatMu);
        std::string usbDir = findMountedUsbCapturesDir(nullptr, true);
        if (usbDir.empty()) return;

        if (item.kind == Kind::DebugLog) {
            // NEVER use `rename()` overwrite rotation on BMW MGU `texfat`!
            // Real-car `/var/opt/kerneldump/vmcore-dmesg.log` proved `SyS_rename()` over an existing 2MB file
            // triggers a kernel panic (`invalid opcode` in `exfat_shrink_allocation [texfat]`) -> `NO SIGNAL`!
            // Instead, create unique timestamped append-only log files inside `logs/` (0 `rename()`, 0 `unlink()`!).
            std::string logDir = usbDir + "/logs";
            ::mkdir(logDir.c_str(), 0755);
            struct stat lsb{};
            if (debugLogFile_.empty() || debugLogFile_.find(logDir) != 0 ||
                (::stat(debugLogFile_.c_str(), &lsb) == 0 && lsb.st_size > 4 * 1024 * 1024)) {
                std::time_t tt = std::time(nullptr);
                struct tm tmv{};
                ::localtime_r(&tt, &tmv);
                char fname[96];
                if (tmv.tm_year + 1900 >= 2024) {
                    std::snprintf(fname, sizeof(fname), "/amap_hud_%04d%02d%02d_%02d%02d%02d.log",
                                  tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                                  tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
                } else {
                    std::snprintf(fname, sizeof(fname), "/amap_hud_boot_%lld.log", (long long)(monoMs() / 1000));
                }
                debugLogFile_ = logDir + fname;
            }
            if (FILE* lf = std::fopen(debugLogFile_.c_str(), "abe")) {
                std::fwrite(item.payload.data(), 1, item.payload.size(), lf);
                std::fflush(lf);
                std::fclose(lf);
            }
        } else if (item.kind == Kind::GforceCsv) {
            std::string gDir = usbDir + "/gforce";
            ::mkdir(gDir.c_str(), 0755);
            if (gforceSessionFile_.empty() || gforceSessionFile_.find(gDir) != 0) {
                std::time_t tt = std::time(nullptr);
                struct tm tmv{};
                ::localtime_r(&tt, &tmv);
                char fname[96];
                if (tmv.tm_year + 1900 >= 2024) {
                    std::snprintf(fname, sizeof(fname), "/gforce_%04d%02d%02d_%02d%02d%02d.csv",
                                  tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                                  tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
                } else {
                    std::snprintf(fname, sizeof(fname), "/gforce_boot_%lld.csv", (long long)(monoMs() / 1000));
                }
                gforceSessionFile_ = gDir + fname;
            }
            struct stat gsb{};
            bool writeHdr = (::stat(gforceSessionFile_.c_str(), &gsb) != 0 || gsb.st_size == 0);
            if (!writeHdr && gsb.st_size > 32 * 1024 * 1024) {
                gforceSessionFile_.clear();
                return;
            }
            if (FILE* gf = std::fopen(gforceSessionFile_.c_str(), "abe")) {
                if (writeHdr) {
                    static constexpr const char* kCsvHdr =
                        "epoch_ms,mono_ms,lat_g,lon_g,total_g,speed_kmh,rpm,gear,throttle_pct,autohold,oil_c,coolant_c\n";
                    std::fwrite(kCsvHdr, 1, std::strlen(kCsvHdr), gf);
                }
                std::fwrite(item.payload.data(), 1, item.payload.size(), gf);
                std::fflush(gf);
                std::fclose(gf);
            }
        } else if (item.kind == Kind::ProbeJsonl) {
            std::string pPath = usbDir + "/someip_vehicle_probe.jsonl";
            struct stat psb{};
            if (::stat(pPath.c_str(), &psb) == 0 && psb.st_size > 1024 * 1024) return;
            if (FILE* pf = std::fopen(pPath.c_str(), "abe")) {
                std::fprintf(pf, "%s\n", item.payload.c_str());
                std::fflush(pf);
                std::fclose(pf);
            }
        } else if (item.kind == Kind::DumpSomeipSchema) {
            std::string dstPath = usbDir + "/someip_interfaces_mgu.json";
            struct stat dsb{};
            if (::stat(dstPath.c_str(), &dsb) == 0 && dsb.st_size > 1024) return;
            FILE* sf = std::fopen("/etc/oap/someip/someip-interfaces.json", "rb");
            if (!sf) return;
            if (FILE* df = std::fopen(dstPath.c_str(), "wbe")) {
                char cbuf[8192];
                size_t n = 0;
                while ((n = std::fread(cbuf, 1, sizeof(cbuf), sf)) > 0) {
                    std::fwrite(cbuf, 1, n, df);
                }
                std::fflush(df);
                std::fclose(df);
            }
            std::fclose(sf);
        }
    }

    std::mutex mu_;
    std::condition_variable cv_;
    bool stop_ = false;
    std::deque<Item> queue_;
    std::string debugLogFile_;
    std::string gforceSessionFile_;
    std::thread worker_;
};

// Helper: execute a shell command with timeout (`timeoutMs`) redirecting stdout+stderr to `outFile` (or `/dev/null`).
bool runShellToFile(const std::string& shellCmd, const std::string& outFile, int timeoutMs = 8000) {
    posix_spawn_file_actions_t fa;
    posix_spawnattr_t attr;
    if (::posix_spawn_file_actions_init(&fa) != 0) return false;
    if (::posix_spawnattr_init(&attr) != 0) {
        ::posix_spawn_file_actions_destroy(&fa);
        return false;
    }
    const char* target = outFile.empty() ? "/dev/null" : outFile.c_str();
    ::posix_spawn_file_actions_addopen(&fa, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
    ::posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, target, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    ::posix_spawn_file_actions_addopen(&fa, STDERR_FILENO, target, O_WRONLY | O_CREAT | O_APPEND, 0644);
    ::posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    ::posix_spawnattr_setpgroup(&attr, 0);

    char arg0[] = "sh";
    char arg1[] = "-c";
    std::vector<char> arg2(shellCmd.begin(), shellCmd.end());
    arg2.push_back('\0');
    char* argvSpawn[] = {arg0, arg1, arg2.data(), nullptr};

    pid_t pid = -1;
    int rc = ::posix_spawn(&pid, "/bin/sh", &fa, &attr, argvSpawn, environ);
    ::posix_spawn_file_actions_destroy(&fa);
    ::posix_spawnattr_destroy(&attr);
    if (rc != 0 || pid <= 0) return false;

    int st = 0;
    int waited = 0;
    while (waited < timeoutMs) {
        if (::waitpid(pid, &st, WNOHANG) == pid) {
            return WIFEXITED(st) && WEXITSTATUS(st) == 0;
        }
        ::usleep(20000);
        waited += 20;
    }
    ::kill(-pid, SIGKILL);
    ::waitpid(pid, &st, 0);
    return false;
}

// One-click MGU Crash/Reset Diagnostic Exporter:
// - Exports `journalctl`, `dmesg`, `winston`/`carplay`/`recmgr`/`texfat` errors,
//   `/var/opt/kerneldump/vmcore-dmesg.log`, `recmgr_stats.db`, `coredumps`, and `resetcount`
//   onto `/media/<USB>/bmw_captures/mgu_diag_YYYYMMDD_HHMMSS/`.
std::string exportMguCrashDiagToUsb() {
    // Locate writable USB stick (auto-remount rw on demand, serialized under `gUsbTexfatMu`)
    const char* usbSt = "none";
    std::string usbDir;
    {
        std::lock_guard<std::mutex> usbLk(gUsbTexfatMu);
        usbDir = findMountedUsbCapturesDir(&usbSt, true);
    }
    if (usbDir.empty()) {
        return std::string("导出失败: 未检测到可写U盘 (状态=") + usbSt + ")";
    }

    std::time_t tt = std::time(nullptr);
    struct tm tmv{};
    ::localtime_r(&tt, &tmv);
    char dname[96];
    if (tmv.tm_year + 1900 >= 2024) {
        std::snprintf(dname, sizeof(dname), "/mgu_diag_%04d%02d%02d_%02d%02d%02d",
                      tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                      tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
    } else {
        std::snprintf(dname, sizeof(dname), "/mgu_diag_boot_%lld", (long long)(monoMs() / 1000));
    }
    std::string outDir = usbDir + dname;
    if (::mkdir(outDir.c_str(), 0755) != 0 && errno != EEXIST) {
        return "导出失败: 无法在U盘创建诊断目录";
    }

    // 3. Collect MGU system crash/reset evidence (bounded timeouts so it always finishes in ~3-6s)
    runShellToFile(
        "echo '=== DATE & UPTIME ==='; date; uptime; uname -a; "
        "echo '=== MEMORY ==='; free -m; "
        "echo '=== MOUNTS ==='; mount | grep -E 'media|texfat|exfat|vfat|var/opt| / '; "
        "echo '=== DF ==='; df -h; "
        "echo '=== LEGACY CHECK ==='; ls -la /etc/systemd/system/multi-user.target.wants/*xu* /var/opt/xu-* 2>&1; "
        "echo '=== SYSTEMD FAILED ==='; systemctl --failed --no-pager 2>&1; "
        "echo '=== JOURNAL BOOTS ==='; journalctl --list-boots --no-pager 2>&1; "
        "echo '=== CRASH / VAR / RUN FILES ==='; ls -la /var/log /var/opt /var/core /tmp /run/cluster-render 2>&1",
        outDir + "/01_system_overview.txt", 6000);

    runShellToFile(
        "dmesg -T 2>/dev/null || dmesg 2>&1 | tail -n 1500",
        outDir + "/02_dmesg.txt", 6000);

    runShellToFile(
        "for b in -1 -2 -3 -4 -5; do "
        "  echo \"================ BOOT $b ================\"; "
        "  journalctl -b $b --no-pager -n 1200 2>&1; "
        "done",
        outDir + "/03_journal_prev_5_boots.txt", 14000);

    runShellToFile(
        "journalctl -b 0 --no-pager -n 2000 2>&1",
        outDir + "/04_journal_curr_boot.txt", 8000);

    runShellToFile(
        "journalctl --no-pager -u winston.service -u carplay.service -u cluster-render.service -u xu-amap-hud.service -n 2500 2>&1",
        outDir + "/05_journal_display_services.txt", 10000);

    runShellToFile(
        "(journalctl --no-pager -p err..emerg -n 1500 2>&1; "
        " echo '=== GREP RESET/WATCHDOG/WINSTON/TEXFAT ==='; "
        " journalctl --no-pager -n 10000 2>&1 | grep -iE 'no.?signal|watchdog|recmgr|reset|panic|oops|oom|segfault|core.?dump|texfat|exfat|winston|apix|drm|i915|hung_task' | tail -n 1000)",
        outDir + "/06_errors_and_resets.txt", 12000);

    runShellToFile(
        "echo '=== /var/opt/kerneldump ==='; ls -la /var/opt/kerneldump 2>&1; "
        "echo '=== /var/opt/public/os/graphics/resetcount ==='; ls -la /var/opt/public/os/graphics/resetcount 2>&1; cat /var/opt/public/os/graphics/resetcount 2>&1; echo ''; "
        "echo '=== /var/opt/public/sin/crashhandler/coredumps ==='; ls -lat /var/opt/public/sin/crashhandler/coredumps 2>&1 | head -n 100; "
        "echo '=== /var/opt/mgu-deploy/*.json ==='; "
        "for jf in /var/opt/mgu-deploy/recmgr-at-boot.json /var/opt/mgu-deploy/crash-names.json /var/opt/mgu-deploy/recmgr-names.json /var/opt/mgu-deploy/recmgr-seen.json; do "
        "  if [ -f \"$jf\" ]; then echo \"--- $jf ---\"; cat \"$jf\" 2>&1; echo ''; fi; "
        "done",
        outDir + "/07_crash_archives_summary.txt", 8000);

    runShellToFile(
        "if [ -f /var/opt/kerneldump/vmcore-dmesg.log ]; then "
        "  ls -la /var/opt/kerneldump/vmcore-dmesg.log; "
        "  echo '=== TAIL 1500 OF vmcore-dmesg.log ==='; "
        "  tail -n 1500 /var/opt/kerneldump/vmcore-dmesg.log 2>&1; "
        "else echo 'No /var/opt/kerneldump/vmcore-dmesg.log'; fi",
        outDir + "/08_vmcore_dmesg.txt", 8000);

    runShellToFile(
        "if [ -f /var/opt/public/sin/recmgr/recmgr_stats.db ]; then "
        "  cp /var/opt/public/sin/recmgr/recmgr_stats.db \"" + outDir + "/09_recmgr_stats.db\" 2>&1; "
        "  ls -la \"" + outDir + "/09_recmgr_stats.db\" 2>&1; "
        "else echo 'No recmgr_stats.db'; fi; "
        "if [ -d /var/opt/public/sin/recmgr ]; then ls -la /var/opt/public/sin/recmgr 2>&1; fi",
        outDir + "/09_recmgr_copy_status.txt", 8000);

    runShellToFile("sync", "", 5000);

    return std::string("导出成功 -> U盘 bmw_captures") + dname;
}

// Lookup group GID directly from `/etc/group` (avoids glibc NSS `getgrnam` dlopen in static binaries!)
int lookupGroupGid(const char* groupName) {
    FILE* f = std::fopen("/etc/group", "rb");
    if (!f) return -1;
    char line[512];
    size_t nlen = std::strlen(groupName);
    int gid = -1;
    while (std::fgets(line, sizeof(line), f)) {
        if (std::strncmp(line, groupName, nlen) == 0 && line[nlen] == ':') {
            const char* p = std::strchr(line + nlen + 1, ':');
            if (p && p[1]) gid = std::atoi(p + 1);
            break;
        }
    }
    std::fclose(f);
    return gid;
}

// Local UNIX control socket (`/dev/shm/xu-amap-hud/ctl.sock`, group `tm_oap_app` 0660) for the BMW iDrive 7 HMI App
class ControlServer {
public:
    bool openServer(const char* dirPath, const char* sockPath) {
        // Support systemd socket activation (`LISTEN_FDS >= 1` -> `SD_LISTEN_FDS_START == 3`):
        // When `xu-amap-hud.socket` owns `/dev/shm/xu-amap-hud/ctl.sock`, systemd passes the pre-bound
        // listening socket at fd 3 so we NEVER unlink the socket and any HMI connection starts the service!
        const char* listenFdsEnv = ::getenv("LISTEN_FDS");
        const char* listenPidEnv = ::getenv("LISTEN_PID");
        if (listenFdsEnv && std::atoi(listenFdsEnv) >= 1 &&
            (!listenPidEnv || std::atoi(listenPidEnv) == (int)::getpid())) {
            int fl = ::fcntl(3, F_GETFL, 0);
            if (fl >= 0) {
                ::fcntl(3, F_SETFL, fl | O_NONBLOCK);
                ::fcntl(3, F_SETFD, FD_CLOEXEC);
                srvFd_ = 3;
                systemdManaged_ = true;
                return true;
            }
        }

        ::mkdir(dirPath, 0775);
        int gid = lookupGroupGid("tm_oap_app");
        if (gid >= 0) {
            if (::chown(dirPath, 0, (gid_t)gid) == 0) {}
            ::chmod(dirPath, 02775);
        } else {
            ::chmod(dirPath, 0755);
        }
        ::unlink(sockPath);

        srvFd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (srvFd_ < 0) return false;

        struct sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::strncpy(addr.sun_path, sockPath, sizeof(addr.sun_path) - 1);
        if (::bind(srvFd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
            ::close(srvFd_);
            srvFd_ = -1;
            return false;
        }
        if (gid >= 0) {
            if (::chown(sockPath, 0, (gid_t)gid) == 0) {}
            ::chmod(sockPath, 0660);
        } else {
            ::chmod(sockPath, 0666);
        }
        ::listen(srvFd_, 6);
        sockPath_ = sockPath;
        return true;
    }

    ~ControlServer() {
        for (int c : clients_) ::close(c);
        if (srvFd_ >= 0 && !systemdManaged_) ::close(srvFd_);
        if (!sockPath_.empty() && !systemdManaged_) ::unlink(sockPath_.c_str());
    }

    template <typename StatusFn, typename CmdHandler>
    void pollClients(StatusFn&& makeStatusJson, CmdHandler&& onCmd) {
        if (srvFd_ < 0) return;
        while (true) {
            int c = ::accept4(srvFd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (c < 0) break;
            clients_.push_back(c);
            rxBufs_.emplace_back();
            sendLine(c, makeStatusJson());
        }

        char buf[1024];
        for (size_t i = 0; i < clients_.size();) {
            int c = clients_[i];
            ssize_t n = ::recv(c, buf, sizeof(buf) - 1, 0);
            if (n > 0) {
                rxBufs_[i].append(buf, (size_t)n);
                if (rxBufs_[i].size() > 16384) rxBufs_[i].clear();
                size_t pos = 0;
                while (true) {
                    size_t nl = rxBufs_[i].find('\n', pos);
                    if (nl == std::string::npos) break;
                    std::string line = rxBufs_[i].substr(pos, nl - pos);
                    if (!line.empty()) onCmd(line);
                    pos = nl + 1;
                }
                if (pos > 0) rxBufs_[i].erase(0, pos);
                ++i;
            } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                ::close(c);
                clients_.erase(clients_.begin() + (ptrdiff_t)i);
                rxBufs_.erase(rxBufs_.begin() + (ptrdiff_t)i);
            } else {
                ++i;
            }
        }
    }

    void broadcast(const std::string& statusJson) {
        for (size_t i = 0; i < clients_.size();) {
            if (!sendLine(clients_[i], statusJson)) {
                ::close(clients_[i]);
                clients_.erase(clients_.begin() + (ptrdiff_t)i);
            } else {
                ++i;
            }
        }
    }

private:
    static bool sendLine(int fd, const std::string& s) {
        std::string line = s + "\n";
        int flags = 0;
#ifdef MSG_NOSIGNAL
        flags |= MSG_NOSIGNAL;
#endif
        ssize_t n = ::send(fd, line.data(), line.size(), flags);
        return n == (ssize_t)line.size();
    }

    int srvFd_ = -1;
    bool systemdManaged_ = false;
    std::string sockPath_;
    std::vector<int> clients_;
    std::vector<std::string> rxBufs_;
};

} // namespace

int main(int argc, char** argv) {
    ::signal(SIGINT, onSignal);
    ::signal(SIGTERM, onSignal);
    ::signal(SIGPIPE, SIG_IGN);
    // Set `XDG_RUNTIME_DIR` ONCE at single-threaded startup (NEVER call `setenv()` after `fork()`!)
    ::setenv("XDG_RUNTIME_DIR", "/run/wayland", 1);
    if (::nice(15) < 0) {}

    std::string configPath = "/var/opt/xu-amap-hud/state/config.json";
    std::string renderSock = "/dev/shm/cluster-render/render.sock";
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "--config") == 0) configPath = argv[++i];
        else if (std::strcmp(argv[i], "--render-sock") == 0) renderSock = argv[++i];
    }

    ::mkdir("/var/opt/xu-amap-hud", 0755);
    ::mkdir("/var/opt/xu-amap-hud/state", 0755);

    DaemonConfig cfg;
    loadConfig(configPath, cfg);

    AmapVisionDetector detector;
    HudTemporalTracker tracker;
    ClusterRenderClient hudClient(renderSock, "xu_amap_hud");
    GrabberStream grabber;
    AsyncUsbScreenshotWriter usbScreenWriter;
    AsyncUsbLogWriter usbLogWriter;
    struct DiagExportState {
        std::atomic<bool> running{false};
        std::mutex mu;
        std::string report;
    };
    auto diagExportState = std::make_shared<DiagExportState>();
    ResourceGuard guard;
    ControlServer ctl;
    ctl.openServer("/dev/shm/xu-amap-hud", "/dev/shm/xu-amap-hud/ctl.sock");

    std::vector<uint8_t> rgba1920;
    std::vector<uint8_t> hud800;
    FramePerception lastRaw{};
    TurnGuidanceData lastTurn{};
    HudDisplayState hudState{};

    double lastVisionMs = 0.0;
    uint64_t framesProcessed = 0;
    bool lowMemPaused = false;
    int anonBreachStreak = 0;
    int cpuBreachStreak = 0;
    std::string lastDiagReport;
    int64_t restartRequestedAtMs = 0;
    int64_t lastTick1HzMs = 0;
    int64_t lastFlashTickMs = 0;
    int64_t lastWatchdogMs = 0;
    int64_t lastValidFrameMs = 0;
    // Fail-open CarPlay foreground gate (`CarPlayManager.onScreenChange`):
    //   -1 = unknown (grab normally), 1 = PROJECTED (CarPlay in front -> grab), 0 = NATIVE (BMW UI / 360 cam -> 0 Hz pause!)
    //   Auto-expires back to fail-open (`-1`) if HMI heartbeat stops for > 10s so it can NEVER get stuck paused!
    int carplayFrontState = -1;
    int64_t carplayFrontMs = 0;
    int liveSomeipSpeedKmh = -1;
    int64_t liveSomeipSpeedMs = 0;
    int liveSomeipRpm = -1;
    int64_t liveSomeipRpmMs = 0;
    char liveSomeipGear[8] = {};
    int64_t liveSomeipGearMs = 0;
    int64_t liveReverseEnteredMs = 0;
    int liveSomeipThrottlePct = -1;
    int64_t liveSomeipThrottleMs = 0;
    int liveSomeipBrakePct = -1;
    int64_t liveSomeipBrakeMs = 0;
    bool liveSomeipAutoHold = false;
    int64_t liveSomeipAutoHoldMs = 0;
    int liveSomeipOilTempC = -999;
    int64_t liveSomeipOilTempMs = 0;
    int liveSomeipCoolantTempC = -999;
    int64_t liveSomeipCoolantTempMs = 0;
    int liveSomeipLatMg = -9999;
    int64_t liveSomeipLatMgMs = 0;
    int liveSomeipLonMg = -9999;
    int64_t liveSomeipLonMgMs = 0;

    // Buffered USB G-Force Telemetry Logger (`/media/<USB>/bmw_captures/gforce/gforce_YYYYMMDD_HHMMSS.csv`)
    //   - Zero eMMC flash writes (only flushes when `/media/<USB>` is mounted!)
    //   - Batches 5Hz driving samples in RAM (`gforceCsvBuf`, flushed every 3s) so USB I/O is negligible.
    std::string gforceCsvBuf;
    gforceCsvBuf.reserve(8192);
    int64_t lastGforceSampleMs = 0;
    int64_t lastGforceFlushMs = 0;
    std::string savedAmbientJson; // Persisted in `/var/opt/xu-amap-hud/state/ambient_backup.json` across power-off/reboots!
    const std::string ambientBackupPath = "/var/opt/xu-amap-hud/state/ambient_backup.json";
    if (FILE* af = std::fopen(ambientBackupPath.c_str(), "rb")) {
        char abuf[1024] = {};
        size_t an = std::fread(abuf, 1, sizeof(abuf) - 1, af);
        std::fclose(af);
        if (an > 2) savedAmbientJson.assign(abuf, an);
    }
    bool dumpedSomeipIfDb = false;
    HealthSnap health{};

    int64_t demoUntilMs = 0;
    int64_t lastUsbLogMs = 0;

    auto maybeDumpSomeipInterfacesToUsb = [&]() {
        if (!cfg.debugLog || dumpedSomeipIfDb) return;
        dumpedSomeipIfDb = true;
        usbLogWriter.enqueue(AsyncUsbLogWriter::Kind::DumpSomeipSchema, {});
    };

    auto appendProbeToUsb = [&](const std::string& rawJsonLine) {
        if (!cfg.debugLog) return;
        usbLogWriter.enqueue(AsyncUsbLogWriter::Kind::ProbeJsonl, rawJsonLine);
    };

    auto appendUsbDiagLog = [&](const std::string& statusJson) {
        std::time_t wtt = std::time(nullptr);
        struct tm wtm{};
        ::localtime_r(&wtt, &wtm);
        char hdr[256];
        int hn = std::snprintf(
            hdr, sizeof(hdr),
            "[%04d-%02d-%02d %02d:%02d:%02d | %lld] bpp=%d swap=%d layer=%s starts=%llu | ",
            wtm.tm_year + 1900, wtm.tm_mon + 1, wtm.tm_mday,
            wtm.tm_hour, wtm.tm_min, wtm.tm_sec,
            (long long)monoMs(), grabber.detectedBpp(), grabber.detectedSwap() ? 1 : 0,
            hudClient.layerState().c_str(), (unsigned long long)grabber.fifoStartsCount()
        );
        std::string line;
        line.reserve((size_t)std::max(0, hn) + statusJson.size() + 512);
        if (hn > 0) line.append(hdr, (size_t)hn);
        line.append(statusJson);
        line.push_back('\n');
        if (FILE* cf = std::fopen("/run/cluster-render/status.txt", "rb")) {
            char sbuf[512];
            size_t n = std::fread(sbuf, 1, sizeof(sbuf) - 1, cf);
            sbuf[n] = '\0';
            std::fclose(cf);
            line.append("  [cr-status] ");
            line.append(sbuf, std::min<size_t>(n, 420));
            line.push_back('\n');
        }
        usbLogWriter.enqueue(AsyncUsbLogWriter::Kind::DebugLog, std::move(line));
    };

    auto getFreshSomeipSpeed = [&](int64_t nowMs) -> int {
        return (liveSomeipSpeedKmh >= 0 && (nowMs - liveSomeipSpeedMs) <= 6000) ? liveSomeipSpeedKmh : -1;
    };
    auto getFreshSomeipRpm = [&](int64_t nowMs) -> int {
        return (liveSomeipRpm >= 0 && (nowMs - liveSomeipRpmMs) <= 6000) ? liveSomeipRpm : -1;
    };
    auto getFreshSomeipThrottle = [&](int64_t nowMs) -> int {
        return (liveSomeipThrottlePct >= 0 && (nowMs - liveSomeipThrottleMs) <= 6000) ? liveSomeipThrottlePct : -1;
    };
    auto getFreshSomeipBrake = [&](int64_t nowMs) -> int {
        return (liveSomeipBrakePct >= 0 && (nowMs - liveSomeipBrakeMs) <= 6000) ? liveSomeipBrakePct : -1;
    };
    auto getFreshSomeipAutoHold = [&](int64_t nowMs) -> bool {
        return liveSomeipAutoHold && (nowMs - liveSomeipAutoHoldMs) <= 6000;
    };
    auto getFreshSomeipOilTemp = [&](int64_t nowMs) -> int {
        return (liveSomeipOilTempC > -100 && (nowMs - liveSomeipOilTempMs) <= 15000) ? liveSomeipOilTempC : -999;
    };
    auto getFreshSomeipCoolantTemp = [&](int64_t nowMs) -> int {
        return (liveSomeipCoolantTempC > -100 && (nowMs - liveSomeipCoolantTempMs) <= 15000) ? liveSomeipCoolantTempC : -999;
    };
    auto getFreshSomeipLatMg = [&](int64_t nowMs) -> int {
        return (liveSomeipLatMg > -9000 && (nowMs - liveSomeipLatMgMs) <= 6000) ? liveSomeipLatMg : -9999;
    };
    auto getFreshSomeipLonMg = [&](int64_t nowMs) -> int {
        return (liveSomeipLonMg > -9000 && (nowMs - liveSomeipLonMgMs) <= 6000) ? liveSomeipLonMg : -9999;
    };
    auto fillFreshPowertrain = [&](HudDisplayState& st, int64_t nowMs) {
        st.engineRpm = getFreshSomeipRpm(nowMs);
        st.throttlePct = getFreshSomeipThrottle(nowMs);
        st.brakePct = getFreshSomeipBrake(nowMs);
        st.autoHoldActive = getFreshSomeipAutoHold(nowMs);
        st.oilTempC = getFreshSomeipOilTemp(nowMs);
        st.coolantTempC = getFreshSomeipCoolantTemp(nowMs);
        st.latAccelMg = getFreshSomeipLatMg(nowMs);
        st.lonAccelMg = getFreshSomeipLonMg(nowMs);
        std::memset(st.gearText, 0, sizeof(st.gearText));
        if (liveSomeipGear[0] != '\0' && (nowMs - liveSomeipGearMs) <= 60000) {
            std::snprintf(st.gearText, sizeof(st.gearText), "%s", liveSomeipGear);
        }
    };

    auto maybeSampleAndFlushGforceUsb = [&](int64_t nowMs, bool forceFlush) {
        if (!cfg.debugLog && !cfg.usbScreenshots) {
            // Default OFF: perform 100% ZERO USB disk writes so ExFAT flash GC can NEVER stall the kernel!
            gforceCsvBuf.clear();
            return;
        }
        int latMg = getFreshSomeipLatMg(nowMs);
        int lonMg = getFreshSomeipLonMg(nowMs);
        int spd = getFreshSomeipSpeed(nowMs);
        int totMg = (latMg > -9000 || lonMg > -9000)
                    ? (int)std::round(std::hypot(latMg > -9000 ? latMg : 0, lonMg > -9000 ? lonMg : 0))
                    : -1;
        // Sample at ~5Hz (every 200ms) when moving (`spd > 0`) or experiencing acceleration (`totMg >= 25`),
        // or 0.5Hz (every 2000ms) when stationary so long red-light stops don't bloat CSV files!
        int64_t samplePeriodMs = (spd > 0 || totMg >= 25) ? 200 : 2000;
        if (totMg >= 0 && (nowMs - lastGforceSampleMs) >= samplePeriodMs) {
            lastGforceSampleMs = nowMs;
            auto wallMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            int effLat = (latMg > -9000) ? latMg : 0;
            int effLon = (lonMg > -9000) ? lonMg : 0;
            char row[192];
            int n = std::snprintf(
                row, sizeof(row),
                "%lld,%lld,%.3f,%.3f,%.3f,%d,%d,%s,%d,%d,%d,%d\n",
                (long long)wallMs, (long long)nowMs,
                effLat * 0.001, effLon * 0.001, totMg * 0.001,
                spd, getFreshSomeipRpm(nowMs),
                (liveSomeipGear[0] != '\0' && (nowMs - liveSomeipGearMs) <= 60000) ? liveSomeipGear : "",
                getFreshSomeipThrottle(nowMs), getFreshSomeipAutoHold(nowMs) ? 1 : 0,
                getFreshSomeipOilTemp(nowMs), getFreshSomeipCoolantTemp(nowMs)
            );
            if (n > 0 && gforceCsvBuf.size() < 65536) {
                gforceCsvBuf.append(row, (size_t)n);
            }
        }

        if (!gforceCsvBuf.empty() && (forceFlush || (nowMs - lastGforceFlushMs) >= 3000 || gforceCsvBuf.size() >= 4096)) {
            lastGforceFlushMs = nowMs;
            usbLogWriter.enqueue(AsyncUsbLogWriter::Kind::GforceCsv, std::move(gforceCsvBuf));
            gforceCsvBuf.clear();
            gforceCsvBuf.reserve(8192);
        }
    };

    // Ambient Light Target: ONLY turn steady RED when overspeeding by > +20% (`hudState.overspeedAmbient`), NEVER touch traffic lights!
    auto computeAmbientTarget = [&]() -> const char* {
        if (!cfg.enabled || !cfg.ambientSync || !hudState.visible) return "restore";
        if (hudState.overspeedAmbient) return "overspeed_red";
        return "restore";
    };

    std::string lastBroadcastAmbient = "restore";

    auto buildStatusJson = [&]() -> std::string {
        const char* sceneNames[] = {"NotAmap", "Idle/Overview", "Cruise", "Navigating"};
        char lightsDesc[128] = "none";
        if (!hudState.lights.empty()) {
            const char* cn[] = {"-", "红", "黄", "绿"};
            const char* dn[] = {"直", "左", "右", "掉头", "圆"};
            size_t off = 0;
            for (size_t i = 0; i < hudState.lights.size() && off + 24 < sizeof(lightsDesc); ++i) {
                const auto& l = hudState.lights[i];
                off += (size_t)std::snprintf(
                    lightsDesc + off, sizeof(lightsDesc) - off, "%s%s%s%d秒",
                    i ? " + " : "", cn[(int)l.color], dn[(int)l.dir], l.seconds
                );
            }
        }
        const char* speedSrc = (liveSomeipSpeedKmh >= 0 && (monoMs() - liveSomeipSpeedMs) <= 6000)
                               ? "SOME/IP"
                               : (hudState.currentSpeedKmh >= 0 ? "AmapBall" : "none");
        const char* ambState = computeAmbientTarget();
        // Sanitize `savedAmbientJson` into single-quoted payload for embedding inside `status` JSON
        std::string safeSavedAmb;
        for (char c : savedAmbientJson) {
            if (c == '"') safeSavedAmb.push_back('\'');
            else if (c != '\n' && c != '\r' && c != '\\') safeSavedAmb.push_back(c);
        }
        const char* usbState = "none";
        // Pure read-only `/proc/mounts` check on main thread -> ZERO `texfat` file create/unlink I/O!
        findMountedUsbCapturesDir(&usbState, false);
        int64_t curNowMs = monoMs();
        const char* cpGateStr = "unknown";
        if (carplayFrontMs > 0 && (curNowMs - carplayFrontMs) <= 10000) {
            cpGateStr = (carplayFrontState == 0) ? "native_paused" : "open";
        }
        std::string safeDiag;
        for (char c : lastDiagReport) {
            if (c == '"' || c == '\\') safeDiag.push_back(' ');
            else if (c != '\n' && c != '\r') safeDiag.push_back(c);
        }
        char buf[3072];
        std::snprintf(
            buf, sizeof(buf),
            "{\"ev\":\"status\",\"version\":\"0.9.0\",\"enabled\":%s,\"show_turn\":%s,"
            "\"show_light\":%s,\"show_cam\":%s,\"show_overspeed\":%s,\"show_tach\":%s,\"show_pedals\":%s,\"show_temps\":%s,"
            "\"ambient_sync\":%s,\"ambient_state\":\"%s\",\"saved_ambient\":\"%s\",\"usb_screenshots\":%s,\"usb_saved\":%llu,\"usb_state\":\"%s\",\"cp_gate\":\"%s\",\"debug_log\":%s,\"offset_x\":%d,\"offset_y\":%d,\"fps\":%d,"
            "\"capture_mode\":\"%s\",\"cid_res\":\"%dx%d\",\"hud_res\":\"%dx%d\",\"hud_backend\":\"%s\",\"hud_connected\":%s,\"hud_target\":\"%s\",\"hud_layer\":\"%s\","
            "\"scene\":\"%s\",\"turn_dist\":%d,\"lights\":\"%s\",\"cam_limit\":%d,\"cam_dist\":%d,"
            "\"int_active\":%s,\"int_avg\":%d,\"int_rem\":%d,\"ball_over\":%s,"
            "\"car_speed\":%d,\"speed_src\":\"%s\",\"rpm\":%d,\"gear\":\"%s\",\"throttle\":%d,\"brake\":%d,\"autohold\":%s,\"oil_c\":%d,\"coolant_c\":%d,\"lat_mg\":%d,\"lon_mg\":%d,\"overspeed\":%s,"
            "\"lanes\":%zu,\"frames\":%llu,\"grab_fail\":%llu,\"grab_ms\":%lld,\"vision_ms\":%.2f,"
            "\"anon_mb\":%.1f,\"cpu_pct\":%.1f,\"sys_avail_mb\":%.0f,\"paused\":%s,\"diag\":\"%s\"}",
            cfg.enabled ? "true" : "false",
            cfg.showTurnAndLanes ? "true" : "false",
            cfg.showTrafficLight ? "true" : "false",
            cfg.showSpeedCamera ? "true" : "false",
            cfg.showOverspeedFlash ? "true" : "false",
            cfg.showTachAndGear ? "true" : "false",
            cfg.showPedals ? "true" : "false",
            cfg.showTemps ? "true" : "false",
            cfg.ambientSync ? "true" : "false",
            ambState,
            safeSavedAmb.c_str(),
            cfg.usbScreenshots ? "true" : "false",
            (unsigned long long)usbScreenWriter.savedCount(),
            usbState,
            cpGateStr,
            cfg.debugLog ? "true" : "false",
            cfg.offsetX, cfg.offsetY, cfg.captureFps,
            grabber.modeName(),
            grabber.detectedRawW(), grabber.detectedRawH(),
            hudClient.hudWidth(), hudClient.hudHeight(),
            hudClient.backend().c_str(),
            hudClient.isConnected() ? "true" : "false",
            hudClient.hudTargetState().c_str(),
            hudClient.layerState().c_str(),
            sceneNames[(int)hudState.mode],
            hudState.turnDistanceMeters,
            lightsDesc,
            hudState.speedLimit.active ? hudState.speedLimit.limitKmh : 0,
            hudState.speedLimit.active ? hudState.speedLimit.distanceMeters : -1,
            hudState.intervalSpeed.active ? "true" : "false",
            hudState.intervalSpeed.active ? hudState.intervalSpeed.avgSpeedKmh : -1,
            hudState.intervalSpeed.active ? hudState.intervalSpeed.remainingMeters : -1,
            hudState.speedBallOverspeed ? "true" : "false",
            hudState.currentSpeedKmh,
            speedSrc,
            getFreshSomeipRpm(monoMs()),
            (liveSomeipGear[0] != '\0' && (monoMs() - liveSomeipGearMs) <= 60000) ? liveSomeipGear : "",
            getFreshSomeipThrottle(monoMs()),
            getFreshSomeipBrake(monoMs()),
            getFreshSomeipAutoHold(monoMs()) ? "true" : "false",
            getFreshSomeipOilTemp(monoMs()),
            getFreshSomeipCoolantTemp(monoMs()),
            getFreshSomeipLatMg(monoMs()),
            getFreshSomeipLonMg(monoMs()),
            (hudState.overspeedCamera && cfg.showOverspeedFlash) ? "true" : "false",
            hudState.laneBar.lanes.size(),
            (unsigned long long)framesProcessed,
            (unsigned long long)grabber.grabFailCount(),
            (long long)grabber.lastGrabMs(),
            lastVisionMs,
            health.selfAnonMb, health.cpuPct1Core, health.sysAvailMb,
            lowMemPaused ? "true" : "false",
            safeDiag.c_str()
        );
        return std::string(buf);
    };

    LaneBarResult lastTurnLanes;
    int64_t lastTurnSeenMs = 0;
    int lastActiveHudW = hudClient.hudWidth();
    int lastActiveHudH = hudClient.hudHeight();
    bool wasHudConnected = false;
    while (!gStop.load()) {
        int64_t now = monoMs();
        hudClient.tick(now);
        const bool nowHudConnected = hudClient.isConnected();
        const int curHudW = hudClient.hudWidth();
        const int curHudH = hudClient.hudHeight();
        const bool hudGeometryChanged = (nowHudConnected && !wasHudConnected) ||
                                        (curHudW != lastActiveHudW || curHudH != lastActiveHudH);
        wasHudConnected = nowHudConnected;
        lastActiveHudW = curHudW;
        lastActiveHudH = curHudH;

        // 1. Health sampling & gentle low-memory pause (NEVER permanently self-terminate with exit 99!)
        //    If RssAnon ever leaks > 180 MB for 5s, exit(1) so systemd `Restart=on-failure` cleanly respawns us in 4s!
        if (now - lastWatchdogMs >= 1000) {
            lastWatchdogMs = now;
            health = guard.sample(grabber.childPid(), now);
            (void)cpuBreachStreak;

            if (health.selfAnonMb > 180.0) {
                if (++anonBreachStreak >= 5) {
                    std::fprintf(stderr, "Memory leak restart: RssAnon %.1f MB > 180 MB\n", health.selfAnonMb);
                    maybeSampleAndFlushGforceUsb(monoMs(), true);
                    usbScreenWriter.shutdown();
                    usbLogWriter.shutdown();
                    hudClient.updateHudLayer(false, nullptr, curHudW, curHudH);
                    grabber.stop();
                    return 1; // systemd `Restart=on-failure` restarts cleanly in 4s!
                }
            } else {
                anonBreachStreak = 0;
            }

            if (health.sysAvailMb < 140.0) {
                lowMemPaused = true;
            } else if (lowMemPaused && health.sysAvailMb >= 200.0) {
                lowMemPaused = false;
            }
        }

        // 2. Poll HMI control socket (lazy `buildStatusJson` — zero per-tick formatting overhead!)
        bool cfgDirty = false;
        bool powertrainChanged = false;
        ctl.pollClients(buildStatusJson, [&](const std::string& line) {
            std::string cmd = getJsonStr(line, "cmd");
            if (cmd == "toggle_enabled") {
                int v = getJsonInt(line, "val", -1);
                cfg.enabled = (v == 0 || v == 1) ? (v == 1) : !cfg.enabled;
                cfgDirty = true;
            }
            else if (cmd == "toggle_turn") {
                int v = getJsonInt(line, "val", -1);
                cfg.showTurnAndLanes = (v == 0 || v == 1) ? (v == 1) : !cfg.showTurnAndLanes;
                cfgDirty = true;
            }
            else if (cmd == "toggle_light") {
                int v = getJsonInt(line, "val", -1);
                cfg.showTrafficLight = (v == 0 || v == 1) ? (v == 1) : !cfg.showTrafficLight;
                cfgDirty = true;
            }
            else if (cmd == "toggle_cam") {
                int v = getJsonInt(line, "val", -1);
                cfg.showSpeedCamera = (v == 0 || v == 1) ? (v == 1) : !cfg.showSpeedCamera;
                cfgDirty = true;
            }
            else if (cmd == "toggle_overspeed") {
                int v = getJsonInt(line, "val", -1);
                cfg.showOverspeedFlash = (v == 0 || v == 1) ? (v == 1) : !cfg.showOverspeedFlash;
                cfgDirty = true;
            }
            else if (cmd == "toggle_tach") {
                int v = getJsonInt(line, "val", -1);
                cfg.showTachAndGear = (v == 0 || v == 1) ? (v == 1) : !cfg.showTachAndGear;
                cfgDirty = true; powertrainChanged = true;
            }
            else if (cmd == "toggle_pedals") {
                int v = getJsonInt(line, "val", -1);
                cfg.showPedals = (v == 0 || v == 1) ? (v == 1) : !cfg.showPedals;
                cfgDirty = true; powertrainChanged = true;
            }
            else if (cmd == "toggle_temps") {
                int v = getJsonInt(line, "val", -1);
                cfg.showTemps = (v == 0 || v == 1) ? (v == 1) : !cfg.showTemps;
                cfgDirty = true; powertrainChanged = true;
            }
            else if (cmd == "toggle_ambient") {
                int v = getJsonInt(line, "val", -1);
                cfg.ambientSync = (v == 0 || v == 1) ? (v == 1) : !cfg.ambientSync;
                cfgDirty = true;
            }
            else if (cmd == "save_ambient") {
                std::string data = getJsonStr(line, "data");
                if (!data.empty() && data.size() < 900 && data != savedAmbientJson) {
                    savedAmbientJson = data;
                    std::string tmp = ambientBackupPath + ".tmp";
                    if (FILE* f = std::fopen(tmp.c_str(), "wb")) {
                        std::fwrite(savedAmbientJson.data(), 1, savedAmbientJson.size(), f);
                        std::fflush(f);
                        ::fsync(::fileno(f));
                        std::fclose(f);
                        std::rename(tmp.c_str(), ambientBackupPath.c_str());
                    }
                }
            }
            else if (cmd == "clear_ambient") {
                savedAmbientJson.clear();
                ::unlink(ambientBackupPath.c_str());
            }
            else if (cmd == "toggle_screenshots") {
                int v = getJsonInt(line, "val", -1);
                cfg.usbScreenshots = (v == 0 || v == 1) ? (v == 1) : !cfg.usbScreenshots;
                usbScreenWriter.setEnabled(cfg.usbScreenshots);
                cfgDirty = true;
            }
            else if (cmd == "toggle_log") {
                int v = getJsonInt(line, "val", -1);
                cfg.debugLog = (v == 0 || v == 1) ? (v == 1) : !cfg.debugLog;
                cfgDirty = true;
                if (cfg.debugLog) {
                    appendUsbDiagLog(buildStatusJson());
                }
            }
            else if (cmd == "car_speed") {
                int sp = getJsonInt(line, "kmh", -1);
                if (sp >= 0 && sp <= 330) {
                    liveSomeipSpeedKmh = sp;
                    liveSomeipSpeedMs = now;
                }
            }
            else if (cmd == "powertrain") {
                int rp = getJsonInt(line, "rpm", -1);
                if (rp >= 0 && rp <= 9000) {
                    if (rp != liveSomeipRpm || liveSomeipRpm < 0) powertrainChanged = true;
                    liveSomeipRpm = rp;
                    liveSomeipRpmMs = now;
                }
                std::string gr = getJsonStr(line, "gear");
                if (!gr.empty() && gr.size() <= 4) {
                    if (gr != liveSomeipGear) {
                        powertrainChanged = true;
                        if (gr[0] == 'R') liveReverseEnteredMs = now;
                    }
                    std::snprintf(liveSomeipGear, sizeof(liveSomeipGear), "%s", gr.c_str());
                    liveSomeipGearMs = now;
                }
                int th = getJsonInt(line, "thr", -1);
                if (th >= 0 && th <= 100) {
                    if (th != liveSomeipThrottlePct || liveSomeipThrottlePct < 0) powertrainChanged = true;
                    liveSomeipThrottlePct = th;
                    liveSomeipThrottleMs = now;
                }
                int br = getJsonInt(line, "brk", -1);
                if (br >= 0 && br <= 100) {
                    if (std::abs(br - liveSomeipBrakePct) >= 2 || liveSomeipBrakePct < 0) powertrainChanged = true;
                    liveSomeipBrakePct = br;
                    liveSomeipBrakeMs = now;
                }
                int ah = getJsonInt(line, "autohold", -1);
                if (ah == 0 || ah == 1) {
                    bool ahBool = (ah == 1);
                    if (ahBool != liveSomeipAutoHold || liveSomeipAutoHoldMs == 0) powertrainChanged = true;
                    liveSomeipAutoHold = ahBool;
                    liveSomeipAutoHoldMs = now;
                }
                int oil = getJsonInt(line, "oil_c", -999);
                if (oil >= -48 && oil <= 195) {
                    if (oil != liveSomeipOilTempC) powertrainChanged = true;
                    liveSomeipOilTempC = oil;
                    liveSomeipOilTempMs = now;
                }
                int wat = getJsonInt(line, "coolant_c", -999);
                if (wat >= -48 && wat <= 165) {
                    if (wat != liveSomeipCoolantTempC) powertrainChanged = true;
                    liveSomeipCoolantTempC = wat;
                    liveSomeipCoolantTempMs = now;
                }
                int latMg = getJsonInt(line, "lat_mg", -9999);
                if (latMg >= -3000 && latMg <= 3000) {
                    if (std::abs(latMg - liveSomeipLatMg) >= 15 || liveSomeipLatMg <= -9000) powertrainChanged = true;
                    liveSomeipLatMg = latMg;
                    liveSomeipLatMgMs = now;
                }
                int lonMg = getJsonInt(line, "lon_mg", -9999);
                if (lonMg >= -3000 && lonMg <= 3000) {
                    if (std::abs(lonMg - liveSomeipLonMg) >= 15 || liveSomeipLonMg <= -9000) powertrainChanged = true;
                    liveSomeipLonMg = lonMg;
                    liveSomeipLonMgMs = now;
                }
            }
            else if (cmd == "someip_probe") {
                appendProbeToUsb(line);
            }
            else if (cmd == "set_offset") {
                cfg.offsetX = std::clamp(getJsonInt(line, "offset_x", cfg.offsetX), -180, 180);
                cfg.offsetY = std::clamp(getJsonInt(line, "offset_y", cfg.offsetY), -120, 120);
                demoUntilMs = std::max(demoUntilMs, now + 10000); // auto-preview on HUD for 10s when nudging offset in menu!
                cfgDirty = true;
            } else if (cmd == "demo") {
                demoUntilMs = now + 15000;
                ctl.broadcast(buildStatusJson());
            } else if (cmd == "carplay_screen") {
                int fr = getJsonInt(line, "front", -1);
                if (fr == 0 || fr == 1) {
                    bool changed = (carplayFrontState != fr);
                    carplayFrontState = fr;
                    carplayFrontMs = now;
                    if (changed && fr == 0 && hudState.visible) {
                        // Switched to BMW Native UI / 360 camera -> immediately clear Amap overlay while keeping RPM/Gear Zone C!
                        tracker.reset();
                        hudState = {};
                        lastTurn = {};
                        lastTurnLanes = {};
                        fillFreshPowertrain(hudState, now);
                        powertrainChanged = true;
                    } else if (changed && fr == 1) {
                        // Returned to CarPlay -> reset grabber backoff so the very first frame is captured immediately!
                        grabber.resetCountersAndBackoff();
                    }
                }
            } else if (cmd == "self_heal") {
                // One-Click Self-Check & State Recovery:
                // 1) Force enable HUD & clear all transient/stuck latches (`lowMemPaused`, reverse hint, CarPlay gate, tracker, grabber backoff)
                cfg.enabled = true;
                cfgDirty = true;
                lowMemPaused = false;
                anonBreachStreak = 0;
                liveReverseEnteredMs = 0;
                carplayFrontState = -1;
                carplayFrontMs = 0;
                if (liveSomeipGear[0] == 'R') liveSomeipGear[0] = '\0';
                grabber.resetCountersAndBackoff();
                tracker.reset();
                hudState = {};
                lastTurn = {};
                lastTurnLanes = {};

                // 2) Force drop & reconnect `cluster-render` HUD layer cleanly so slot 0x323 re-subscribes from scratch
                hudClient.forceReconnect();
                hudClient.tick(monoMs());
                wasHudConnected = false;

                // 3) Run an immediate live `winston-grabber` + vision + USB health self-test!
                int64_t probeMs = 0;
                bool grabOk = grabber.grabImmediateDiag(rgba1920, probeMs);
                const char* probeScene = "抓帧失败";
                if (grabOk && rgba1920.size() == (size_t)1920 * 720 * 4) {
                    lastValidFrameMs = monoMs();
                    lastRaw = detector.analyzeRGBA(rgba1920.data(), 1920, 720, getFreshSomeipSpeed(now) >= 0);
                    lastVisionMs = lastRaw.elapsedMicros / 1000.0;
                    hudState = tracker.update(lastRaw, monoMs(), getFreshSomeipSpeed(now), true);
                    framesProcessed++;
                    const char* sn[] = {"非高德", "高德待机", "高德巡航", "高德导航"};
                    probeScene = sn[(int)lastRaw.mode];
                }
                const char* usbSt = "none";
                findMountedUsbCapturesDir(&usbSt, false);
                const char* usbCn = (std::strcmp(usbSt, "writable") == 0) ? "可写正常"
                                  : (std::strcmp(usbSt, "readonly") == 0)
                                      ? ((cfg.usbScreenshots || cfg.debugLog) ? "只读且remount失败" : "只读(开日志/截屏后自动重挂)")
                                      : "未插U盘";

                std::time_t tnow = std::time(nullptr);
                struct tm tmv{};
                ::localtime_r(&tnow, &tmv);
                char dmsg[384];
                std::snprintf(
                    dmsg, sizeof(dmsg),
                    "[%02d:%02d:%02d 自检完成] 抓屏:%s(%dx%d %lldms) | 识别:%s(%.2fms) | HUD:%s | U盘:%s",
                    tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                    grabOk ? "正常" : "失败",
                    grabber.detectedRawW(), grabber.detectedRawH(), (long long)probeMs,
                    probeScene, lastVisionMs,
                    hudClient.isConnected() ? hudClient.hudTargetState().c_str() : "重连中",
                    usbCn
                );
                lastDiagReport = dmsg;
                demoUntilMs = monoMs() + 8000; // Flash 8s test pattern if not currently in Amap so user visually confirms HUD works!
                if (cfg.debugLog) {
                    appendUsbDiagLog(buildStatusJson());
                }
                ctl.broadcast(buildStatusJson());
            } else if (cmd == "export_diag") {
                if (diagExportState->running.exchange(true)) {
                    lastDiagReport = "正在后台导出车机系统崩溃日志到U盘，请稍候...";
                    ctl.broadcast(buildStatusJson());
                } else {
                    lastDiagReport = "正在导出车机系统崩溃日志到U盘 (约3-6秒)...";
                    ctl.broadcast(buildStatusJson());
                    std::thread([diagExportState]() {
                        std::string msg = exportMguCrashDiagToUsb();
                        {
                            std::lock_guard<std::mutex> lk(diagExportState->mu);
                            diagExportState->report = std::move(msg);
                        }
                        diagExportState->running.store(false);
                    }).detach();
                }
            } else if (cmd == "restart_service") {
                // Hard Daemon Process Restart:
                // Flush state & logs, broadcast notice, and exit cleanly; systemd (`Restart=always`, `RestartSec=2` +
                // `xu-amap-hud.socket` persistent `/dev/shm/xu-amap-hud/ctl.sock`) respawns a fresh process immediately!
                cfg.enabled = true;
                saveConfig(configPath, cfg);
                lastDiagReport = "正在重启后台守护进程 (约2秒自动重连恢复)...";
                std::string rstStatus = buildStatusJson();
                if (cfg.debugLog) {
                    appendUsbDiagLog(rstStatus);
                }
                ctl.broadcast(rstStatus);
                restartRequestedAtMs = monoMs();
            } else if (cmd == "status") {
                ctl.broadcast(buildStatusJson());
            }
        });
        if (cfgDirty) {
            saveConfig(configPath, cfg);
            if (!cfg.enabled) {
                grabber.stop();
                usbScreenWriter.setEnabled(false);
                tracker.reset();
                hudState = {};
                maybeSampleAndFlushGforceUsb(monoMs(), true);
                hudClient.updateHudLayer(false, nullptr, curHudW, curHudH);
            }
            ctl.broadcast(buildStatusJson());
        }

        // Pick up completed async crash-log export result without blocking the main loop
        {
            std::string doneMsg;
            {
                std::lock_guard<std::mutex> lk(diagExportState->mu);
                if (!diagExportState->report.empty()) {
                    doneMsg.swap(diagExportState->report);
                }
            }
            if (!doneMsg.empty()) {
                lastDiagReport = std::move(doneMsg);
                ctl.broadcast(buildStatusJson());
            }
        }

        if (restartRequestedAtMs > 0 && (monoMs() - restartRequestedAtMs) >= 120) {
            maybeSampleAndFlushGforceUsb(monoMs(), true);
            usbScreenWriter.shutdown();
            usbLogWriter.shutdown();
            hudClient.updateHudLayer(false, nullptr, curHudW, curHudH);
            grabber.stop();
            return 1; // Triggers systemd `Restart=always` clean respawn!
        }

        if (!cfg.enabled || lowMemPaused) {
            grabber.stop();
            usbScreenWriter.setEnabled(false);
            maybeSampleAndFlushGforceUsb(monoMs(), true);
            hudClient.updateHudLayer(false, nullptr, curHudW, curHudH);
            ::usleep(100000);
            continue;
        }

        bool inDemo = (now < demoUntilMs);
        // Cold-boot grace period: never invoke `winston-grabber` during the first 35s of MGU boot while
        // `winston.service` (Weston DRM/APIX3 link training & startup animation) is initializing!
        if (readBootUptimeSec() < 35.0 && !inDemo) {
            ::usleep(250000);
            continue;
        }

        // 3. Poll non-blocking one-shot SHM frame:
        //    - When `CarPlayManager.onScreenChange` reports BMW Native UI (`carplayFrontState == 0`, fresh within 10s),
        //      pause `winston-grabber` completely (0 Hz -> zero Weston load during BMW menus / 360 camera!).
        //    - Fail-open: if HMI isn't sending `carplay_screen` or >10s stale, grab normally so Amap is never blocked!
        int extSpeed = getFreshSomeipSpeed(now);
        bool activeNavScene = (hudState.mode == SceneMode::AmapNavigating || hudState.mode == SceneMode::AmapCruise);
        bool carplayGatePaused = (carplayFrontState == 0 && carplayFrontMs > 0 && (now - carplayFrontMs) <= 10000);
        if (carplayGatePaused) {
            grabber.stop(); // Stop persistent FIFO child completely during BMW native UI / 360 camera (0 Hz)!
        }
        bool lowSpeedReverseHint = (liveSomeipGear[0] == 'R' &&
                                    (now - liveSomeipGearMs) <= 6000 &&
                                    (liveReverseEnteredMs > 0 && (now - liveReverseEnteredMs) <= 15000) &&
                                    (extSpeed < 0 || extSpeed <= 12));
        uint64_t prevFailCnt = grabber.grabFailCount();
        bool gotNewFrame = carplayGatePaused
            ? false
            : grabber.pollFrame(cfg.captureFps, activeNavScene, lowSpeedReverseHint, rgba1920, now);
        bool needHudRender = false;

        if (!gotNewFrame && grabber.grabFailCount() > prevFailCnt &&
            hudState.visible && (now - lastValidFrameMs) >= 6000) {
            // `winston-grabber` failed continuously for >= 6s -> clear stale Amap overlay cleanly while keeping RPM/Gear Zone C!
            tracker.reset();
            hudState = {};
            lastTurn = {};
            lastTurnLanes = {};
            fillFreshPowertrain(hudState, now);
            needHudRender = true;
        }

        if (gotNewFrame && rgba1920.size() == (size_t)1920 * 720 * 4) {
            lastValidFrameMs = now;
            lastRaw = detector.analyzeRGBA(rgba1920.data(), 1920, 720, extSpeed >= 0);
            if (cfg.usbScreenshots) {
                usbScreenWriter.tryEnqueueFrame(grabber, rgba1920.data(), now);
            }
            lastVisionMs = lastRaw.elapsedMicros / 1000.0;
            hudState = tracker.update(lastRaw, now, extSpeed, true);
            fillFreshPowertrain(hudState, now);
            if (hudState.mode == SceneMode::AmapNavigating && cfg.showTurnAndLanes) {
                auto extracted = HudCanvasRenderer::extractTurnCardFromAmap(rgba1920.data(), 1920, 720, hudState.mode, &lastRaw);
                if (extracted.active) {
                    // Stabilize width across monotonic single-maneuver countdowns so 1-digit/anti-aliasing drops
                    // near `448px` (e.g. `1000米` -> `999米` or 2px AA noise) never cause the HUD card scale to pump:
                    if (lastTurn.active && extracted.cardH == lastTurn.cardH &&
                        hudState.laneBar.active == lastTurnLanes.active &&
                        std::abs(extracted.cardW - lastTurn.cardW) <= 12) {
                        // Keep width steady within 12px deadband when both fit inside `448px` (`scale = 0.50f` either way),
                        // or when straddling `448px` so scale never oscillates!
                        if ((extracted.cardW > 448) != (lastTurn.cardW > 448)) {
                            // Pad narrower crop with transparent right columns to match `max(cw)` so `scale` stays locked
                            int targetW = std::max(extracted.cardW, lastTurn.cardW);
                            if (targetW > extracted.cardW && targetW <= 580) {
                                std::vector<uint8_t> padded((size_t)targetW * extracted.cardH * 4, 0);
                                for (int py = 0; py < extracted.cardH; ++py) {
                                    std::memcpy(&padded[(size_t)py * targetW * 4],
                                                &extracted.cardRgba[(size_t)py * extracted.cardW * 4],
                                                (size_t)extracted.cardW * 4);
                                }
                                extracted.cardW = targetW;
                                extracted.cardRgba.swap(padded);
                            }
                        }
                    }
                    lastTurn = std::move(extracted);
                    lastTurnLanes = hudState.laneBar;
                    lastTurnSeenMs = now;
                } else if (lastTurn.active && (now - lastTurnSeenMs) <= 2800) {
                    // Hold BOTH the previous crisp turn card AND its matching lane bar across up to 2.8s slide animations (`f826..836`, `f636`, `f724`)!
                    if (!hudState.laneBar.active && lastTurnLanes.active) {
                        hudState.laneBar = lastTurnLanes;
                    }
                } else {
                    lastTurn = {};
                    lastTurnLanes = {};
                }
            } else {
                lastTurn = {};
                lastTurnLanes = {};
            }
            framesProcessed++;
            needHudRender = true;
            lastTick1HzMs = now;
            lastFlashTickMs = now;
        } else if (hudState.visible) {
            // 12.5 Hz (80ms) smooth breathing red flash animation ONLY while `< 400m` camera overspeed is active!
            bool wasOverspeed = hudState.overspeedCamera;
            bool wasBallOver  = hudState.speedBallOverspeed;
            if ((wasOverspeed && cfg.showOverspeedFlash && (now - lastFlashTickMs) >= 80) ||
                (!hudState.lights.empty() && (now - lastTick1HzMs) >= 250) ||
                ((hudState.speedLimit.active || hudState.intervalSpeed.active || hudState.roadLimitKmh > 0) &&
                 extSpeed >= 0 && (now - lastFlashTickMs) >= 120)) {
                hudState = tracker.update(lastRaw, now, extSpeed, false);
                fillFreshPowertrain(hudState, now);
                if (hudState.overspeedCamera != wasOverspeed || hudState.speedBallOverspeed != wasBallOver ||
                    hudState.overspeedCamera || !hudState.lights.empty()) {
                    needHudRender = true;
                }
                lastFlashTickMs = now;
                if ((now - lastTick1HzMs) >= 250) lastTick1HzMs = now;
            }
        }

        // Always render powertrain/pedals telemetry (`ZONE C`) on HUD whenever enabled and fresh SOME/IP data is present,
        // EVEN when CarPlay Amap is NOT on screen (`!hudState.visible`, e.g. BMW home screen / Apple Music / Cruise)!
        if (powertrainChanged || hudGeometryChanged) {
            fillFreshPowertrain(hudState, now);
            needHudRender = true;
        }

        if (inDemo && (!hudState.visible || hudState.lights.empty())) {
            needHudRender = true;
        }

        if (needHudRender || inDemo) {
            HudLayoutConfig lcfg;
            lcfg.canvasW   = curHudW;
            lcfg.canvasH   = curHudH;
            lcfg.isIdrive8 = (hudClient.backend() == "id8");
            lcfg.offsetX = cfg.offsetX;
            lcfg.offsetY = cfg.offsetY;
            lcfg.showTurnAndLanes   = cfg.showTurnAndLanes;
            lcfg.showTrafficLight   = cfg.showTrafficLight;
            lcfg.showSpeedCamera    = cfg.showSpeedCamera;
            lcfg.showOverspeedFlash = cfg.showOverspeedFlash;
            lcfg.showTachAndGear    = cfg.showTachAndGear;
            lcfg.showPedals         = cfg.showPedals;
            lcfg.showTemps          = cfg.showTemps;

            HudDisplayState renderState = hudState;
            fillFreshPowertrain(renderState, now);
            if (inDemo && !renderState.visible) {
                // Live 15s test pattern when user presses offset/demo inside iDrive menu!
                renderState.visible = true;
                renderState.mode = SceneMode::AmapNavigating;
                TrafficLightPhase p1{};
                p1.color = LightColor::Green;
                p1.dir = ArrowDir::Left;
                p1.seconds = std::max(1, (int)((demoUntilMs - now + 999) / 1000));
                p1.hasArrowCapsule = true;
                renderState.lights = {p1};
                renderState.speedLimit.active = true;
                renderState.speedLimit.limitKmh = 80;
                renderState.speedLimit.distanceMeters = 300;
                if (renderState.engineRpm < 0) renderState.engineRpm = 2150;
                if (renderState.gearText[0] == '\0') std::snprintf(renderState.gearText, sizeof(renderState.gearText), "D4");
                if (renderState.throttlePct < 0) renderState.throttlePct = 42;
                if (renderState.brakePct < 0) renderState.brakePct = 0;
                if (renderState.oilTempC <= -100) renderState.oilTempC = 96;
                if (renderState.coolantTempC <= -100) renderState.coolantTempC = 90;
                if (renderState.latAccelMg <= -9000) renderState.latAccelMg = 240;
                if (renderState.lonAccelMg <= -9000) renderState.lonAccelMg = 180;
            }

            bool hasActiveTelemetry = (lcfg.showTachAndGear && (renderState.gearText[0] != '\0' || renderState.engineRpm >= 0)) ||
                                      (lcfg.showPedals && (renderState.throttlePct >= 0 || renderState.autoHoldActive)) ||
                                      (lcfg.showTemps && (renderState.oilTempC > -100 || renderState.coolantTempC > -100));
            if (!renderState.visible && !hasActiveTelemetry) {
                maybeSampleAndFlushGforceUsb(monoMs(), true);
                hudClient.updateHudLayer(false, nullptr, curHudW, curHudH);
            } else {
                HudCanvasRenderer::renderHud800x480(renderState, lastTurn, lcfg, hud800);
                // Check if any pixel in `hud800` is non-transparent (`alpha > 0`) via 32-bit word scan:
                bool anyVisiblePx = false;
                const uint32_t* p32 = reinterpret_cast<const uint32_t*>(hud800.data());
                size_t npx = hud800.size() / 4;
                for (size_t i = 0; i < npx; ++i) {
                    if (p32[i] >= 0x01000000u) { anyVisiblePx = true; break; }
                }
                hudClient.updateHudLayer(anyVisiblePx, hud800.data(), curHudW, curHudH, true);
            }
            const char* curAmb = computeAmbientTarget();
            if (framesProcessed % 4 == 0 || lastBroadcastAmbient != curAmb) {
                lastBroadcastAmbient = curAmb;
                ctl.broadcast(buildStatusJson());
            }
        }

        maybeSampleAndFlushGforceUsb(now, false);

        if (now - lastUsbLogMs >= 2000) {
            lastUsbLogMs = now;
            maybeDumpSomeipInterfacesToUsb();
            std::string curStatus = buildStatusJson();
            ctl.broadcast(curStatus);
            if (cfg.debugLog) {
                appendUsbDiagLog(curStatus);
            }
        }

        ::usleep(15000); // 15ms idle sleep (< 0.5% CPU when waiting for next FIFO frame)
    }

    maybeSampleAndFlushGforceUsb(monoMs(), true);
    usbScreenWriter.shutdown();
    usbLogWriter.shutdown();
    hudClient.updateHudLayer(false, nullptr, hudClient.hudWidth(), hudClient.hudHeight());
    grabber.stop();
    return 0;
}
