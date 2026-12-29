#include "cluster_render_ipc.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace amap_hud {
namespace {

constexpr uint8_t kMsgJson  = 0x4a; // 'J'
constexpr uint8_t kMsgFrame = 0x46; // 'F'
constexpr uint32_t kHudRef  = 1;

inline void writeU16LE(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

inline void writeU32LE(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff);
    p[3] = (uint8_t)((v >> 24) & 0xff);
}

inline uint32_t readU32LE(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Minimal JSON string field extractor for cluster-render status events
std::string extractJsonStr(const std::string& s, const char* key) {
    std::string pat = std::string("\"") + key + "\":\"";
    size_t pos = s.find(pat);
    if (pos == std::string::npos) return {};
    pos += pat.size();
    size_t end = s.find('"', pos);
    if (end == std::string::npos) return {};
    return s.substr(pos, end - pos);
}

} // namespace

ClusterRenderClient::ClusterRenderClient(std::string socketPath, std::string appId)
    : socketPath_(std::move(socketPath)), appId_(std::move(appId)) {}

ClusterRenderClient::~ClusterRenderClient() {
    closeSocket();
}

bool ClusterRenderClient::parseHudTargetSize(const std::string& targets, int& outW, int& outH) {
    size_t pos = 0;
    while (pos < targets.size()) {
        size_t comma = targets.find(',', pos);
        std::string item = (comma == std::string::npos) ? targets.substr(pos) : targets.substr(pos, comma - pos);
        while (!item.empty() && (item.front() == ' ' || item.front() == '\t')) item.erase(item.begin());
        if (item.compare(0, 4, "hud:") == 0) {
            unsigned tw = 0, th = 0;
            if (std::sscanf(item.c_str() + 4, "%ux%u", &tw, &th) == 2 &&
                tw >= 120 && tw <= 2048 && th >= 80 && th <= 1200) {
                outW = (int)tw;
                outH = (int)th;
                return true;
            }
            return false;
        }
        if (comma == std::string::npos) break;
        pos = comma + 1;
    }
    return false;
}

void ClusterRenderClient::closeSocket() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    ready_ = false;
    layerCreated_ = false;
    layerW_ = 0;
    layerH_ = 0;
    lastVisible_ = false;
    needFullUpload_ = true;
    inBuf_.clear();
    hudTargetState_ = "disconnected";
    layerState_ = "idle";
}

void ClusterRenderClient::forceReconnect() {
    if (fd_ >= 0 && layerCreated_) {
        sendJson("{\"op\":\"drop\",\"ref\":1}");
    }
    closeSocket();
    lastConnectAttemptMs_ = 0; // Allow immediate reconnect on the very next `tick()`!
}

bool ClusterRenderClient::tryConnect(int64_t nowMs) {
    if (fd_ >= 0) return true;
    if (nowMs - lastConnectAttemptMs_ < 1000) return false;
    lastConnectAttemptMs_ = nowMs;

#ifdef SOCK_CLOEXEC
    int s = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
#else
    int s = ::socket(AF_UNIX, SOCK_STREAM, 0);
#endif
    if (s < 0) return false;
#ifndef SOCK_CLOEXEC
    ::fcntl(s, F_SETFD, FD_CLOEXEC);
#endif

    int flags = ::fcntl(s, F_GETFL, 0);
    if (flags >= 0) ::fcntl(s, F_SETFL, flags | O_NONBLOCK);
    int sndBuf = 2 * 1024 * 1024;
    ::setsockopt(s, SOL_SOCKET, SO_SNDBUF, &sndBuf, sizeof(sndBuf));
#ifdef SO_NOSIGPIPE
    int one = 1;
    ::setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif

    struct sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (socketPath_.size() >= sizeof(addr.sun_path)) {
        ::close(s);
        return false;
    }
    std::strncpy(addr.sun_path, socketPath_.c_str(), sizeof(addr.sun_path) - 1);

    if (::connect(s, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        if (errno != EINPROGRESS) {
            ::close(s);
            return false;
        }
    }

    fd_ = s;
    ready_ = false;
    layerCreated_ = false;
    lastVisible_ = false;
    needFullUpload_ = true;
    inBuf_.clear();
    hudTargetState_ = "connecting";

    char hello[256];
    std::snprintf(hello, sizeof(hello), "{\"op\":\"hello\",\"app\":\"%s\",\"proto\":1}", appId_.c_str());
    if (!sendJson(hello)) {
        closeSocket();
        return false;
    }
    return true;
}

void ClusterRenderClient::tick(int64_t nowMs) {
    if (fd_ < 0) {
        tryConnect(nowMs);
    }
    if (fd_ >= 0) {
        readIncoming();
    }
}

void ClusterRenderClient::readIncoming() {
    uint8_t tmp[4096];
    while (fd_ >= 0) {
        ssize_t n = ::recv(fd_, tmp, sizeof(tmp), 0);
        if (n > 0) {
            inBuf_.insert(inBuf_.end(), tmp, tmp + n);
        } else if (n == 0) {
            closeSocket();
            return;
        } else {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
            closeSocket();
            return;
        }
    }

    size_t off = 0;
    while (inBuf_.size() - off >= 5) {
        uint32_t len = readU32LE(&inBuf_[off]);
        if (len < 1 || len > 8 * 1024 * 1024) {
            closeSocket();
            return;
        }
        if (inBuf_.size() - off < 4 + len) break;
        uint8_t type = inBuf_[off + 4];
        if (type == kMsgJson) {
            std::string body(reinterpret_cast<const char*>(&inBuf_[off + 5]), len - 1);
            handleJsonEvent(body);
        }
        off += 4 + len;
    }
    if (off > 0) {
        inBuf_.erase(inBuf_.begin(), inBuf_.begin() + (ptrdiff_t)off);
    }
}

void ClusterRenderClient::handleJsonEvent(const std::string& json) {
    std::string ev = extractJsonStr(json, "ev");
    if (ev == "hello") {
        std::string be = extractJsonStr(json, "backend");
        if (!be.empty()) backend_ = be;
        std::string targets = extractJsonStr(json, "targets");
        int tw = 0, th = 0;
        if (parseHudTargetSize(targets, tw, th)) {
            if (tw != hudW_ || th != hudH_) {
                hudW_ = tw;
                hudH_ = th;
            }
        }
        ready_ = true;
        hudTargetState_ = "ready";
        needFullUpload_ = true;
    } else if (ev == "target") {
        if (extractJsonStr(json, "target") == "hud") {
            hudTargetState_ = extractJsonStr(json, "state");
            // Also accept optional target `w`/`h` or `size` if a future cluster-render emits it dynamically
            std::string sz = extractJsonStr(json, "size");
            int tw = 0, th = 0;
            if (!sz.empty() && parseHudTargetSize("hud:" + sz, tw, th) && (tw != hudW_ || th != hudH_)) {
                hudW_ = tw;
                hudH_ = th;
            }
        }
    } else if (ev == "layer") {
        std::string prevSt = layerState_;
        layerState_ = extractJsonStr(json, "state");
        if (layerState_ == "shown" && prevSt != "shown") {
            needFullUpload_ = true;
        }
    } else if (ev == "quarantine") {
        hudTargetState_ = "quarantined";
    }
}

bool ClusterRenderClient::sendRaw(const void* data, size_t len) {
    if (fd_ < 0) return false;
    const uint8_t* p = static_cast<const uint8_t*>(data);
    size_t sent = 0;
    int spins = 0;
    while (sent < len) {
        int flags = 0;
#ifdef MSG_NOSIGNAL
        flags |= MSG_NOSIGNAL;
#endif
        ssize_t n = ::send(fd_, p + sent, len - sent, flags);
        if (n > 0) {
            sent += (size_t)n;
            spins = 0;
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && spins < 8) {
            spins++;
            ::usleep(1000);
        } else {
            closeSocket();
            return false;
        }
    }
    return true;
}

bool ClusterRenderClient::sendJson(const std::string& jsonBody) {
    std::vector<uint8_t> pkt(5 + jsonBody.size());
    writeU32LE(pkt.data(), (uint32_t)(jsonBody.size() + 1));
    pkt[4] = kMsgJson;
    std::memcpy(pkt.data() + 5, jsonBody.data(), jsonBody.size());
    return sendRaw(pkt.data(), pkt.size());
}

bool ClusterRenderClient::sendWholeFrame(uint32_t ref, uint64_t frameId, const uint8_t* fullRgba, int fullW, int fullH) {
    size_t pxBytes = (size_t)fullW * fullH * 4;
    size_t bodyLen = 14 + pxBytes;
    outPkt_.resize(5 + bodyLen);
    writeU32LE(&outPkt_[0], (uint32_t)(bodyLen + 1));
    outPkt_[4] = kMsgFrame;
    writeU32LE(&outPkt_[5], ref);
    writeU32LE(&outPkt_[9], (uint32_t)(frameId & 0xffffffffu));
    writeU32LE(&outPkt_[13], (uint32_t)(frameId >> 32));
    writeU16LE(&outPkt_[17], 0); // rect count = 0 -> whole image
    std::memcpy(&outPkt_[19], fullRgba, pxBytes);
    return sendRaw(outPkt_.data(), outPkt_.size());
}

bool ClusterRenderClient::sendFrameRect(uint32_t ref, uint64_t frameId, int rx, int ry, int rw, int rh,
                                        const uint8_t* fullRgba, int fullW) {
    size_t pxBytes = (size_t)rw * rh * 4;
    size_t headLen = 14 + 8; // 1 rect
    size_t bodyLen = headLen + pxBytes;
    outPkt_.resize(5 + bodyLen);
    writeU32LE(&outPkt_[0], (uint32_t)(bodyLen + 1));
    outPkt_[4] = kMsgFrame;
    writeU32LE(&outPkt_[5], ref);
    writeU32LE(&outPkt_[9], (uint32_t)(frameId & 0xffffffffu));
    writeU32LE(&outPkt_[13], (uint32_t)(frameId >> 32));
    writeU16LE(&outPkt_[17], 1);
    writeU16LE(&outPkt_[19], (uint16_t)rx);
    writeU16LE(&outPkt_[21], (uint16_t)ry);
    writeU16LE(&outPkt_[23], (uint16_t)rw);
    writeU16LE(&outPkt_[25], (uint16_t)rh);

    uint8_t* dst = &outPkt_[27];
    for (int y = 0; y < rh; ++y) {
        const uint8_t* srcRow = fullRgba + (((size_t)(ry + y) * fullW + rx) * 4);
        std::memcpy(dst + (size_t)y * rw * 4, srcRow, (size_t)rw * 4);
    }
    return sendRaw(outPkt_.data(), outPkt_.size());
}

void ClusterRenderClient::updateHudLayer(bool visible, const uint8_t* rgba, int w, int h, bool yieldToPopups) {
    if (fd_ < 0 || !ready_) return;
    if (w <= 0 || h <= 0) {
        w = hudW_;
        h = hudH_;
    }

    if (layerCreated_ && (w != layerW_ || h != layerH_)) {
        // Target HUD dimensions changed (e.g. `0x323` 800x480 -> F-Series `0x373` 480x240): drop old layer & recreate cleanly
        sendJson("{\"op\":\"drop\",\"ref\":1}");
        layerCreated_ = false;
        lastVisible_ = false;
        needFullUpload_ = true;
    }

    if (!layerCreated_) {
        if (!visible) return; // Don't even allocate/claim a layer until we actually have visible pixels!
        char msg[360];
        std::snprintf(
            msg, sizeof(msg),
            "{\"op\":\"layer\",\"ref\":%u,\"target\":\"hud\",\"kind\":\"image\",\"class\":\"content\","
            "\"contend\":1,\"x\":0,\"y\":0,\"w\":%d,\"h\":%d,\"iw\":%d,\"ih\":%d,\"visible\":0,\"yield\":%d}",
            kHudRef, w, h, w, h, yieldToPopups ? 1 : 0
        );
        if (!sendJson(msg)) return;
        layerCreated_ = true;
        layerW_ = w;
        layerH_ = h;
        lastVisible_ = false;
        lastYield_ = yieldToPopups;
        needFullUpload_ = true;
        prevCanvas_.assign((size_t)w * h * 4, 0);
    }

    if (!visible) {
        if (lastVisible_) {
            if (sendJson("{\"op\":\"set\",\"ref\":1,\"visible\":0}")) {
                lastVisible_ = false;
            }
        }
        return;
    }
    if (!rgba) return;

    // Upload pixels BEFORE setting visible=1 so no stale frame ever flashes on the windshield!
    size_t totalBytes = (size_t)w * h * 4;
    if (needFullUpload_ || prevCanvas_.size() != totalBytes) {
        if (!sendWholeFrame(kHudRef, frameSeq_++, rgba, w, h)) return;
        prevCanvas_.assign(rgba, rgba + totalBytes);
        needFullUpload_ = false;
    } else {
        // Compute tight dirty bounding rectangle against `prevCanvas_`:
        //   - Standard 800x480 iDrive 7 HUD: optical window is strictly inside `y = 80..410`
        //   - Compact HUDs (`480x240` F40/F44 combiner, `353x203` iDrive 8): whole canvas is visible (`y = 0..h-1`)!
        const bool isStandard800x480 = (w == 800 && h == 480);
        int yScan0 = isStandard800x480 ? 80 : 0;
        int yScan1 = isStandard800x480 ? 410 : (h - 1);
        int minX = w, maxX = -1, minY = h, maxY = -1;
        for (int y = yScan0; y <= yScan1; ++y) {
            const uint32_t* pNew = reinterpret_cast<const uint32_t*>(rgba + (size_t)y * w * 4);
            const uint32_t* pOld = reinterpret_cast<const uint32_t*>(prevCanvas_.data() + (size_t)y * w * 4);
            for (int x = 0; x < w; ++x) {
                if (pNew[x] != pOld[x]) {
                    if (x < minX) minX = x;
                    if (x > maxX) maxX = x;
                    if (y < minY) minY = y;
                    if (y > maxY) maxY = y;
                }
            }
        }
        if (maxX >= minX && maxY >= minY) {
            int rw = maxX - minX + 1;
            int rh = maxY - minY + 1;
            if ((size_t)rw * rh * 4 * 2 >= totalBytes) {
                if (!sendWholeFrame(kHudRef, frameSeq_++, rgba, w, h)) return;
                std::memcpy(prevCanvas_.data(), rgba, totalBytes);
            } else {
                if (!sendFrameRect(kHudRef, frameSeq_++, minX, minY, rw, rh, rgba, w)) return;
                for (int y = minY; y <= maxY; ++y) {
                    size_t off = ((size_t)y * w + minX) * 4;
                    std::memcpy(prevCanvas_.data() + off, rgba + off, (size_t)rw * 4);
                }
            }
        }
    }

    if (!lastVisible_ || lastYield_ != yieldToPopups) {
        char setMsg[160];
        std::snprintf(setMsg, sizeof(setMsg), "{\"op\":\"set\",\"ref\":1,\"visible\":1,\"contend\":1,\"yield\":%d}",
                      yieldToPopups ? 1 : 0);
        if (sendJson(setMsg)) {
            lastVisible_ = true;
            lastYield_ = yieldToPopups;
        }
    }
}

} // namespace amap_hud
