#pragma once
// Native C++17 non-blocking client for `cluster-render` Protocol v1 (`/dev/shm/cluster-render/render.sock`).
// Sends dirty-rect RGBA8 updates to BMW iDrive 7 HUD target (`hud`, slot 0x323, 800x480) with `yield=1`
// so native BMW HUD pop-ups (calls, media lists, warnings) always take priority cleanly.

#include <cstdint>
#include <string>
#include <vector>

namespace amap_hud {

class ClusterRenderClient {
public:
    explicit ClusterRenderClient(std::string socketPath = "/dev/shm/cluster-render/render.sock",
                                 std::string appId = "xu_amap_hud");
    ~ClusterRenderClient();

    ClusterRenderClient(const ClusterRenderClient&) = delete;
    ClusterRenderClient& operator=(const ClusterRenderClient&) = delete;

    // Poll socket events / reconnect if needed (non-blocking).
    void tick(int64_t nowMs);

    // Push RGBA8 HUD canvas (`visible=false` hides layer immediately so the HUD slot is released).
    // Automatically computes minimal dirty bounding rect against the last sent frame!
    void updateHudLayer(bool visible, const uint8_t* rgba, int w, int h, bool yieldToPopups = true);

    bool isConnected() const { return fd_ >= 0 && ready_; }
    const std::string& backend() const { return backend_; }
    int hudWidth() const { return hudW_; }
    int hudHeight() const { return hudH_; }
    const std::string& hudTargetState() const { return hudTargetState_; }
    const std::string& layerState() const { return layerState_; }

    // Parse `hud:<W>x<H>` from cluster-render's `hello` `targets` string (e.g. `map:1088x480,panel:1920x720,hud:800x480`,
    // F-Series HUD `hud:480x240`, or iDrive 8 `map:874x749,hud:353x203,...`). Returns false if `hud` is absent or invalid.
    static bool parseHudTargetSize(const std::string& targets, int& outW, int& outH);

    void closeSocket();
    void forceReconnect();

private:
    bool tryConnect(int64_t nowMs);
    void readIncoming();
    void handleJsonEvent(const std::string& json);
    bool sendRaw(const void* data, size_t len);
    bool sendJson(const std::string& jsonBody);
    bool sendFrameRect(uint32_t ref, uint64_t frameId, int rx, int ry, int rw, int rh,
                       const uint8_t* fullRgba, int fullW);
    bool sendWholeFrame(uint32_t ref, uint64_t frameId, const uint8_t* fullRgba, int fullW, int fullH);

    std::string socketPath_;
    std::string appId_;
    int fd_ = -1;
    bool ready_ = false;
    bool layerCreated_ = false;
    bool lastVisible_ = false;
    bool lastYield_ = true;
    bool needFullUpload_ = true;
    int layerW_ = 0;
    int layerH_ = 0;
    int hudW_ = 800;
    int hudH_ = 480;
    std::string backend_ = "id7";
    uint64_t frameSeq_ = 1;
    int64_t lastConnectAttemptMs_ = 0;

    std::vector<uint8_t> inBuf_;
    std::vector<uint8_t> outPkt_;
    std::vector<uint8_t> prevCanvas_;
    std::string hudTargetState_ = "disconnected";
    std::string layerState_ = "idle";
};

} // namespace amap_hud
