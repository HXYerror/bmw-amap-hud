#pragma once
// Clean RGBA8 HUD renderer for BMW iDrive 7 HUD slot 0x323 (800x480 canvas).
// Black (#000000, alpha=0) is optically transparent on the BMW windshield projector!
//
// Safe windshield projection window on G20/G22/G80/G05 800x480 HUD canvas:
//   Visible optical box: x: 160..616 (width 456), y: 100..378 (height 278)
//   - When CarPlay Amap navigation is active, BMW's native HUD speedometer ("0 km/h")
//     automatically yields to the bottom-left (x: 175..320, y: 305..372)!
//   - Top-left  (x: 164..376, y: 110..238): Our Traffic Light Countdown + Speed Camera Alert!
//   - Right zone(x: 386..610, y: 110..330): Our Enhanced Turn Card + Amap Multi-Lane Bar + Future Junction View!

#include "hud_tracker.h"
#include <cstdint>
#include <string>
#include <vector>

namespace amap_hud {

struct TurnGuidanceData {
    bool active = false;
    // If `maneuverCardRgba` is non-empty, we composite Amap's crisp pre-matted turn-arrow + distance + road name
    // directly from the top-left dark turn card (`x: 175..785, y: 32..212`) + Amap's multi-lane bar below!
    int cardW = 0;
    int cardH = 0;
    std::vector<uint8_t> cardRgba; // Matted onto #000000 transparent background
};

struct HudLayoutConfig {
    int canvasW = 800;
    int canvasH = 480;
    bool isIdrive8 = false; // `backend == "id8"` (`353x203` HUD canvas entirely above native speed bar)
    int offsetX = 0; // User fine-tune offset (-180 .. +180)
    int offsetY = 0; // User fine-tune offset (-120 .. +120)
    bool showTurnAndLanes = true;
    bool showTrafficLight = true;
    bool showSpeedCamera = true;
    bool showOverspeedFlash = true;
    bool showTachAndGear = true;
    bool showPedals = true;
    bool showTemps = true;
};

class HudCanvasRenderer {
public:
    // Extract pre-matted turn maneuver header compartment (arrow + distance + 1/2-line road name + exit badge)
    // using the exact compartment geometry already segmented by `AmapVisionDetector::analyzeRGBA` (or standalone fallback).
    static TurnGuidanceData extractTurnCardFromAmap(
        const uint8_t* rgba1920,
        int w,
        int h,
        SceneMode mode,
        const FramePerception* rawPerception = nullptr
    );

    // Render RGBA8 HUD buffer at `cfg.canvasW x cfg.canvasH` (`800x480` standard iDrive 7 HUD,
    // `480x240` F40/F44 combiner HUD, or `353x203` iDrive 8 HUD) ready for `cluster-render`!
    static void renderHud800x480(
        const HudDisplayState& state,
        const TurnGuidanceData& turnData,
        const HudLayoutConfig& cfg,
        std::vector<uint8_t>& outRgba
    );
};

} // namespace amap_hud
