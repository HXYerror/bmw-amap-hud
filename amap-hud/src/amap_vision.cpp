#include "amap_vision.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace amap_hud {
namespace {

struct Pixel {
    uint8_t r, g, b, a;
};

inline Pixel getPx(const uint8_t* rgba, int width, int x, int y) {
    x = std::clamp(x, 0, width - 1);
    y = std::clamp(y, 0, AmapFixedLayout::kCanvasH - 1);
    const uint8_t* p = rgba + ((size_t)y * width + x) * 4;
    return {p[0], p[1], p[2], p[3]};
}

inline int lumOf(Pixel p) {
    return (p.r * 77 + p.g * 150 + p.b * 29) >> 8;
}

inline bool isDarkNavyCard(Pixel p) {
    // Unifies VAAPI studio-range JPEG (`R ~ 16..34`) and raw Weston full-range DRM (`R ~ 0..22`,
    // including ultra-dark full-range night cards `(0, 1..4, 2..16)` & lane tray `(0, 3..5, 8..11)`)!
    if (p.r <= 6 && p.g <= 10 && p.b >= 2 && p.b <= 16 && (int)p.b >= (int)p.r + 1) {
        return true;
    }
    return p.r <= 58 &&
           p.g <= 72 &&
           p.b >= 6 && p.b <= 98 &&
           (int)p.b >= (int)p.r + 4;
}

inline bool isLightTurnCard(Pixel p) {
    int mx = std::max({p.r, p.g, p.b});
    int mn = std::min({p.r, p.g, p.b});
    return mn >= 176 && (mx - mn) <= 32;
}

inline bool isSplitLightCardBg(Pixel p) {
    // Daytime CarPlay split-screen frosted turn card + grey lane tray (wallpaper-agnostic!):
    // Covers cool pearl-white (`242,244,248`), warm champagne (`216,202,191`), AND saturated iOS daytime wallpapers
    // (sky-blue `175,205,238`, coral `236,192,178`, mint/teal `172,218,212`, lavender `198,185,236`, slate `152,158,168`)!
    int mx = std::max({p.r, p.g, p.b});
    int mn = std::min({p.r, p.g, p.b});
    return lumOf(p) >= 145 && mn >= 115 && (mx - mn) <= 85;
}

inline bool isSplitDarkCardBg(Pixel p) {
    // Nighttime CarPlay split-screen frosted turn card + translucent lane tray (wallpaper-agnostic!):
    // Covers dark navy (`24,32,46`), pure black / charcoal (`14..72`), purple-blue (`40..98, 44..104, 58..134`),
    // AND warm amber / red / teal / green iOS 18/26 frosted night wallpapers (`lum <= 118, sat <= 68`)!
    int mx = std::max({p.r, p.g, p.b});
    int mn = std::min({p.r, p.g, p.b});
    return isDarkNavyCard(p) || (mx <= 76 && (mx - mn) <= 24) ||
           (lumOf(p) <= 118 && p.r <= 136 && p.g <= 136 && p.b <= 152 && (mx - mn) <= 68);
}

// Dark translucent traffic-light capsule background with explicit Day / Night dual-branch palette:
//   - Day branch (`theme == MapTheme::Day`): translucent slate/navy pill over bright map (`lum = 16..84`, `B >= R`),
//   - Night branch (`theme == MapTheme::Night`): deep navy/black pill (`lum = 3..68` in raw full-range or studio-range JPEG),
//     preventing bright night urban road roofs (`lum = 72..84`) from merging into open-sky capsules!
inline bool isCapsuleDarkBg(Pixel p, MapTheme theme = MapTheme::Unknown) {
    int lum = lumOf(p);
    int maxLum = (theme == MapTheme::Night) ? 70 : 84;
    int minLum = (theme == MapTheme::Day)   ? 12 : 3;
    if (lum < minLum || lum > maxLum) return false;
    // Exclude saturated pure red/green/yellow bulb pixels themselves
    if ((int)p.r - std::max(p.g, p.b) >= 65) return false;
    if ((int)p.g - p.r >= 55) return false;
    return true;
}

// Fast (< 3 us) deterministic Day vs Night visual theme classifier for CarPlay Amap:
// Combines CarPlay's frosted left dock median luminance (`x = 24, 120`, `y = 120..620` -> Day `180..235` vs Night `0..73`)
// with open 3D map P75 luminance (`x = 1040..1720, y = 80..560` -> Day `190..225` vs Night `24..115`).
MapTheme classifyMapTheme(const uint8_t* rgba, int w, int h, int mapX0 = 1040, int mapX1 = 1680) {
    if (w < AmapFixedLayout::kCanvasW || h < AmapFixedLayout::kCanvasH) return MapTheme::Unknown;
    int dockLums[22];
    int dn = 0;
    for (int y = 120; y <= 620; y += 50) {
        dockLums[dn++] = lumOf(getPx(rgba, w, 24, y));
        dockLums[dn++] = lumOf(getPx(rgba, w, 120, y));
    }
    std::nth_element(dockLums, dockLums + dn / 2, dockLums + dn);
    int dockMed = dockLums[dn / 2];

    int mapLums[64];
    int mn = 0;
    int stepX = std::max(80, (mapX1 - mapX0) / 4);
    for (int y = 80; y <= 560; y += 60) {
        for (int x = mapX0; x <= mapX1 && mn < 64; x += stepX) {
            mapLums[mn++] = lumOf(getPx(rgba, w, x, y));
        }
    }
    if (mn == 0) return (dockMed >= 125) ? MapTheme::Day : MapTheme::Night;
    int p75Idx = (mn * 3) / 4;
    std::nth_element(mapLums, mapLums + p75Idx, mapLums + mn);
    int mapP75 = mapLums[p75Idx];

    if (dockMed >= 125 || mapP75 >= 140) return MapTheme::Day;
    return MapTheme::Night;
}

// Authoritative deterministic geometry mask for ALL fixed-position UI chrome on `1920x720` CarPlay Amap!
// Prevents map-zone detectors (`detectTrafficLights`, `detectSpeedLimitAlerts`) from ever touching fixed HUD/CarPlay UI widgets:
//   1) Left CarPlay system dock (`x <= 156, y = 0..720`)
//   2) Top-left Turn / Lane / Junction card (`AmapNavigating`: `x <= 818 && y <= turnCardBottomY + 12`)
//   3) Bottom-left Service-Area pills + Frosted ETA card + Amap logo (`AmapNavigating`: `x <= 622 && y >= 458`, `x <= 910 && y >= 654`)
//   4) Fixed `(904, 96)` Speedometer Ball (`AmapNavigating`: `x = 830..998, y <= 168`)
//   5) Fixed Vertical `区间车速` Capsule (`AmapNavigating` when active: `x = 836..974, y = 165..388`)
//   6) Fixed Bottom-Center Road-Name + Road-Limit Bar `[(120) 高速路段]` (`AmapNavigating`: `y >= 634`)
//   7) Fixed Right-Side Control Bar: Route Traffic Progress Bar `光柱条` + `3D车道级` + `全览` buttons (`x >= 1790`)
//   8) Top-left Cruise speed pill (`AmapCruise`: `x <= 680 && y <= 118`)
inline bool isInsideFixedAmapUiChrome(int x, int y, SceneMode mode, int turnCardBottomY, bool intervalCapsuleActive = false,
                                      bool isCompact123 = false, bool isSplitNav = false, int splitMapMaxX = 0) {
    int leftDockMax = isCompact123 ? 122 : AmapFixedLayout::kLeftDockMaxX;
    if (x <= leftDockMax) return true;
    if (isSplitNav) {
        int mapLimitX = (splitMapMaxX > 800) ? (splitMapMaxX - 52) : 1134;
        if (x >= mapLimitX) return true;               // Strictly shield right route-progress bar + right-side turn & music cards!
        if (x <= 315 && y <= 185) return true;         // Top-left speed ball (`-- km/h`) in split map
        if (x <= 310 && y >= 545) return true;         // Bottom-left Amap watermark (12.3" & 10.25")
        if (y >= 612) return true;                     // Bottom ETA bar in split map
        return false;
    }
    if (x >= AmapFixedLayout::kRightToolbarMinX) return true;
    if (mode == SceneMode::AmapNavigating) {
        int cardMaxX = isCompact123 ? 684 : (AmapFixedLayout::kNavCardMaxX + 10);
        if (x <= cardMaxX && y <= turnCardBottomY + 12) return true;
        int blMaxX = isCompact123 ? 560 : AmapFixedLayout::kBottomLeftOverlayMaxX;
        if (x <= blMaxX && y >= AmapFixedLayout::kBottomLeftOverlayMinY) return true;
        if (x <= (isCompact123 ? 760 : 910) && y >= 654) return true;
        int sbX0 = isCompact123 ? 692 : AmapFixedLayout::kSpeedBallBoxX0;
        int sbX1 = isCompact123 ? 866 : AmapFixedLayout::kSpeedBallBoxX1;
        if (x >= sbX0 && x <= sbX1 && y <= AmapFixedLayout::kSpeedBallBoxY1 + (isCompact123 ? 4 : 0)) return true;
        if (intervalCapsuleActive) {
            int ivX0 = isCompact123 ? 704 : AmapFixedLayout::kIntervalBoxX0;
            int ivX1 = isCompact123 ? 842 : AmapFixedLayout::kIntervalBoxX1;
            if (x >= ivX0 && x <= ivX1 &&
                y >= AmapFixedLayout::kIntervalBoxY0 && y <= AmapFixedLayout::kIntervalBoxY1) return true;
        }
        if (y >= AmapFixedLayout::kBottomRoadBarMinY) return true;
    } else if (mode == SceneMode::AmapCruise) {
        if (x <= 685 && y <= 182) return true; // Top-left Cruise speed circle `(230, 98)` + optional blue Cruise lane bar `[295..665, 44..136]`
        if (x >= 1840 && y <= 76) return true; // Top-right Cruise Eagle-Eye shield icon `[1855..1895, 30..64]`
    }
    return false;
}

inline LightColor classifyBulbOuterPixel(Pixel p) {
    // Check BOTH classic red AND daytime dark-crimson stopline rim (`RGB ~ 97..145, 9..36, 18..43` in `S1#266`),
    // while in Navigating mode `detectTrafficLights` keeps `minX` strictly outside capsule digit glow!
    if ((p.r >= 122 && p.g <= 65 && p.b <= 72 && (int)p.r - std::max(p.g, p.b) >= 82) ||
        (p.r >= 98 && p.g <= 52 && p.b <= 72 && (int)p.r - (int)p.g >= 52 && (int)p.r - (int)p.b >= 34)) {
        return LightColor::Red;
    }
    if (p.g >= 152 && p.r <= 68 && p.b >= 56 && p.b <= 175 &&
        (int)p.g - p.r >= 88 && (int)p.g - (int)p.b >= 44) {
        return LightColor::Green;
    }
    // Genuine Amap yellow traffic-light bulbs are warm amber-orange (`R - G >= 42`, e.g. `(184,105,18)`..`(235,175,48)`),
    // whereas Amap's 3D golden waiting-area / congestion lane shading (`(193,168,22)`, `R - G ~ 20..28` in `s012525 f308`
    // and `s094036 f434..456, f1151, f1157`) is lemon-yellow! Requiring `R - G >= 42` eliminates 100% of golden lane FPs!
    if (p.r >= 170 && p.g >= 95 && p.g <= 200 && p.b <= 72 &&
        (int)p.r - (int)p.g >= 42 && (int)p.r - p.b >= 115) {
        return LightColor::Yellow;
    }
    return LightColor::None;
}

inline bool matchesBulbTintedInterior(Pixel p, LightColor col) {
    switch (col) {
        case LightColor::Red:
            return p.r >= 84 && p.g <= 58 && p.b <= 74 && (int)p.r - (int)p.g >= 44 && (int)p.r - (int)p.b >= 28;
        case LightColor::Green:
            return p.g >= 80 && p.r <= 62 && (int)p.g - p.r >= 44 && (int)p.g - (int)p.b >= 24;
        case LightColor::Yellow:
            return p.r >= 130 && p.g >= 70 && p.b <= 55 &&
                   (int)p.r - (int)p.g >= 34 && (int)p.r - p.b >= 90;
        default:
            return false;
    }
}

bool hasAmapWatermarkLogo(const uint8_t* rgba, int w, int x0, int y0, int x1, int y1) {
    int bluePlane = 0;
    int whiteBg = 0;
    int minBx = 9999, maxBx = -1, minBy = 9999, maxBy = -1;
    for (int y = y0; y <= y1; y += 2) {
        for (int x = x0; x <= x1; x += 2) {
            Pixel p = getPx(rgba, w, x, y);
            if (p.b >= 195 && p.r <= 95 && p.g >= 105 && (int)p.b - p.r >= 105) {
                bluePlane++;
                if (x < minBx) minBx = x;
                if (x > maxBx) maxBx = x;
                if (y < minBy) minBy = y;
                if (y > maxBy) maxBy = y;
            } else if (p.r >= 205 && p.g >= 205 && p.b >= 205) {
                whiteBg++;
            }
        }
    }
    int bw = maxBx - minBx;
    int bh = maxBy - minBy;
    return bluePlane >= 15 && bluePlane <= 130 && whiteBg >= 10 &&
           bw >= 7 && bw <= 34 && bh >= 9 && bh <= 34;
}

bool hasCarPlayLeftDock(const uint8_t* rgba, int w, int h) {
    if (w < 1920 || h < 720) return false;

    // 1) Verify CarPlay's frosted-glass left dock:
    //    - 10.25" G20/G22 dock spans `x: 8..154` (sample `x=16` & `x=128`)
    //    - 12.3" 6GT/G30/G08/X5 dock spans `x: 6..118` (sample `x=16` & `x=104`)
    int frosted1025 = 0, frosted123 = 0;
    int darkDock1025 = 0, darkDock123 = 0;
    for (int y = 80; y <= 656; y += 16) {
        Pixel p1 = getPx(rgba, w, 16, y);
        Pixel p2 = getPx(rgba, w, 128, y);
        Pixel p3 = getPx(rgba, w, 104, y);
        int l1 = lumOf(p1), l2 = lumOf(p2), l3 = lumOf(p3);
        int wid1 = std::abs((int)p1.r - (int)p1.b);
        int wid2 = std::abs((int)p2.r - (int)p2.b);
        int wid3 = std::abs((int)p3.r - (int)p3.b);
        if (l1 >= 20 && l1 <= 250 && l2 >= 20 && l2 <= 250 &&
            std::abs(l1 - l2) <= 42 && wid1 <= 88 && wid2 <= 88) {
            frosted1025++;
        }
        if (l1 >= 20 && l1 <= 250 && l3 >= 20 && l3 <= 250 &&
            std::abs(l1 - l3) <= 42 && wid1 <= 88 && wid3 <= 88) {
            frosted123++;
        }
        // Pure-black CarPlay night wallpaper (`dock lum ~ 10..24`):
        if (l1 >= 10 && l1 <= 250 && l2 >= 10 && l2 <= 250 &&
            std::abs(l1 - l2) <= 36 && wid1 <= 88 && wid2 <= 88) {
            darkDock1025++;
        }
        if (l1 >= 10 && l1 <= 250 && l3 >= 10 && l3 <= 250 &&
            std::abs(l1 - l3) <= 36 && wid1 <= 88 && wid3 <= 88) {
            darkDock123++;
        }
    }

    // 2) Reject BMW native iDrive / 360 camera / parking screens ONLY when genuinely BMW native UI:
    //    BMW native screens have a pitch-black top status bar across `y = 18` (`lum <= 18`), NO CarPlay left pill dock seam
    //    at `x = 154..158` (10.25") or `x = 118..124` (12.3"), and NO CarPlay clock/status glyphs inside `[20..116, 30..76]`.
    //    NEVER veto based on top-right map brightness or colorful app icon saturation!
    auto verifyDarkCarPlayDock = [&]() -> bool {
        int cpClockInk = 0, cpDockIconInk = 0, cpDockSeam = 0;
        for (int y = 30; y <= 78; y += 3) {
            for (int x = 20; x <= 116; x += 4) {
                if (lumOf(getPx(rgba, w, x, y)) >= 155) cpClockInk++;
            }
        }
        for (int y = 195; y <= 515; y += 8) {
            for (int x = 26; x <= 106; x += 8) {
                Pixel p = getPx(rgba, w, x, y);
                int mx = std::max({p.r, p.g, p.b});
                int sat = mx - std::min({p.r, p.g, p.b});
                if ((sat >= 50 && mx >= 120) || mx >= 185) cpDockIconInk++;
            }
        }
        for (int y = 96; y <= 624; y += 24) {
            int d1025 = std::abs(lumOf(getPx(rgba, w, 146, y)) - lumOf(getPx(rgba, w, 162, y)));
            int d123  = std::abs(lumOf(getPx(rgba, w, 112, y)) - lumOf(getPx(rgba, w, 128, y)));
            if (d1025 >= 8 || d123 >= 8) cpDockSeam++;
        }
        return (darkDock1025 >= 20 || darkDock123 >= 20 || frosted1025 >= 18 || frosted123 >= 18) &&
               (cpClockInk >= 8 || cpDockSeam >= 8) && cpDockIconInk >= 8;
    };

    int bmwTopBlack = 0;
    for (int x = 200; x <= 1600; x += 50) {
        if (lumOf(getPx(rgba, w, x, 18)) <= 18) bmwTopBlack++;
    }
    if (bmwTopBlack >= 24) {
        return verifyDarkCarPlayDock();
    }

    // IMPORTANT: Even when `bmwTopBlack < 24` (e.g. CarPlay turn card or dusk/night map sky has `lum = 20..38`),
    // CarPlay's pure-black night wallpaper dock has `lum = 12..19 < 20`, so `frosted1025` is 0 while `darkDock1025 >= 22`!
    // Always accept `darkDock1025` / `darkDock123` when `verifyDarkCarPlayDock()` confirms CarPlay's clock + app icons!
    if (frosted1025 >= 22 || frosted123 >= 22) return true;
    if (darkDock1025 >= 20 || darkDock123 >= 20) return verifyDarkCarPlayDock();
    return false;
}

struct DetectedSceneMeta {
    bool navTopButtonsOpen = false;
    int turnCardTopY = 0;
    int turnCardBottomY = 0;
    int turnCardLeftX = 0;
    int turnCardRightX = 0;
    bool turnCardDarkInk = false;
    bool isCompact123 = false;
    bool isSplitScreenNav = false;
    int splitMapMaxX = 0;
    bool splitHasSubLane = false;
    int splitLaneTopY = 0;
    int splitLaneBotY = 0;
};

// Reject Amap CarPlay split-screen idle Quick-Destination card ("未设置家 / 未设置公司", "回家 / 公司", "在家附近 / 公司"):
// Orange home circle on left + blue company circle on right across BOTH 12.3" (`tileX0=1324`) and 10.25" (`tileX0=1202`)!
bool isSplitQuickDestTile(const uint8_t* rgba, int w, int h, int tileX0) {
    int orangeCnt = 0, orangeTot = 0;
    int blueCnt = 0, blueTot = 0;
    int ox0 = tileX0 + 95, ox1 = std::min(w - 1, tileX0 + 275);
    int bx0 = tileX0 + 315, bx1 = std::min(w - 1, tileX0 + 545);
    for (int y = 40; y <= std::min(h - 1, 230); y += 3) {
        for (int x = ox0; x <= ox1; x += 3) {
            Pixel p = getPx(rgba, w, x, y);
            orangeTot++;
            if (p.r > 180 && p.g > 70 && p.g < 192 && p.b < 98 && (int)p.r - (int)p.b > 100) orangeCnt++;
        }
        for (int x = bx0; x <= bx1; x += 3) {
            Pixel p = getPx(rgba, w, x, y);
            blueTot++;
            if (p.b > 170 && p.r < 105 && p.g > 60 && (int)p.b - (int)p.r > 85) blueCnt++;
        }
    }
    return orangeTot > 0 && blueTot > 0 &&
           (orangeCnt * 100 >= orangeTot * 4) &&
           (blueCnt * 100 >= blueTot * 4);
}

// Analyze ONLY Tile B (the isolated Top-Right Turn Card `[tileX0..tileX1, topY..botY]`) once Stage 0 has confirmed
// CarPlay Split-Screen Dashboard! Bottom-right lyrics/music (`y >= 362`) is NEVER touched!
bool analyzeIsolatedSplitTurnCardTile(
    const uint8_t* rgba,
    int w,
    int h,
    const AmapVisionDetector::SplitDashboardTiles& tiles,
    DetectedSceneMeta& meta
) {
    const int tileX0 = tiles.topCardX0;
    const int tileX1 = tiles.topCardX1;

    // 1) Strictly reject Quick-Destination idle card ("未设置家 / 未设置公司" / "回家 / 公司" / "在家附近 / 公司")
    if (isSplitQuickDestTile(rgba, w, h, tileX0)) return false;

    auto pxDiff = [&](int x1, int y1, int x2, int y2) -> int {
        Pixel a = getPx(rgba, w, x1, y1);
        Pixel b = getPx(rgba, w, x2, y2);
        return std::abs((int)a.r - (int)b.r) + std::abs((int)a.g - (int)b.g) + std::abs((int)a.b - (int)b.b);
    };

    // 2) Compute per-column local frosted background luminance (`colBg[x]`) from clean card margins (`y = 28..38` & `274..332`),
    //    covers ANY CarPlay wallpaper tint (warm champagne, pearl-white, dark obsidian, indigo, teal, or medium-grey sunset blur!):
    int lightBgVotes = 0, darkBgVotes = 0, bgSamples = 0, lumSum = 0;
    for (int y : {30, 38, 52}) {
        for (int x = tileX0 + 135; x <= tileX1 - 36; x += 16) {
            Pixel p = getPx(rgba, w, x, y);
            bgSamples++;
            lumSum += lumOf(p);
            if (isSplitLightCardBg(p)) lightBgVotes++;
            else if (isSplitDarkCardBg(p)) darkBgVotes++;
        }
    }
    const int avgTopLum = (bgSamples > 0) ? (lumSum / bgSamples) : 0;
    bool darkInk = (bgSamples > 0 && lightBgVotes * 100 >= bgSamples * 48);
    if (!darkInk && (bgSamples == 0 || darkBgVotes * 100 < bgSamples * 45)) {
        // Wallpaper-agnostic luminance fallback: any bright frosted card (`avgTopLum >= 145`) uses dark glyphs (`darkInk = true`),
        // and any dark frosted card (`avgTopLum <= 130`) uses white glyphs (`darkInk = false`) — verified downstream by arrow + distance + text checks!
        if (avgTopLum >= 145) {
            darkInk = true;
        } else if (avgTopLum <= 130 && bgSamples > 0) {
            darkInk = false;
        } else {
            return false;
        }
    }

    int colBg[760] = {};
    const int spanW = std::min(758, tileX1 - tileX0 + 1);
    for (int i = 0; i < spanW; ++i) {
        int x = tileX0 + i;
        int l1 = lumOf(getPx(rgba, w, x, 30));
        int l2 = lumOf(getPx(rgba, w, x, 36));
        colBg[i] = darkInk ? std::max(l1, l2) : std::min(l1, l2);
    }

    auto isInkAt = [&](int x, int y) -> bool {
        Pixel p = getPx(rgba, w, x, y);
        int idx = std::clamp(x - tileX0, 0, spanW - 1);
        int bgL = colBg[idx];
        int lum = lumOf(p);
        if (darkInk) {
            return (bgL - lum >= 58) && std::max({p.r, p.g, p.b}) <= 142;
        } else {
            int sat = std::max({p.r, p.g, p.b}) - std::min({p.r, p.g, p.b});
            return (lum - bgL >= 68) && lum >= 145 && sat <= 72;
        }
    };
    auto isGreenExit = [&](Pixel p) -> bool {
        if (darkInk) {
            // On daytime cards, highway exit badges (`出口 27`) are saturated green with dark red (`R <= 90, G - R >= 52`),
            // never pale mint/teal frosted background (`172, 218, 212`)!
            return p.g >= 115 && p.r <= 95 && (int)p.g - (int)p.r >= 52 && (int)p.g >= (int)p.b + 12;
        }
        return p.g >= 95 && (int)p.g - (int)p.r >= 38 && (int)p.g >= (int)p.b - 12;
    };

    // 3) Reject non-navigation tiles (calendar / weather / blank card):
    //    Note: When NO lane tray is present (`12米 请行驶到出入口` in `f0010`/`f0050`, or `567米 进入 创苑路` in `f0755`),
    //    CarPlay vertically centers the maneuver arrow + distance + road name (`y = 112..252` instead of `y = 66..207`),
    //    so `topBand` MUST cover `y = 26..178` (`12米` sits at `y = 126..174`!) and `lowerBand` covers `y = 165..268`!
    int arrowHits = 0, arrowTot = 0;
    for (int y = 26; y <= 256; y += 3) {
        for (int x = tileX0 + 18; x <= tileX0 + 178; x += 3) {
            arrowTot++;
            if (isInkAt(x, y)) arrowHits++;
        }
    }
    float arrowRatio = arrowTot > 0 ? (float)arrowHits / (float)arrowTot : 0.0f;
    if (arrowRatio < 0.014f || arrowRatio > 0.56f) return false;

    int textHits = 0, textTot = 0;
    for (int y = 28; y <= 262; y += 3) {
        for (int x = tileX0 + 112; x <= std::min(tileX1 - 24, tileX0 + 540); x += 3) {
            textTot++;
            Pixel p = getPx(rgba, w, x, y);
            if (isInkAt(x, y) || isGreenExit(p)) textHits++;
        }
    }
    float textRatio = textTot > 0 ? (float)textHits / (float)textTot : 0.0f;
    if (textRatio < 0.012f || textRatio > 0.45f) return false;

    int sharpEdges = 0;
    for (int y = 32; y <= 264; y += 4) {
        for (int x = tileX0 + 20; x <= tileX1 - 24; x += 4) {
            if (pxDiff(x, y, x + 3, y) > 78) sharpEdges++;
        }
    }
    if (sharpEdges < 40) return false;

    int upperDistanceInk = 0, lowerRoadInk = 0;
    for (int y = 28; y <= 178; y += 3) {
        for (int x = tileX0 + 112; x <= std::min(tileX1 - 24, tileX0 + 540); x += 3) {
            if (isInkAt(x, y)) upperDistanceInk++;
        }
    }
    for (int y = 158; y <= 268; y += 3) {
        for (int x = tileX0 + 18; x <= std::min(tileX1 - 24, tileX0 + 540); x += 3) {
            Pixel p = getPx(rgba, w, x, y);
            if (isInkAt(x, y) || isGreenExit(p)) lowerRoadInk++;
        }
    }
    if (upperDistanceInk < 16 || lowerRoadInk < 18) return false;

    // 4) Segment Header vs Optional Bottom Lane Tray strictly inside Tile B (`y <= 346`):
    int hdrTopY = 20;
    int hdrBotY = 268;
    bool hasSubLane = false;
    int laneTop = 0, laneBot = 0;

    // First check for the crisp full-width horizontal lane-tray background step around `y = 258..274` (`26/26` columns on real CarPlay!)
    int traySeamY = -1;
    for (int y = 250; y <= 278; ++y) {
        int stepCols = 0, totCols = 0;
        for (int sx = tileX0 + 48; sx <= tileX1 - 48; sx += 28) {
            totCols++;
            int lAbove = lumOf(getPx(rgba, w, sx, y - 4));
            int lBelow = lumOf(getPx(rgba, w, sx, y + 4));
            if (darkInk ? (lAbove - lBelow >= 11) : (std::abs(lAbove - lBelow) >= 8)) {
                stepCols++;
            }
        }
        if (totCols > 0 && stepCols * 100 >= totCols * 65) {
            traySeamY = y;
            break;
        }
    }

    int rowInk[352] = {};
    for (int y = 20; y <= 346; ++y) {
        int c = 0;
        for (int x = tileX0 + 18; x <= tileX1 - 18; x += 2) {
            int trayBgL = (traySeamY > 0 && y >= traySeamY + 2)
                ? lumOf(getPx(rgba, w, tileX0 + 24, std::min(344, y)))
                : colBg[std::clamp(x - tileX0, 0, spanW - 1)];
            Pixel p = getPx(rgba, w, x, y);
            int lum = lumOf(p);
            bool ink = darkInk ? (trayBgL - lum >= 36 && std::max({p.r, p.g, p.b}) <= 160)
                               : (lum - trayBgL >= 36 && lum >= 110);
            if (ink || (y < 260 && isGreenExit(p))) c++;
        }
        rowInk[y] = c;
    }

    int gapStart = -1, gapLen = 0, bestGapY = -1;
    for (int y = 185; y <= 290; ++y) {
        if (rowInk[y] <= 2) {
            if (gapStart < 0) gapStart = y;
            gapLen++;
            if (gapLen >= 8) bestGapY = gapStart + gapLen / 2;
        } else {
            gapStart = -1;
            gapLen = 0;
        }
    }

    if (traySeamY > 0 || bestGapY > 0) {
        int searchY0 = (traySeamY > 0) ? (traySeamY + 3) : (bestGapY + 4);
        int subY0 = -1, subY1 = -1, subMinX = tileX1, subMaxX = tileX0;
        int trayRefBgL = lumOf(getPx(rgba, w, tileX0 + 24, std::min(340, searchY0 + 18)));
        for (int y = searchY0; y <= 342; ++y) {
            if (rowInk[y] >= 3) {
                if (subY0 < 0) subY0 = y;
                subY1 = y;
                for (int x = tileX0 + 40; x <= tileX1 - 40; x += 2) {
                    int lum = lumOf(getPx(rgba, w, x, y));
                    bool lInk = darkInk ? (trayRefBgL - lum >= 32) : (lum - trayRefBgL >= 28);
                    if (lInk) {
                        subMinX = std::min(subMinX, x);
                        subMaxX = std::max(subMaxX, x);
                    }
                }
            }
        }
        int subW = (subMaxX > subMinX) ? (subMaxX - subMinX + 1) : 0;
        int subH = (subY1 > subY0) ? (subY1 - subY0 + 1) : 0;
        int subCx = (subMinX + subMaxX) / 2;
        int cardCx = (tileX0 + tileX1) / 2;
        if (subH >= 20 && subH <= 76 && subW >= 18 && subW <= 520 && std::abs(subCx - cardCx) <= 115) {
            int seamY = (traySeamY > 0) ? traySeamY : std::max(bestGapY + 2, subY0 - 8);
            hdrBotY = seamY - 2;
            hasSubLane = true;
            laneTop = seamY;
            laneBot = std::min(346, std::max(subY1 + 8, seamY + 72));
        } else if (bestGapY >= 245) {
            hdrBotY = std::min(276, bestGapY + 4);
        }
    }

    meta.isSplitScreenNav = true;
    meta.isCompact123 = tiles.isCompact123;
    meta.splitMapMaxX = tiles.mapX1;
    meta.turnCardLeftX = tileX0;
    meta.turnCardRightX = tileX1;
    meta.turnCardTopY = hdrTopY;
    meta.turnCardBottomY = hasSubLane ? laneBot : hdrBotY;
    meta.turnCardDarkInk = darkInk;
    meta.splitHasSubLane = hasSubLane;
    meta.splitLaneTopY = laneTop;
    meta.splitLaneBotY = laneBot;
    return true;
}

bool detectSplitScreenTurnCard(const uint8_t* rgba, int w, int h, DetectedSceneMeta& meta) {
    if (w != 1920 || h != 720) return false;
    AmapVisionDetector::SplitDashboardTiles tiles{};
    if (!AmapVisionDetector::detectCarPlaySplitDashboardLayout(rgba, tiles)) return false;
    return analyzeIsolatedSplitTurnCardTile(rgba, w, h, tiles, meta);
}

} // namespace

// =========================================================================
// STAGE 0 ROUTER: Distinguish CarPlay Split-Screen Dashboard vs Fullscreen
// =========================================================================
bool AmapVisionDetector::detectCarPlaySplitDashboardLayout(const uint8_t* rgba1920, SplitDashboardTiles& outTiles) {
    constexpr int w = AmapFixedLayout::kCanvasW;
    constexpr int h = AmapFixedLayout::kCanvasH;
    if (!rgba1920 || !hasCarPlayLeftDock(rgba1920, w, h)) return false;

    // 1) Fast Fullscreen-Only Guards (< 2 us):
    //    Fullscreen Amap navigation ALWAYS places its watermark at `825..878, 656..696` (10.25") or `676..738, 656..700` (12.3")!
    //    (In CarPlay Split-Screen Dashboard, the Amap watermark sits at bottom-left `145..295, 555..696`, NEVER at `676..878`!)
    if (hasAmapWatermarkLogo(rgba1920, w, 825, 656, 878, 696) ||
        hasAmapWatermarkLogo(rgba1920, w, 676, 656, 738, 700)) {
        return false;
    }
    //    Fullscreen Amap Cruise ALWAYS places the blue Eagle-Eye shield icon at top-right `1850..1900, 28..64`
    //    AND 4 circular tool buttons down `x = 1805..1905` (`3D车道级` at `y = 256`, `+` at `y = 530`, `-` at `y = 668`),
    //    which NEVER exist inside CarPlay Split-Screen's top-right Turn Card or bottom-right Music Card!
    {
        int topRightBlueShield = 0, dayCruisePills = 0, dayCruiseDarkChars = 0;
        for (int y = 28; y <= 64; y += 3) {
            for (int x = 1852; x <= 1898; x += 3) {
                Pixel bp = getPx(rgba1920, w, x, y);
                if (bp.b >= 145 && bp.r <= 90 && (int)bp.b - bp.r >= 65) topRightBlueShield++;
            }
        }
        if (topRightBlueShield >= 18) return false;
        // Also guard classic Fullscreen Daytime Cruise (`[退出巡航]` `[已静音]` + `[停车推荐]` at `x = 1720..1885, y = 28..94`):
        for (int y = 28; y <= 94; y += 4) {
            for (int x = 1720; x <= 1885; x += 4) {
                Pixel p = getPx(rgba1920, w, x, y);
                int lum = lumOf(p);
                if (lum >= 200 && std::abs((int)p.r - p.b) <= 36) dayCruisePills++;
                else if (lum <= 85) dayCruiseDarkChars++;
            }
        }
        if (dayCruisePills >= 260 && dayCruiseDarkChars >= 95 && dayCruiseDarkChars <= 260 &&
            hasAmapWatermarkLogo(rgba1920, w, 160, 656, 215, 696)) {
            return false;
        }
    }

    auto pxDiff = [&](int x1, int y1, int x2, int y2) -> int {
        Pixel a = getPx(rgba1920, w, x1, y1);
        Pixel b = getPx(rgba1920, w, x2, y2);
        return std::abs((int)a.r - (int)b.r) + std::abs((int)a.g - (int)b.g) + std::abs((int)a.b - (int)b.b);
    };

    // 2) Probe the two CarPlay Split-Screen Dashboard layouts:
    //    - 10.25" (G20/G22/G30): Left Map `[156..1185]`, Vertical Gutter `x=1191`, Right Stack `[1200..1902]`
    //    - 12.3"  (6GT/5er/X5) : Left Map `[124..1308]`, Vertical Gutter `x=1315`, Right Stack `[1324..1902]`
    auto matchSplitGeometry = [&](bool is123, int mapX0, int mapX1, int gutX, int cardX0) -> bool {
        // (a) Right-stack outer card border at `x ~ 1902..1908` (vs wallpaper `1911..1916`), including pure-black CarPlay night wallpaper (`card lum ~ 14..24`, `gutter ~ 0..4`):
        int rightEdgeSteps = 0;
        for (int y : {84, 148, 212, 290, 430, 520, 610}) {
            int inLum = lumOf(getPx(rgba1920, w, 1898, y));
            int minSeam = 999, maxSeam = 0;
            for (int sx = 1903; sx <= 1909; ++sx) {
                int sl = lumOf(getPx(rgba1920, w, sx, y));
                minSeam = std::min(minSeam, sl);
                maxSeam = std::max(maxSeam, sl);
            }
            int reqStep = (minSeam <= 10 && inLum >= 10) ? 8 : 14;
            int reqDiff = (minSeam <= 10 && inLum >= 10) ? 12 : 22;
            if (inLum - minSeam >= reqStep || maxSeam - inLum >= 14 || pxDiff(1898, y, 1914, y) >= reqDiff) {
                rightEdgeSteps++;
            }
        }
        if (rightEdgeSteps < 5) return false;

        // (b) Vertical gutter continuity & card/map boundary step along `gutX` (`y = 64..656`, skipping horizontal T-junction):
        int vSmooth = 0, vStep = 0, vTot = 0;
        for (int y = 64; y <= 656; y += 32) {
            if ((y >= 224 && y <= 252) || (y >= 340 && y <= 378)) continue;
            vTot++;
            if (pxDiff(gutX, y, gutX, std::min(680, y + 16)) <= 30) vSmooth++;
            int minBorderL = 999;
            for (int bx = cardX0 - 5; bx <= cardX0 - 1; ++bx) {
                minBorderL = std::min(minBorderL, lumOf(getPx(rgba1920, w, bx, y)));
            }
            int cardInL = lumOf(getPx(rgba1920, w, cardX0 + 8, y));
            int gutL    = lumOf(getPx(rgba1920, w, gutX, y));
            int reqVStep = (gutL <= 10 && cardInL >= 10) ? 8 : 12;
            int reqVDiff = (gutL <= 10 && cardInL >= 10) ? 12 : 20;
            if (cardInL - minBorderL >= reqVStep || gutL - minBorderL >= 12 ||
                pxDiff(mapX1 - 8, y, gutX, y) >= reqVDiff || pxDiff(gutX, y, cardX0 + 8, y) >= reqVDiff) {
                vStep++;
            }
        }
        if (vTot == 0 || vSmooth * 100 < vTot * 62 || vStep * 100 < vTot * 58) return false;

        // (c) Horizontal wallpaper gutter across the Right Stack (`x = cardX0 + 44 .. 1864`):
        //     - Active Navigation Split-Screen: horizontal gutter sits at `y = 354..365` (between Top Turn Card `18..353` and Bottom Music Card `367..702`)
        //     - Idle Quick-Destination Split-Screen: horizontal gutter sits at `y = 232..244`
        auto checkHorizontalGutter = [&](int yAbove, int yGutter0, int yGutter1, int yBelow) -> bool {
            int hStepCols = 0, hSmoothCols = 0, hTotCols = 0;
            int prevGutLum = -1;
            for (int x = cardX0 + 44; x <= 1864; x += 36) {
                hTotCols++;
                int lTopIn = lumOf(getPx(rgba1920, w, x, yAbove));
                int lBotIn = lumOf(getPx(rgba1920, w, x, yBelow));
                int gutMidL = lumOf(getPx(rgba1920, w, x, (yGutter0 + yGutter1) / 2));
                if (prevGutLum >= 0 && std::abs(gutMidL - prevGutLum) <= 22) hSmoothCols++;
                prevGutLum = gutMidL;

                int minSeamL = 999, maxSeamL = 0;
                for (int gy = yGutter0 - 2; gy <= yGutter1 + 2; ++gy) {
                    int gl = lumOf(getPx(rgba1920, w, x, gy));
                    minSeamL = std::min(minSeamL, gl);
                    maxSeamL = std::max(maxSeamL, gl);
                }
                int reqHStep = (gutMidL <= 10 && lTopIn >= 10 && lBotIn >= 10) ? 8 : 14;
                int reqHDiff = (gutMidL <= 10 && lTopIn >= 10 && lBotIn >= 10) ? 12 : 24;
                bool hasEdge = (lTopIn - minSeamL >= reqHStep) || (maxSeamL - lTopIn >= 14) ||
                               (lBotIn - minSeamL >= reqHStep) || (maxSeamL - lBotIn >= 14) ||
                               (pxDiff(x, yAbove, x, (yGutter0 + yGutter1) / 2) >= reqHDiff &&
                                pxDiff(x, yBelow, x, (yGutter0 + yGutter1) / 2) >= reqHDiff);
                // Simultaneously require that the Left Map at the exact same `yGutter` does NOT have this horizontal card split!
                if (hasEdge) hStepCols++;
            }
            if (hTotCols == 0 || hStepCols * 100 < hTotCols * 75) return false;
            if (hTotCols > 2 && hSmoothCols * 100 < (hTotCols - 1) * 70) return false;

            // Left Map continuity check across `yGutter`: on true Split-Screen, the horizontal split ONLY exists on the Right Stack (`x >= cardX0`),
            // NEVER as a full-screen horizontal bar across the Left Map (`x = mapX0 + 80 .. mapX1 - 80`)!
            int mapSameSeam = 0, mapChecks = 0;
            for (int mx = mapX0 + 180; mx <= mapX1 - 100; mx += 90) {
                mapChecks++;
                int mlTop = lumOf(getPx(rgba1920, w, mx, yAbove));
                int mlMid = lumOf(getPx(rgba1920, w, mx, (yGutter0 + yGutter1) / 2));
                int mlBot = lumOf(getPx(rgba1920, w, mx, yBelow));
                if (std::abs(mlTop - mlMid) >= 22 && std::abs(mlBot - mlMid) >= 22 && std::abs(mlTop - mlBot) <= 12) {
                    mapSameSeam++;
                }
            }
            if (mapChecks > 0 && mapSameSeam * 100 >= mapChecks * 75) return false;
            return true;
        };

        if (!checkHorizontalGutter(344, 355, 364, 374) &&
            !checkHorizontalGutter(222, 233, 243, 254)) {
            return false;
        }

        outTiles.isCompact123 = is123;
        outTiles.mapX0 = mapX0;
        outTiles.mapX1 = mapX1;
        outTiles.topCardX0 = cardX0;
        outTiles.topCardX1 = 1902;
        outTiles.topCardY0 = 18;
        outTiles.topCardY1 = 354;
        outTiles.musicDiscardMinY = 362;
        return true;
    };

    if (matchSplitGeometry(false, 156, 1185, 1191, 1200)) return true;
    if (matchSplitGeometry(true,  124, 1308, 1315, 1324)) return true;
    return false;
}

namespace {

int readTurnCardDistanceMeters(const uint8_t* rgba, int w, int h, SceneMode mode, bool navTopButtonsOpen,
                               int cardTopY = 0, int cardLeftX = 160, int cardRightX = 804, bool darkInk = false,
                               bool isCompact123 = false, bool isSplitNav = false, bool splitHasLaneBar = true);

SceneMode detectScene(const uint8_t* rgba, int w, int h, DetectedSceneMeta& meta) {
    meta = {};
    if (w != 1920 || h != 720) return SceneMode::NotAmap;
    if (!hasCarPlayLeftDock(rgba, w, h)) return SceneMode::NotAmap;

    bool navWatermark1025 = hasAmapWatermarkLogo(rgba, w, 825, 656, 878, 696);
    bool navWatermark123  = hasAmapWatermarkLogo(rgba, w, 676, 656, 738, 700);
    bool navWatermark     = navWatermark1025 || navWatermark123;
    bool cruiseWatermark123 = hasAmapWatermarkLogo(rgba, w, 128, 656, 196, 700);
    bool cruiseWatermark    = hasAmapWatermarkLogo(rgba, w, 160, 656, 215, 696) || cruiseWatermark123;

    // 1) Fast exact path for canonical 10.25" dark-navy turn cards (`x = 160..804, yTop = 20 / 144`):
    //    Preserves 100% bit-identical scene & bottomY behavior across all 36,018 existing 10.25" benchmark frames!
    auto probeCanonical1025DarkCard = [&](int yTop, int yMax, int& outBottom) -> bool {
        int refX = -1;
        Pixel ref{0, 0, 0, 0};
        for (int candX : {640, 420, 740, 210}) {
            Pixel cp = getPx(rgba, w, candX, yTop + 24);
            if (isDarkNavyCard(cp) && cp.r <= 42) {
                int fm = 0;
                int sx0 = std::max(175, candX - 140);
                int sx1 = std::min(785, candX + 120);
                for (int x = sx0; x <= sx1; x += 8) {
                    Pixel p = getPx(rgba, w, x, yTop + 24);
                    if (std::abs((int)p.r - cp.r) <= 5 &&
                        std::abs((int)p.g - cp.g) <= 5 &&
                        std::abs((int)p.b - cp.b) <= 5) {
                        fm++;
                    }
                }
                if (fm >= 14) {
                    refX = candX;
                    ref = cp;
                    break;
                }
            }
        }
        if (refX < 0) return false;

        // Distinguish 10.25" card (`right edge ~ 804`) from 12.3" compact card (`right edge ~ 672` where `x=735..790` are outside the card!):
        // Require uniform card background matching `ref` at `x=735` or `780` (NOT dark night-map sky `(28,34,46)`!) unless 10.25" watermark is explicitly present!
        auto matchesRef1025 = [&](int tx) {
            Pixel q = getPx(rgba, w, tx, yTop + 24);
            return isDarkNavyCard(q) && q.r <= 44 &&
                   std::abs((int)q.r - ref.r) <= 10 &&
                   std::abs((int)q.g - ref.g) <= 10 &&
                   std::abs((int)q.b - ref.b) <= 12;
        };
        bool right1025 = matchesRef1025(735) || matchesRef1025(780);
        if (!right1025 && !navWatermark1025 &&
            (navWatermark123 || isDarkNavyCard(getPx(rgba, w, 140, yTop + 24)))) {
            return false; // Let 12.3" adaptive probe handle it!
        }

        int whiteInk = 0;
        for (int y = yTop + 22; y <= yTop + 150; y += 3) {
            for (int x = 185; x <= 760; x += 3) {
                Pixel p = getPx(rgba, w, x, y);
                if (!isDarkNavyCard(getPx(rgba, w, x, yTop + 16))) continue;
                if (lumOf(p) >= 200 && std::min({p.r, p.g, p.b}) >= 180) whiteInk++;
            }
        }
        if (whiteInk < 24) return false;

        if (!navWatermark && cruiseWatermark) return false;
        int etaBrightOrText = 0;
        for (int y = 585; y <= 675; y += 9) {
            for (int x = 185; x <= 480; x += 16) {
                int lum = lumOf(getPx(rgba, w, x, y));
                if (lum >= 120) etaBrightOrText++;
            }
        }
        if (!navWatermark && etaBrightOrText < 12) return false;

        int topBgLum = lumOf(ref);
        int lastNavyY = yTop + 24;
        int missStreak = 0;
        for (int y = yTop + 30; y <= yMax; y += 4) {
            auto okRowPx = [&](Pixel q) {
                if (q.r <= 6 && q.g <= 8 && q.b >= 5 && q.b <= 16 && q.b >= q.r + 3) return true;
                if (!isDarkNavyCard(q) || q.r > 44) return false;
                int dl = lumOf(q) - topBgLum;
                return dl >= -14 && dl <= 7;
            };
            int navyVotes = 0;
            const int probeXs[7] = {182, 290, 410, 530, 640, 735, 780};
            for (int px : probeXs) {
                if (okRowPx(getPx(rgba, w, px, y))) navyVotes++;
            }
            if (navyVotes >= 3) {
                lastNavyY = y;
                missStreak = 0;
            } else {
                missStreak++;
                if (missStreak >= 3) break;
            }
        }
        if (lastNavyY - yTop < 142) {
            int greenJuncPts = 0;
            if (lastNavyY - yTop >= 76 && lastNavyY + 48 < h) {
                for (int gx = 200; gx <= 700; gx += 50) {
                    Pixel gp = getPx(rgba, w, gx, lastNavyY + 28);
                    if (gp.g >= 135 && (int)gp.g - (int)gp.r >= 40 && gp.b >= 95 && gp.b <= 165) greenJuncPts++;
                }
            }
            if (greenJuncPts < 8) return false;
        }
        outBottom = std::min(lastNavyY, yTop + 348);
        return true;
    };

    // 2) Adaptive probe for 12.3" 6GT/5er/X5 (`x = 132..674, yTop = 14 / 120`) AND daytime pearl-white (`lightCard`) turn cards!
    auto probeAdaptiveTurnCard = [&](int yTop, int yMax, int& outBottom, int& outLeftX, int& outRightX, bool& outDarkInk) -> bool {
        int refX = -1;
        bool lightCard = false;
        Pixel ref{0, 0, 0, 0};
        for (int candX : {420, 560, 640, 300, 210}) {
            Pixel cp = getPx(rgba, w, candX, yTop + 24);
            bool isDark = isDarkNavyCard(cp) && cp.r <= 44;
            bool isLight = !isDark && isLightTurnCard(cp);
            if (isDark || isLight) {
                int fm = 0;
                int sx0 = std::max(136, candX - 140);
                int sx1 = std::min(785, candX + 120);
                for (int x = sx0; x <= sx1; x += 8) {
                    Pixel p = getPx(rgba, w, x, yTop + 24);
                    int tol = isLight ? 6 : 8;
                    if (std::abs((int)p.r - cp.r) <= tol &&
                        std::abs((int)p.g - cp.g) <= tol &&
                        std::abs((int)p.b - cp.b) <= tol) {
                        fm++;
                    }
                }
                if (fm >= 14) {
                    refX = candX;
                    ref = cp;
                    lightCard = isLight;
                    break;
                }
            }
        }
        if (refX < 0) return false;

        auto matchesBg = [&](Pixel q) -> bool {
            if (lightCard) {
                return isLightTurnCard(q) && std::abs(lumOf(q) - lumOf(ref)) <= 18;
            }
            return isDarkNavyCard(q) && q.r <= 48 && std::abs((int)q.r - ref.r) <= 16 &&
                   std::abs((int)q.g - ref.g) <= 16 && std::abs((int)q.b - ref.b) <= 18;
        };
        int spanL = refX, spanR = refX, gap = 0;
        for (int x = refX; x >= 120; --x) {
            if (matchesBg(getPx(rgba, w, x, yTop + 18)) || matchesBg(getPx(rgba, w, x, yTop + 26))) {
                spanL = x; gap = 0;
            } else if (++gap >= 12) break;
        }
        gap = 0;
        for (int x = refX; x <= 812; ++x) {
            if (matchesBg(getPx(rgba, w, x, yTop + 18)) || matchesBg(getPx(rgba, w, x, yTop + 26))) {
                spanR = x; gap = 0;
            } else if (++gap >= 12) break;
        }
        int cardW = spanR - spanL;
        if (cardW < 450 || spanL > 195 || spanR > 810) return false;

        int glyphInk = 0, leftArrowInk = 0;
        for (int y = yTop + 22; y <= std::min(h - 2, yTop + 150); y += 3) {
            for (int x = spanL + 16; x <= spanR - 16; x += 3) {
                Pixel p = getPx(rgba, w, x, y);
                bool ink = lightCard
                    ? (lumOf(p) <= 110 && std::max({p.r, p.g, p.b}) <= 130)
                    : (lumOf(p) >= 200 && std::min({p.r, p.g, p.b}) >= 180);
                if (ink) {
                    glyphInk++;
                    if (x <= spanL + 108) leftArrowInk++;
                }
            }
        }
        if (glyphInk < 24 || (lightCard && leftArrowInk < 14)) return false;

        if (!navWatermark && cruiseWatermark) return false;
        int etaBrightOrText = 0;
        for (int y = 585; y <= 675; y += 9) {
            for (int x = 155; x <= 480; x += 16) {
                int lum = lumOf(getPx(rgba, w, x, y));
                if (lightCard ? (lum <= 115) : (lum >= 120)) etaBrightOrText++;
            }
        }
        if (!navWatermark && etaBrightOrText < 12) return false;

        int topBgLum = lumOf(ref);
        int lastCardY = yTop + 24;
        int missStreak = 0;
        int probeXs[7];
        for (int k = 0; k < 7; ++k) {
            probeXs[k] = spanL + 14 + ((spanR - spanL - 28) * k) / 6;
        }
        for (int y = yTop + 30; y <= yMax; y += 4) {
            auto okRowPx = [&](Pixel q) {
                if (lightCard) {
                    return isLightTurnCard(q) && std::abs(lumOf(q) - topBgLum) <= 22;
                }
                if (q.r <= 6 && q.g <= 8 && q.b >= 5 && q.b <= 16 && q.b >= q.r + 3) return true;
                if (!isDarkNavyCard(q) || q.r > 44) return false;
                int dl = lumOf(q) - topBgLum;
                return dl >= -14 && dl <= 7;
            };
            int votes = 0;
            for (int px : probeXs) {
                if (okRowPx(getPx(rgba, w, px, y))) votes++;
            }
            if (votes >= 3) {
                lastCardY = y;
                missStreak = 0;
            } else {
                missStreak++;
                if (missStreak >= 3) break;
            }
        }
        int minCardH = (spanR <= 715) ? 128 : 142;
        if (lastCardY - yTop < minCardH) {
            int greenJuncPts = 0;
            if (lastCardY - yTop >= 76 && lastCardY + 48 < h) {
                for (int gx = spanL + 30; gx <= spanR - 30; gx += 45) {
                    Pixel gp = getPx(rgba, w, gx, lastCardY + 28);
                    if (gp.g >= 135 && (int)gp.g - (int)gp.r >= 40 && gp.b >= 95 && gp.b <= 165) greenJuncPts++;
                }
            }
            if (greenJuncPts < 6) return false;
        }

        // Multi-signal card verification for daytime pearl-white (`lightCard`) — NO single-feature veto on watermark!
        // Accepts when watermark is present OR when genuine Amap navigation cues (speedometer ball / green route / crisp card box + distance digits) match:
        if (lightCard) {
            int rightBorderSteps = 0, bottomBorderSteps = 0;
            for (int y = yTop + 24; y <= std::min(h - 2, yTop + 132); y += 18) {
                Pixel inP = getPx(rgba, w, std::max(0, spanR - 6), y);
                Pixel outP = getPx(rgba, w, std::min(w - 1, spanR + 14), y);
                int diff = std::abs((int)inP.r - outP.r) + std::abs((int)inP.g - outP.g) + std::abs((int)inP.b - outP.b);
                if (diff >= 24) rightBorderSteps++;
            }
            for (int k = 1; k <= 5; ++k) {
                int bx = spanL + ((spanR - spanL) * k) / 6;
                Pixel inP = getPx(rgba, w, bx, std::max(0, lastCardY - 6));
                Pixel outP = getPx(rgba, w, bx, std::min(h - 1, lastCardY + 14));
                int diff = std::abs((int)inP.r - outP.r) + std::abs((int)inP.g - outP.g) + std::abs((int)inP.b - outP.b);
                if (diff >= 24) bottomBorderSteps++;
            }
            if (rightBorderSteps < 4 || bottomBorderSteps < 3) return false;

            if (!navWatermark) {
                // Verify multi-signal Amap navigation cues without requiring the bottom-left watermark:
                //   Signal A: Speedometer ball at `(898, 92)` (10.25") or `(768, 92)` (12.3")
                //   Signal B: Green Amap active route line on the map (`x = 920..1680, y = 160..540`)
                //   Signal C: Readable turn-card distance (`米` / `公里`) inside the white card
                const bool compactCand = (spanR <= 715);
                const int ballCx = compactCand ? 768 : 898;
                int ballRingPts = 0, greenRoutePts = 0;
                for (int dy : {-34, 0, 34}) {
                    for (int dx : {-44, 44}) {
                        Pixel bp = getPx(rgba, w, ballCx + dx, 94 + dy);
                        if ((lumOf(bp) >= 218 && std::abs((int)bp.r - bp.b) <= 30) ||
                            (bp.g >= 150 && (int)bp.g - bp.r >= 55) ||
                            (bp.r >= 175 && (int)bp.r - bp.b >= 80)) {
                            ballRingPts++;
                        }
                    }
                }
                for (int ry = 180; ry <= 520; ry += 28) {
                    for (int rx = 920; rx <= 1660; rx += 36) {
                        Pixel rp = getPx(rgba, w, rx, ry);
                        if (rp.g >= 165 && rp.r <= 80 && (int)rp.g - rp.r >= 95 && (int)rp.g - rp.b >= 12) {
                            greenRoutePts++;
                        }
                    }
                }
                int distCheck = readTurnCardDistanceMeters(rgba, w, h, SceneMode::AmapNavigating, (yTop >= 100),
                                                           yTop, spanL, spanR, true, compactCand, false);
                int amapSignals = (ballRingPts >= 4 ? 1 : 0) + (greenRoutePts >= 4 ? 1 : 0) + (distCheck >= 0 ? 1 : 0);
                if (amapSignals < 2) return false;
            }
        }

        outBottom = std::min(lastCardY, yTop + 348);
        outLeftX = spanL;
        outRightX = spanR;
        outDarkInk = lightCard;
        return true;
    };

    int bottomNormal = 0;
    if (probeCanonical1025DarkCard(20, 368, bottomNormal)) {
        meta.turnCardTopY = 20;
        meta.turnCardBottomY = bottomNormal;
        meta.turnCardLeftX = 160;
        meta.turnCardRightX = 804;
        return SceneMode::AmapNavigating;
    }

    int bottomShifted = 0;
    if (probeCanonical1025DarkCard(144, 488, bottomShifted)) {
        meta.navTopButtonsOpen = true;
        meta.turnCardTopY = 144;
        meta.turnCardBottomY = bottomShifted;
        meta.turnCardLeftX = 160;
        meta.turnCardRightX = 804;
        return SceneMode::AmapNavigating;
    }

    int lx = 0, rx = 0;
    bool darkInk = false;
    if (probeAdaptiveTurnCard(14, 368, bottomNormal, lx, rx, darkInk)) {
        meta.turnCardTopY = (rx <= 715) ? 14 : 20;
        meta.turnCardBottomY = bottomNormal;
        meta.turnCardLeftX = lx;
        meta.turnCardRightX = rx;
        meta.turnCardDarkInk = darkInk;
        meta.isCompact123 = (rx <= 715 || navWatermark123);
        return SceneMode::AmapNavigating;
    }

    int bottomShifted123 = 0;
    if (probeAdaptiveTurnCard(120, 488, bottomShifted123, lx, rx, darkInk)) {
        meta.navTopButtonsOpen = true;
        meta.turnCardTopY = (rx <= 715) ? 120 : 144;
        meta.turnCardBottomY = bottomShifted123;
        meta.turnCardLeftX = lx;
        meta.turnCardRightX = rx;
        meta.turnCardDarkInk = darkInk;
        meta.isCompact123 = (rx <= 715 || navWatermark123);
        return SceneMode::AmapNavigating;
    }

    int bottomShiftedLight = 0;
    if (probeAdaptiveTurnCard(144, 488, bottomShiftedLight, lx, rx, darkInk)) {
        meta.navTopButtonsOpen = true;
        meta.turnCardTopY = 144;
        meta.turnCardBottomY = bottomShiftedLight;
        meta.turnCardLeftX = lx;
        meta.turnCardRightX = rx;
        meta.turnCardDarkInk = darkInk;
        meta.isCompact123 = (rx <= 715 || navWatermark123);
        return SceneMode::AmapNavigating;
    }

    // 5) Check for Fullscreen Cruise (`[0 km/h | 退出巡航]` + `[停车推荐]` / `高德鹰眼守护` BEFORE split-screen!)
    {
        int whitePillLeft = 0, darkChars = 0, dSecondPill = 0, wTopRight = 0, dTopRight = 0;
        for (int y = 28; y <= 94; y += 3) {
            for (int x = 175; x <= 430; x += 3) {
                Pixel p = getPx(rgba, w, x, y);
                int lum = lumOf(p);
                if (lum >= 200 && std::abs((int)p.r - p.b) <= 36) whitePillLeft++;
                else if (lum <= 85) darkChars++;
            }
            for (int x = 465; x <= 665; x += 3) {
                if (lumOf(getPx(rgba, w, x, y)) <= 85) dSecondPill++;
            }
            for (int x = 1720; x <= 1885; x += 3) {
                Pixel p = getPx(rgba, w, x, y);
                int lum = lumOf(p);
                if (lum >= 200 && std::abs((int)p.r - p.b) <= 36) wTopRight++;
                else if (lum <= 85) dTopRight++;
            }
        }
        bool notSplitScreen = true;
        bool isCarPlaySplitDashboard = false;
        {
            int splitDark = 0;
            for (int y = 60; y <= 320; y += 32)
                for (int x = 1120; x <= 1820; x += 70)
                    if (lumOf(getPx(rgba, w, x, y)) <= 48) splitDark++;
            if (splitDark >= 72 && !cruiseWatermark && !navWatermark) notSplitScreen = false;

            int vSeam = 0, hGap = 0;
            Pixel refSeam = getPx(rgba, w, 1192, 220);
            for (int y = 90; y <= 630; y += 30) {
                Pixel ps = getPx(rgba, w, 1192, y);
                Pixel pl = getPx(rgba, w, 1172, y);
                if (std::abs(lumOf(ps) - lumOf(refSeam)) <= 16 && std::abs(lumOf(ps) - lumOf(pl)) >= 6) vSeam++;
            }
            Pixel refGap = getPx(rgba, w, 1520, 358);
            for (int x = 1240; x <= 1860; x += 40) {
                Pixel pg = getPx(rgba, w, x, 358);
                if (std::abs(lumOf(pg) - lumOf(refGap)) <= 14 && lumOf(pg) <= 135) hGap++;
            }
            int uniformGreyRight = 0, totalCardSamples = 0;
            for (int y = 70; y <= 310; y += 40) {
                for (int x = 1260; x <= 1840; x += 64) {
                    totalCardSamples++;
                    Pixel pr = getPx(rgba, w, x, y);
                    int l = lumOf(pr);
                    int sat = std::max({pr.r, pr.g, pr.b}) - std::min({pr.r, pr.g, pr.b});
                    if (l >= 45 && l <= 112 && sat <= 34) {
                        uniformGreyRight++;
                    }
                }
            }
            int eagleEyeProbe = 0;
            for (int y = 24; y <= 82; y += 4) {
                for (int x = 1715; x <= 1902; x += 5) {
                    Pixel bp = getPx(rgba, w, x, y);
                    if ((bp.b >= 140 && bp.r <= 95 && (int)bp.b - bp.r >= 55) ||
                        (lumOf(bp) >= 195 && std::min({bp.r, bp.g, bp.b}) >= 175)) {
                        eagleEyeProbe++;
                    }
                }
            }
            int nightCruisePill = 0, dayCruiseBall = 0;
            if (cruiseWatermark) {
                for (int dy : {-24, 0, 24}) {
                    for (int dx : {-42, 42}) {
                        Pixel cp = getPx(rgba, w, 236 + dx, 96 + dy);
                        if (isDarkNavyCard(cp) && cp.r <= 46) nightCruisePill++;
                        if (lumOf(cp) >= 220 && std::abs((int)cp.r - cp.b) <= 28) dayCruiseBall++;
                    }
                }
            }
            if (!navWatermark && nightCruisePill < 4 && dayCruiseBall < 5 &&
                ((vSeam >= 11 && hGap >= 11) ||
                 (eagleEyeProbe < 8 && wTopRight < 350 && uniformGreyRight * 100 >= totalCardSamples * 72))) {
                notSplitScreen = false;
                isCarPlaySplitDashboard = true;
            }
        }
        // Check FULLSCREEN Cruise FIRST so Cruise frames are NEVER stolen by split-screen detector!
        //   (a) Classic Daytime Cruise (`[0 km/h | 退出巡航]` + `[停车推荐]`):
        if (!navWatermark && notSplitScreen &&
            whitePillLeft >= 550 && darkChars >= 260 &&
            dSecondPill >= 120 && dSecondPill <= 600 &&
            wTopRight >= 500 && dTopRight >= 195 && dTopRight <= 450) {
            return SceneMode::AmapCruise;
        }
        //   (b) Updated Amap Daytime Cruise (`session_20261225_072850` `f0014..f0177` & `f0841..f0915`):
        //       Circular white Speedometer Ball at `(232, 94)` with vivid Amap-blue speed/`km/h` digits (`RGB ~ 26,107,255`),
        //       plus top-right Eagle-Eye shield `[1855..1895, 30..64]` AND/OR `cruiseWatermark` (while strictly excluding Idle 2D map `[🎯 ⭐]` wide pill!):
        if (!navWatermark && notSplitScreen) {
            int whiteBallRing = 0, blueSpeedInk = 0, blueShield = 0, wideIdlePill = 0;
            for (int dy : {-30, 0, 28}) {
                for (int dx : {-44, 44}) {
                    Pixel cp = getPx(rgba, w, 234 + dx, 94 + dy);
                    if (lumOf(cp) >= 222 && std::abs((int)cp.r - cp.b) <= 28) whiteBallRing++;
                }
            }
            for (int y = 58; y <= 138; y += 3) {
                for (int x = 200; x <= 270; x += 3) {
                    Pixel sp = getPx(rgba, w, x, y);
                    if (sp.b >= 165 && sp.r <= 90 && (int)sp.b - sp.r >= 80) blueSpeedInk++;
                }
            }
            for (int y = 26; y <= 68; y += 3) {
                for (int x = 1848; x <= 1902; x += 3) {
                    Pixel bp = getPx(rgba, w, x, y);
                    if (bp.b >= 140 && bp.r <= 95 && (int)bp.b - bp.r >= 60) blueShield++;
                }
            }
            // In Idle 2D map (`[🎯 ⭐]`), a uniform white pill spans `x = 170..450, y = 24..112` without blue speed digits at `x = 200..270`:
            for (int x = 318; x <= 438; x += 15) {
                Pixel mp = getPx(rgba, w, x, 66);
                if (lumOf(mp) >= 232 && std::abs((int)mp.r - mp.b) <= 20) wideIdlePill++;
            }
            if (whiteBallRing >= 5 && blueSpeedInk >= 24 && wideIdlePill <= 6 &&
                (blueShield >= 18 || cruiseWatermark)) {
                return SceneMode::AmapCruise;
            }
        }
        //   (c) Nighttime Cruise (classic & updated UI: dark speed circle at `(236, 96)` + white speed digits + `cruiseWatermark` or Eagle-Eye shield `[1715..1902]`):
        if (!navWatermark && notSplitScreen) {
            int darkCircle = 0, whiteSpeedInk = 0, eagleEye = 0;
            for (int dy : {-26, 0, 24}) {
                for (int dx : {-42, 42}) {
                    Pixel cp = getPx(rgba, w, 236 + dx, 96 + dy);
                    if (isDarkNavyCard(cp) && cp.r <= 46) darkCircle++;
                }
            }
            for (int y = 62; y <= 136; y += 3) {
                for (int x = 202; x <= 270; x += 3) {
                    Pixel sp = getPx(rgba, w, x, y);
                    if (lumOf(sp) >= 195 && std::min({sp.r, sp.g, sp.b}) >= 175) whiteSpeedInk++;
                }
            }
            for (int y = 24; y <= 82; y += 4) {
                for (int x = 1715; x <= 1902; x += 5) {
                    Pixel bp = getPx(rgba, w, x, y);
                    if ((bp.b >= 140 && bp.r <= 95 && (int)bp.b - bp.r >= 55) ||
                        (lumOf(bp) >= 195 && std::min({bp.r, bp.g, bp.b}) >= 175)) eagleEye++;
                }
            }
            // Exclude Night Idle 2D map (`094142/f0072`), where `[🎯 ⭐]` is a wide frosted slate pill (`x = 170..455, y = 20..112`)
            // with bright white star icon at `x = 350..425, y = 42..92` and ZERO `km/h` white text in `y = 114..138`!
            int starIconInk = 0, lowerKmhInk = 0;
            for (int y = 42; y <= 92; y += 3) {
                for (int x = 350; x <= 425; x += 3) {
                    if (lumOf(getPx(rgba, w, x, y)) >= 190) starIconInk++;
                }
            }
            for (int y = 114; y <= 138; y += 2) {
                for (int x = 208; x <= 264; x += 3) {
                    Pixel sp = getPx(rgba, w, x, y);
                    if (lumOf(sp) >= 175 && std::min({sp.r, sp.g, sp.b}) >= 150) lowerKmhInk++;
                }
            }
            if (darkCircle >= 4 && whiteSpeedInk >= 22 && lowerKmhInk >= 6 &&
                !(starIconInk >= 35 && lowerKmhInk < 4) &&
                (cruiseWatermark || eagleEye >= 8)) {
                int blueEagle = 0;
                for (int y = 24; y <= 82; y += 4) {
                    for (int x = 1715; x <= 1902; x += 4) {
                        Pixel bp = getPx(rgba, w, x, y);
                        if (bp.b >= 140 && bp.r <= 95 && (int)bp.b - bp.r >= 55) blueEagle++;
                    }
                }
                if (cruiseWatermark || blueEagle >= 8) {
                    return SceneMode::AmapCruise;
                }
            }
        }
        if (!navWatermark && !notSplitScreen && !isCarPlaySplitDashboard) {
            int darkCircle = 0, whiteSpeedInk = 0, eagleEye = 0, lowerKmhInk = 0;
            for (int dy : {-26, 0, 24}) {
                for (int dx : {-42, 42}) {
                    Pixel cp = getPx(rgba, w, 236 + dx, 96 + dy);
                    if (isDarkNavyCard(cp) && cp.r <= 46) darkCircle++;
                }
            }
            for (int y = 62; y <= 136; y += 3) {
                for (int x = 202; x <= 270; x += 3) {
                    Pixel sp = getPx(rgba, w, x, y);
                    if (lumOf(sp) >= 195 && std::min({sp.r, sp.g, sp.b}) >= 175) whiteSpeedInk++;
                }
            }
            for (int y = 114; y <= 138; y += 2) {
                for (int x = 208; x <= 264; x += 3) {
                    Pixel sp = getPx(rgba, w, x, y);
                    if (lumOf(sp) >= 175 && std::min({sp.r, sp.g, sp.b}) >= 150) lowerKmhInk++;
                }
            }
            for (int y = 24; y <= 82; y += 4) {
                for (int x = 1715; x <= 1902; x += 5) {
                    Pixel bp = getPx(rgba, w, x, y);
                    if ((bp.b >= 140 && bp.r <= 95 && (int)bp.b - bp.r >= 55) ||
                        (lumOf(bp) >= 195 && std::min({bp.r, bp.g, bp.b}) >= 175)) eagleEye++;
                }
            }
            if (darkCircle >= 5 && whiteSpeedInk >= 25 && lowerKmhInk >= 6 && eagleEye >= 12) {
                int blueEagle = 0;
                for (int y = 24; y <= 82; y += 4) {
                    for (int x = 1715; x <= 1902; x += 4) {
                        Pixel bp = getPx(rgba, w, x, y);
                        if (bp.b >= 140 && bp.r <= 95 && (int)bp.b - bp.r >= 55) blueEagle++;
                    }
                }
                if (cruiseWatermark || blueEagle >= 8) {
                    return SceneMode::AmapCruise;
                }
            }
        }

        //   (d) Fallback Fullscreen Amap 3D Navigation/Cruise Map Recognition (Multi-Feature Voting — NO single-icon veto!):
        //       Even if Amap hides/updates its watermark or top-right Eagle-Eye icon (or during a long maneuver card transition),
        //       recognize Amap Cruise / Active Map when >= 2 independent Amap map features co-occur:
        //         Feature 1: Circular Amap Speedometer Ball at `(234, 95)` (Cruise) or `(898, 94)` / `(768, 94)` (Nav transition)
        //         Feature 2: Vivid Amap emerald-green route ribbon (`G >= 165, R <= 80, G - R >= 95`) or blue Cruise GPS chevron (`y = 430..570`)
        //         Feature 3: Active Amap Traffic-Light Capsule (`[红/绿 + 7-seg countdown]`) or bottom ETA / Cruise status bar
        if (!isCarPlaySplitDashboard && notSplitScreen) {
            int cruiseBallPts = 0, navBallPts = 0, greenRoutePts = 0, blueChevronPts = 0;
            for (int dy : {-28, 0, 26}) {
                for (int dx : {-42, 42}) {
                    Pixel cp = getPx(rgba, w, 235 + dx, 95 + dy);
                    if ((lumOf(cp) >= 220 && std::abs((int)cp.r - cp.b) <= 28) || (isDarkNavyCard(cp) && cp.r <= 46)) {
                        cruiseBallPts++;
                    }
                    Pixel np = getPx(rgba, w, 898 + dx, 94 + dy);
                    if ((lumOf(np) >= 220 && std::abs((int)np.r - np.b) <= 28) ||
                        (np.g >= 150 && (int)np.g - np.r >= 55) ||
                        (isDarkNavyCard(np) && np.r <= 46)) {
                        navBallPts++;
                    }
                }
            }
            for (int ry = 180; ry <= 540; ry += 30) {
                for (int rx = 620; rx <= 1620; rx += 40) {
                    Pixel rp = getPx(rgba, w, rx, ry);
                    if (rp.g >= 165 && rp.r <= 80 && (int)rp.g - rp.r >= 95 && (int)rp.g - rp.b >= 12) {
                        greenRoutePts++;
                    }
                }
            }
            for (int cy = 440; cy <= 575; cy += 9) {
                for (int cx = 860; cx <= 1260; cx += 12) {
                    Pixel bp = getPx(rgba, w, cx, cy);
                    if (bp.b >= 185 && bp.r <= 75 && (int)bp.b - bp.r >= 110 && bp.g >= 95) {
                        blueChevronPts++;
                    }
                }
            }
            // Reject Idle 2D wide pill (`[🎯 ⭐]` across `x = 318..438, y = 66`)
            int idleWidePill = 0;
            for (int x = 318; x <= 438; x += 15) {
                Pixel mp = getPx(rgba, w, x, 66);
                if (lumOf(mp) >= 228 && std::abs((int)mp.r - mp.b) <= 22) idleWidePill++;
            }
            if (idleWidePill <= 5 && cruiseBallPts >= 5 && (blueChevronPts >= 3 || greenRoutePts >= 6)) {
                // Verify speed digits inside `(200..270, 60..136)` so plain map circles never false-trigger
                int spdInk = 0;
                for (int y = 60; y <= 136; y += 3) {
                    for (int x = 200; x <= 270; x += 3) {
                        Pixel sp = getPx(rgba, w, x, y);
                        if ((sp.b >= 160 && sp.r <= 95 && (int)sp.b - sp.r >= 75) ||
                            (lumOf(sp) >= 195 && std::min({sp.r, sp.g, sp.b}) >= 175)) {
                            spdInk++;
                        }
                    }
                }
                if (spdInk >= 20) {
                    return SceneMode::AmapCruise;
                }
            }
            (void)navBallPts;
        }

        // Now check CarPlay Split-Screen Dashboard active turn card (Top-Right Navigation Card + Bottom-Right Music Card)!
        if (detectSplitScreenTurnCard(rgba, w, h, meta)) {
            return SceneMode::AmapNavigating;
        }
        if (isCarPlaySplitDashboard) {
            return SceneMode::NotAmap;
        }

        // Idle 2D Map (`[🎯 ⭐]` left pill + `[🔍 🎤]` top-right pill):
        if (notSplitScreen && whitePillLeft >= 900 && wTopRight >= 650 && dTopRight >= 80 && dTopRight <= 175) {
            return SceneMode::AmapIdleOrOverview;
        }
    }

        if (navWatermark || cruiseWatermark) {
        // Ensure CarPlay split-screen dashboard (left map widget with `cruiseWatermark` at `x=160..215` or `138..204`) returns `NotAmap` (`0`)!
        int hGap = 0;
        Pixel refGap = getPx(rgba, w, 1520, 358);
        for (int x = 1240; x <= 1860; x += 40) {
            Pixel pg = getPx(rgba, w, x, 358);
            if (std::abs(lumOf(pg) - lumOf(refGap)) <= 14 && lumOf(pg) <= 135) hGap++;
        }
        if (!navWatermark && hGap >= 14 &&
            (lumOf(getPx(rgba, w, 1450, 180)) <= 95 || isSplitQuickDestTile(rgba, w, h, 1202) || isSplitQuickDestTile(rgba, w, h, 1324))) {
            return SceneMode::NotAmap;
        }
        if (!navWatermark && (isSplitQuickDestTile(rgba, w, h, 1202) || isSplitQuickDestTile(rgba, w, h, 1324))) {
            return SceneMode::NotAmap;
        }
        return SceneMode::AmapIdleOrOverview;
    }

    return SceneMode::NotAmap;
}

int decode7SegDigit(const uint8_t* rgba, int w, int x0, int y0, int x1, int y1) {
    int dw = x1 - x0 + 1;
    int dh = y1 - y0 + 1;
    if (dh < 24 || dh > 64 || dw < 3 || dw > 42) return -1;

    if (dw <= dh * 0.28f) {
        // Real 7-seg `'1'` inside a traffic-light capsule is `28..52px` tall (`dh >= 55` is a full-height road lane stripe like `120242#1621`!):
        if (dh > 54) return -1;
        int lit = 0, total = 0;
        for (int y = y0 + 2; y <= y1 - 2; ++y) {
            for (int x = x0; x <= x1; ++x) {
                total++;
                if (lumOf(getPx(rgba, w, x, y)) >= 148) lit++;
            }
        }
        return (total > 0 && lit * 100 / total >= 40) ? 1 : -1;
    }

    if (dw < dh * 0.29f || dw > dh * 0.84f) return -1;

    auto sampleRect = [&](float rx0, float ry0, float rx1, float ry1) -> float {
        int sx0 = x0 + (int)std::floor(rx0 * (dw - 1));
        int sx1 = x0 + (int)std::ceil(rx1 * (dw - 1));
        int sy0 = y0 + (int)std::floor(ry0 * (dh - 1));
        int sy1 = y0 + (int)std::ceil(ry1 * (dh - 1));
        int hits = 0, cnt = 0;
        for (int y = sy0; y <= sy1; ++y) {
            for (int x = sx0; x <= sx1; ++x) {
                cnt++;
                Pixel p = getPx(rgba, w, x, y);
                int mn = std::min({p.r, p.g, p.b});
                int mx = std::max({p.r, p.g, p.b});
                if (lumOf(p) >= 140 && mn >= 85 && (mx - mn) <= 122) hits++;
            }
        }
        return cnt > 0 ? (float)hits / cnt : 0.0f;
    };

    float a = sampleRect(0.24f, 0.00f, 0.72f, 0.15f);
    float b = sampleRect(0.72f, 0.16f, 1.00f, 0.42f);
    float c = sampleRect(0.72f, 0.58f, 1.00f, 0.84f);
    float d = sampleRect(0.24f, 0.85f, 0.72f, 1.00f);
    float e = sampleRect(0.00f, 0.58f, 0.28f, 0.84f);
    float f = sampleRect(0.00f, 0.16f, 0.28f, 0.42f);
    float g = sampleRect(0.24f, 0.43f, 0.72f, 0.57f);

    float holeTop = sampleRect(0.35f, 0.21f, 0.65f, 0.35f);
    float holeBot = sampleRect(0.35f, 0.65f, 0.65f, 0.79f);
    if (holeTop > 0.55f && holeBot > 0.55f) return -1;

    // Disambiguate `'0'` vs `'7'` (`s011314 f790` & `s094106 f247..258` `[100..109]` where subtle bottom/left shadow
    // mildly softens `e`/`f`/`d` slightly below 0.30 while STILL clearly present at `>= 0.20`, whereas a true 7-segment `'7'`
    // has ZERO bottom bar `d < 0.08` and ZERO lower-left vertical `e < 0.08`!):
    if (a >= 0.45f && b >= 0.45f && c >= 0.45f && g <= 0.18f &&
        d >= 0.20f && e >= 0.20f && f >= 0.20f) {
        return 0;
    }

    static constexpr int kPatterns[10][7] = {
        {1, 1, 1, 1, 1, 1, 0}, // 0
        {0, 1, 1, 0, 0, 0, 0}, // 1
        {1, 1, 0, 1, 1, 0, 1}, // 2
        {1, 1, 1, 1, 0, 0, 1}, // 3
        {0, 1, 1, 0, 0, 1, 1}, // 4
        {1, 0, 1, 1, 0, 1, 1}, // 5
        {1, 0, 1, 1, 1, 1, 1}, // 6
        {1, 1, 1, 0, 0, 0, 0}, // 7
        {1, 1, 1, 1, 1, 1, 1}, // 8
        {1, 1, 1, 1, 0, 1, 1}, // 9
    };

    float segs[7] = {a, b, c, d, e, f, g};
    int bestDigit = -1;
    float bestScore = -999.0f;
    for (int dig = 0; dig <= 9; ++dig) {
        if (dig == 1) continue;
        float score = 0.0f;
        for (int s = 0; s < 7; ++s) {
            score += kPatterns[dig][s] ? (segs[s] - 0.30f) : (0.30f - segs[s]);
        }
        if (score > bestScore) {
            bestScore = score;
            bestDigit = dig;
        }
    }
    // Disambiguate `'3'` vs `'7'` when top bar `a` was touched by capsule top border trim (`S2#500` `[135 ←]` & `090804#697` `[39 ←]`):
    if (bestDigit == 7 && g >= 0.20f && d >= 0.16f) bestDigit = 3;
    return (bestScore >= 0.90f) ? bestDigit : -1;
}

// Read 1, 2, or 3 7-segment LED digits strictly within the dark traffic-light capsule interior
// (handles up to 3-digit countdowns `100..199`, e.g. `[ 134 🔴← ]` .. `[ 114 🔴← ]`)
int read7SegNumberInBox(const uint8_t* rgba, int w, int h, int rx0, int ry0, int rx1, int ry1, MapTheme theme = MapTheme::Unknown) {
    // In Amap's right-hand floating scale/progress bar (`x >= 1848`), vertical white UI bars (`s094036 f819` `x=1858..1892` at `y >= 110`) sit
    // over dark night map — NEVER scan capsule digits past `x = 1848` when `ry1 >= 92`, while in the top sky corner (`ry1 < 92`, e.g. `S8#742` `[↑ 52]`
    // where `'2'` extends to `x = 1882`), allow up to `x = 1894`!
    rx0 = std::max(0, rx0);
    ry0 = std::max(0, ry0);
    const int maxAllowedX = (ry1 < 92) ? 1894 : 1848;
    rx1 = std::min(std::min(w - 1, maxAllowedX), rx1);
    ry1 = std::min(h - 1, ry1);
    if (rx1 - rx0 < 10 || ry1 - ry0 < 20) return -1;

    // 1. Trim top and bottom rows that fall outside the dark capsule (e.g. bright map road below dual panel
    //    OR `"下轮 ← 138"` secondary row `y >= 48` below top-clipped capsule in `frame_000453..000466`!)
    // A valid capsule row has majority `isCapsuleDarkBg` pixels (since LED strokes occupy <35% of row width).
    int firstDarkRow = -1, lastDarkRow = -1;
    for (int y = ry0; y <= ry1; ++y) {
        int insideCnt = 0, redSubRowCnt = 0, totCnt = 0;
        for (int x = rx0 + 4; x <= rx1 - 4; x += 3) {
            totCnt++;
            Pixel p = getPx(rgba, w, x, y);
            if (isCapsuleDarkBg(p, theme)) insideCnt++;
            if (p.r >= 120 && p.g <= 65 && (int)p.r - std::max(p.g, p.b) >= 65) redSubRowCnt++;
        }
        // Stop before `"下轮 🔴← 138"` sub-row (red mini-bulb / dark maroon bar below primary green capsule)
        // ONLY when `firstDarkRow <= 5` (top-clipped capsule whose secondary `"下轮"` row appears at `y >= 48` in `frame_000453..000466`!).
        // Inside normal non-top-clipped red capsules (`090804#631..#735` `[103..1 ←]`), Amap's red bulb casts a warm maroon glow onto the
        // dark capsule background AND anti-aliased digit bottoms (`redSubRowCnt >= 18%`), which MUST NEVER truncate `lastDarkRow`!
        if (firstDarkRow >= 0 && firstDarkRow <= 5 && (y - firstDarkRow) >= 24 && redSubRowCnt * 100 >= totCnt * 18) {
            break;
        }
        if (totCnt > 0 && insideCnt * 100 / totCnt >= 40) {
            if (firstDarkRow < 0) firstDarkRow = y;
            lastDarkRow = y;
        } else if (firstDarkRow >= 0 && (y - lastDarkRow) >= 5) {
            break;
        }
    }
    int minCapH = (firstDarkRow <= 2) ? 20 : 26;
    if (firstDarkRow < 0 || lastDarkRow - firstDarkRow < minCapH) return -1;
    bool topClippedDigits = (firstDarkRow <= 2);
    ry0 = (firstDarkRow <= 1) ? 0 : (firstDarkRow + 1);
    ry1 = lastDarkRow - 1;

    // Find the widest continuous dark capsule span (`capX0..capX1`), bridging 5..8px vertical digit stems (`darkGap >= 10`)
    // while cleanly breaking across open sky (`>= 10px` non-dark gap, e.g. `x < 1428` in `frame_000526` `109`)!
    int midY = (ry0 + ry1) / 2;
    int capX0 = -1, capX1 = -1;
    int curX0 = -1, curLastX = -1, darkGap = 0;
    for (int x = rx0; x <= rx1 + 12; ++x) {
        int darkVotes = 0;
        if (x <= rx1) {
            for (int dy : {-14, -7, 0, 7, 14}) {
                Pixel p = getPx(rgba, w, x, std::clamp(midY + dy, ry0, ry1));
                if (isCapsuleDarkBg(p, theme)) darkVotes++;
            }
        }
        if (darkVotes >= 2) {
            if (curX0 < 0) curX0 = x;
            curLastX = x;
            darkGap = 0;
        } else if (curX0 >= 0) {
            darkGap++;
            if (darkGap >= 10 || x > rx1) {
                if ((curLastX - curX0) >= (capX1 - capX0)) {
                    capX0 = curX0;
                    capX1 = curLastX;
                }
                curX0 = -1;
                darkGap = 0;
            }
        }
    }
    if (capX0 < 0 || capX1 - capX0 < 14) return -1;

    while (capX0 < capX1 - 14) {
        if (lumOf(getPx(rgba, w, capX0, ry0 + 3)) > 140 && lumOf(getPx(rgba, w, capX0, ry1 - 3)) > 140) capX0++;
        else break;
    }
    while (capX1 > capX0 + 14) {
        if (lumOf(getPx(rgba, w, capX1, ry0 + 3)) > 140 && lumOf(getPx(rgba, w, capX1, ry1 - 3)) > 140) capX1--;
        else break;
    }
    capX0 = std::min(capX1, capX0 + 2);
    capX1 = std::max(capX0, capX1 - 2);

    auto isLedStrokePx = [](Pixel p) -> bool {
        // White or red/green/amber-tinted LED stroke inside dark capsule (`lum >= 142`, e.g. `(237,158,179)` in `frame_000861`,
        // while strictly rejecting pure saturated bulb rims where `minChannel <= 68` or `max-min >= 120`!)
        int mn = std::min({p.r, p.g, p.b});
        int mx = std::max({p.r, p.g, p.b});
        return lumOf(p) >= 142 && mn >= 88 && (mx - mn) <= 118;
    };

    // Trim ONLY top/bottom border rows if contaminated by a horizontal pill border outline:
    //   - Count `isLedStrokePx` ONLY across `capX0 + 8 .. capX1 - 8` (strictly inside `capX0..capX1` away from curved end-caps, NEVER counting outside sky!).
    //   - IMPORTANT: A pill border outline is thin (`<= 3px` tall, so below `y + 3` the row is dark!), whereas a row cutting across
    //     vertical 7-seg stems (`b/f/c/e`) stays lit vertically! Never trim past `ry0 + 3` / `ry1 - 3` unless the row spans `>= 72%` of `trimW`!
    int innerRy0 = topClippedDigits ? 0 : (ry0 + 1);
    int innerRy1 = ry1 - 1;
    int trimX0 = std::min(capX1, capX0 + 8);
    int trimX1 = std::max(trimX0, capX1 - 8);
    int trimW  = trimX1 - trimX0 + 1;
    int minBorderRowBright = std::max(32, trimW * 68 / 100);
    if (!topClippedDigits && trimW >= 24) {
        for (int y = ry0 + 1; y <= std::min(innerRy1 - 32, ry0 + 4); ++y) {
            int rowBright = 0;
            for (int x = trimX0; x <= trimX1; ++x) if (lumOf(getPx(rgba, w, x, y)) >= 130) rowBright++;
            if (rowBright >= minBorderRowBright) innerRy0 = y + 1;
        }
    }
    if (trimW >= 24) {
        for (int y = ry1 - 1; y >= std::max(innerRy0 + 32, ry1 - 4); --y) {
            int rowBright = 0;
            for (int x = trimX0; x <= trimX1; ++x) if (lumOf(getPx(rgba, w, x, y)) >= 130) rowBright++;
            if (rowBright >= minBorderRowBright) innerRy1 = y - 1;
        }
    }

    // Also trim curved bright left/right capsule arcs strictly near `capX0 .. capX0 + 18` (`s094106 f243, f290`
    // where Amap's white callout leader line or specular capsule corner arc enters `capX0 .. capX0 + 14` on top/bottom rows
    // with ZERO vertical digit stem in the middle band `midY - 8 .. midY + 8` — NEVER touch real digits `'0'`/`'7'`/`'3'` on the right!).
    // Also strip up to `8px` of daytime sky / cloud rim overhang (`S2#502` `[133 ←]` where daytime cloud `x=1048..1054` slightly bridged `capX0`)!
    // Also trim curved bright left/right capsule arcs OR external white map arrows (`090804#0630..#0735` where a 3D blue-white
    // turn arrow `[1175..1246, y=114..133]` touched the top-left exterior of `[104..1 ←]` with ZERO strokes in `midY - 8 .. midY + 8`!).
    // Limit trim to `<= 82px` while keeping `capX1 - capX0 >= 32` so even 1-digit (`9..1`) left capsules are cleanly isolated!
    int origCapX0 = capX0;
    while (capX0 < origCapX0 + 82 && capX0 + 32 < capX1) {
        int midHits = 0, edgeHits = 0, fullBright = 0;
        for (int y = innerRy0; y <= innerRy1; ++y) {
            Pixel qp = getPx(rgba, w, capX0, y);
            if (lumOf(qp) >= 175 && std::min({qp.r, qp.g, qp.b}) >= 150) fullBright++;
            if (isLedStrokePx(qp)) {
                if (std::abs(y - midY) <= 10) midHits++;
                else edgeHits++;
            }
        }
        bool skyWallCol = (capX0 < origCapX0 + 8) && (fullBright >= (innerRy1 - innerRy0 + 1) - 3) &&
                          isCapsuleDarkBg(getPx(rgba, w, std::min(capX1, capX0 + 8), midY), theme);
        // After the first `16px` curved corner rim, ONLY continue trimming external top/bottom map overhang (`090804#0630` white turn arrow)
        // when `edgeHits` sit strictly on one vertical half (`topOnly || botOnly`), NEVER trimming a real `'2'` (`S3#0300`) that has both top `a` AND bottom `e/d`!
        bool beyondCornerRim = (capX0 >= origCapX0 + 16);
        bool bothTopAndBot = false;
        if (beyondCornerRim && midHits == 0 && edgeHits >= 2) {
            bool hasT = false, hasB = false;
            for (int y = innerRy0; y <= midY - 11; ++y) if (isLedStrokePx(getPx(rgba, w, capX0, y))) { hasT = true; break; }
            for (int y = midY + 11; y <= innerRy1; ++y) if (isLedStrokePx(getPx(rgba, w, capX0, y))) { hasB = true; break; }
            bothTopAndBot = (hasT && hasB);
        }
        if ((midHits == 0 && edgeHits >= 1 && !bothTopAndBot) || skyWallCol) capX0++;
        else break;
    }

        // Trim trailing right rounded-pill border wall (`S10#1199` `[🔴↑ 19]` where daytime frosted capsule rim at `x=1630..1631`
        // sat `2px` inside `capX1` and turned `19` into `194`, while NEVER touching genuine 3-digit countdowns whose rightmost digit
        // is `14..22px` wide with dark margin on its right or internal horizontal `a`/`d` bars!):
        int origCapX1 = capX1;
        while (capX1 > origCapX1 - 14 && capX1 > capX0 + 24) {
            int midHits = 0, edgeHits = 0, fullBright = 0;
            for (int y = innerRy0; y <= innerRy1; ++y) {
                Pixel qp = getPx(rgba, w, capX1, y);
                if (lumOf(qp) >= 175 && std::min({qp.r, qp.g, qp.b}) >= 150) fullBright++;
                if (isLedStrokePx(qp)) {
                    if (std::abs(y - midY) <= 8) midHits++;
                    else edgeHits++;
                }
            }
            bool rightSkyOrRimWall = (capX1 > origCapX1 - 8) && (fullBright >= (innerRy1 - innerRy0 + 1) - 4) &&
                                     isCapsuleDarkBg(getPx(rgba, w, std::max(capX0, capX1 - 8), midY), theme);
            if ((midHits == 0 && edgeHits >= 1) || rightSkyOrRimWall) capX1--;
            else break;
        }

    int boxW = rx1 - rx0 + 1;
    std::vector<int> colHits(boxW, 0);
    for (int x = capX0; x <= capX1; ++x) {
        int cnt = 0;
        for (int y = innerRy0; y <= innerRy1; ++y) {
            if (isLedStrokePx(getPx(rgba, w, x, y))) cnt++;
        }
        colHits[x - rx0] = cnt;
    }

    struct Span { int x0, x1, y0, y1; };
    std::vector<Span> spans;
    int curStart = -1;
    for (int i = 0; i <= boxW; ++i) {
        // Horizontal middle bar `g` of `'4'` (`frame_000285`) is 3..4px thick: `colHits >= 2` keeps `'4'` intact!
        bool active = (i < boxW && colHits[i] >= 2);
        if (active && curStart < 0) {
            curStart = i;
        } else if (!active && curStart >= 0) {
            int sx0 = rx0 + curStart;
            int sx1 = rx0 + i - 1;
            if (sx1 - sx0 + 1 >= 3) {
                int sy0 = innerRy1, sy1 = innerRy0;
                for (int y = innerRy0; y <= innerRy1; ++y) {
                    int rowHit = 0;
                    for (int x = sx0; x <= std::min(sx1, sx0 + 22); ++x) {
                        if (isLedStrokePx(getPx(rgba, w, x, y))) rowHit++;
                    }
                    if (rowHit >= 2) {
                        if (y < sy0) sy0 = y;
                        if (y > sy1) sy1 = y;
                    }
                }
                // Require `>= 28px` visible height when `topClippedDigits` is true (`s094036 f447` `63 [↑]` `visH=33px`, `s011314 f455` `[←] 38` `visH=30px`),
                // AND reject full-height road lane stripes (`innerSpanH > 56` when `!topClippedDigits`, since real 7-seg digits inside a 64px capsule are `36..52px` tall)!
                int minSpanH = topClippedDigits ? 28 : 26;
                int maxSpanH = topClippedDigits ? 64 : 56;
                // ONLY if a span is abnormally wide (`>= 24px`, e.g. `frame_000590` where a 25px top pill rim tail merged onto `'7'`),
                // trim `sx0` inward across shallow 1..3px rim columns — NEVER touch normal `'4'` (`colHits >= 4..5` on its `g` bar)!
                if (!topClippedDigits && (sx1 - sx0 + 1) >= 24) {
                    while (sx1 - sx0 + 1 >= 16 && colHits[sx0 - rx0] <= 3) sx0++;
                    while (sx1 - sx0 + 1 >= 16 && colHits[sx1 - rx0] <= 3) sx1--;
                    sy0 = innerRy1; sy1 = innerRy0;
                    for (int y = innerRy0; y <= innerRy1; ++y) {
                        int rowHit = 0;
                        for (int x = sx0; x <= std::min(sx1, sx0 + 22); ++x) {
                            if (isLedStrokePx(getPx(rgba, w, x, y))) rowHit++;
                        }
                        if (rowHit >= 2) { if (y < sy0) sy0 = y; if (y > sy1) sy1 = y; }
                    }
                }
                int innerSpanH = sy1 - sy0 + 1;
                if (sy0 <= innerRy0 + 22 && innerSpanH >= minSpanH && innerSpanH <= maxSpanH) {
                    // Virtual top anchor for cleanly top-clipped 2-digit countdowns (`s094036 f447` `63 [↑]` `visH=33px`, `s011314 f455` `[←] 38` `visH=30px`):
                    //   - Full 7-seg digits in Amap are `48px` tall (`y0 = sy1 - 47` < 0 -> routed to `decodeTopClippedDigit` which skips `a`!).
                    //   - When `sy1 >= 28 && sy1 <= 44` (segments `b, g, c, e, d` all clearly inside `y = 0..sy1`), virtually anchor `sy0 = sy1 - 47`!
                    //   - Still strictly reject `< 28px` severe half-digit clips where middle bar `g` is off-screen!
                    if (topClippedDigits || ry0 <= 5 || sy0 <= 5) {
                        if (sy1 >= 28 && innerSpanH < 45) {
                            sy0 = sy1 - 47; // negative `sy0` -> `decodeTopClippedDigit`!
                        } else if (innerSpanH < 45) {
                            curStart = -1;
                            continue;
                        }
                    }
                    // Reject shallow vertical pill border arcs (`sx0 <= capX0 + 28 && maxColHit <= 4`, e.g. `s094036 f583..586` `[1150..1157]`
                    // where the rounded left pill border has `colHits = 2..3` on top & bottom corner pixels, whereas every real 7-seg digit
                    // `'0'..'9'` has a vertical stroke with `maxColHit >= 8`)!
                    int maxColHit = 0;
                    for (int cx2 = sx0; cx2 <= sx1; ++cx2) {
                        if (colHits[cx2 - rx0] > maxColHit) maxColHit = colHits[cx2 - rx0];
                    }
                    if (maxColHit <= 4 && (sx0 <= capX0 + 28 || sx1 >= capX1 - 24)) {
                        curStart = -1;
                        continue;
                    }
                    spans.push_back({sx0, sx1, sy0, sy1});
                }
            }
            curStart = -1;
        }
    }

    if (spans.size() >= 2) {
        spans.erase(
            std::remove_if(spans.begin(), spans.end(), [](const Span& s) { return (s.y1 - s.y0 + 1) < 24; }),
            spans.end()
        );
        while (spans.size() >= 2) {
            const auto& f = spans.front();
            const auto& nxt = spans[1];
            int fw = f.x1 - f.x0 + 1, fh = f.y1 - f.y0 + 1;
            int nh = nxt.y1 - nxt.y0 + 1;
            // NOTE: digit `'4'` lacks top & bottom horizontal bars (`a` & `d`), so in `'48'` (`s094106 f606..608`), `'4'` has `fh ~ 42, y0=138, y1=179`
            // while `'8'` has `nh ~ 50, y0=134, y1=182` (`fDec == 0/-1` BEFORE vertical alignment with `'8'`)!
            // Test `decode7SegDigit` using aligned vertical bounds `min(f.y0, nxt.y0)..max(f.y1, nxt.y1)` so a real leading `'4'` is NEVER mistaken for a border arc!
            int fDecAligned = (!topClippedDigits && f.y0 >= 0)
                              ? decode7SegDigit(rgba, w, f.x0, std::min(f.y0, nxt.y0), f.x1, std::max(f.y1, nxt.y1))
                              : 0;
            // NOTE: When a genuine 3-digit countdown starts with `'1'` (`[← 142]` on `s094106 f217`, where `'1'` sits at `f.x0=1504` vs `capX0=1494`),
            // `f.x1 - capX0 >= 10` (`1507 - 1494 = 13px`) AND `f` is a valid aligned `'1'` (`fw <= 8, |fh - nh| <= 6, |midF - midN| <= 4`),
            // whereas a left pill border arc hugs `capX0` (`f.x0 <= capX0 + 5`) or is way taller/shorter than `nxt`!
            bool isValidFirstOne = (fw >= 3 && fw <= 8 && f.x0 >= capX0 + 8 &&
                                    std::abs(fh - nh) <= 8 &&
                                    std::abs((f.y0 + f.y1) / 2 - (nxt.y0 + nxt.y1) / 2) <= 4 &&
                                    (nxt.x0 - f.x1) >= 6 && (nxt.x0 - f.x1) <= 24 &&
                                    (!topClippedDigits && f.y0 >= 0 && decode7SegDigit(rgba, w, f.x0, f.y0, f.x1, f.y1) == 1));
            bool leftBorderArc = !isValidFirstOne && (f.x0 <= capX0 + 18) &&
                                 (fh >= 56 || fh >= nh + 9 || (fh + 12 <= nh && (nxt.x0 - f.x1) >= 14) ||
                                  (fDecAligned < 0 && fw >= 8 && std::abs(f.y0 - nxt.y0) >= 6));
            if (leftBorderArc) spans.erase(spans.begin());
            else break;
        }
        // First rescue any trailing digit (`'2'` in `[← 142]` on `s094106 f217` OR `'4'`, `'7'`, `'0'` in `[← 114]`/`[↑ 117]`/`[↑ 100]` on `s011532 f428, f612, f629`
        // where `b` merged with a rounded right capsule rim, inflating `bw2 >= 26` or `bh2 >= 54` BEFORE `rightBorderArc` runs!
        // Note: Do NOT gate on `(prv.x1 - prv.x0 + 1) >= 10` because in `114`/`117` `prv` is a narrow `'1'` (`w = 5px`)!):
        while (!topClippedDigits && spans.size() >= 2) {
            const auto& b = spans.back();
            const auto& prv = spans[spans.size() - 2];
            int bw2 = b.x1 - b.x0 + 1, bh2 = b.y1 - b.y0 + 1;
            int ph2 = prv.y1 - prv.y0 + 1;
            if (bw2 <= 10 && bh2 <= 28 && (b.x0 - prv.x1) >= 2 &&
                decode7SegDigit(rgba, w, b.x0, b.y0, b.x1, b.y1) < 0) {
                spans.pop_back();
                continue;
            }
            if ((prv.x1 - prv.x0 + 1) <= 24 && bw2 >= 18 &&
                (bh2 >= 53 || bh2 >= ph2 + 10 || (bw2 >= 26 && b.x1 >= capX1 - 3))) {
                int testFullY0 = std::min(prv.y0, b.y0);
                int testFullY1 = std::max(prv.y1, b.y1);
                if (decode7SegDigit(rgba, w, b.x0, b.y0, b.x1, b.y1) < 0 &&
                    decode7SegDigit(rgba, w, b.x0, testFullY0, b.x1, testFullY1) < 0) {
                    bool rescued = false;
                    for (int clampW : {21, 19, 17, 23}) {
                        int clampX1 = std::min(b.x1, b.x0 + clampW);
                        int rY0 = std::max(innerRy0, prv.y0 - 7), rY1 = std::min(innerRy1, prv.y1 + 7);
                        int ny0 = rY1, ny1 = rY0;
                        for (int y = rY0; y <= rY1; ++y) {
                            int rh = 0;
                            for (int x = b.x0; x <= clampX1; ++x) if (isLedStrokePx(getPx(rgba, w, x, y))) rh++;
                            if (rh >= 2) { if (y < ny0) ny0 = y; if (y > ny1) ny1 = y; }
                        }
                        if (ny1 > ny0) {
                            int alignedTop = std::min(ny0, prv.y0 - 4);
                            int alignedBot = std::max(ny1, prv.y1);
                            if (decode7SegDigit(rgba, w, b.x0, ny0, clampX1, ny1) >= 0 ||
                                decode7SegDigit(rgba, w, b.x0, std::max(innerRy0, alignedTop), clampX1, std::min(innerRy1, alignedBot)) >= 0) {
                                spans.back().x1 = clampX1;
                                spans.back().y0 = ny0;
                                spans.back().y1 = ny1;
                                rescued = true;
                                break;
                            }
                        }
                    }
                    (void)rescued;
                }
            }
            break;
        }
        while (spans.size() >= 2) {
            const auto& b = spans.back();
            const auto& prv = spans[spans.size() - 2];
            int bw2 = b.x1 - b.x0 + 1, bh2 = b.y1 - b.y0 + 1;
            int ph2 = prv.y1 - prv.y0 + 1;
            int testY0 = (prv.y0 - b.y0 >= 5 && bh2 >= 46) ? prv.y0 : std::min(prv.y0, b.y0);
            int testY1 = std::max(prv.y1, b.y1);
            int bDec = (!topClippedDigits && testY0 >= 0) ? decode7SegDigit(rgba, w, b.x0, testY0, b.x1, testY1) : 0;
            bool rightBorderArc = ((b.x1 >= capX1 - 18) &&
                                   (bh2 >= 56 || bh2 >= ph2 + 12 || (bDec < 0 && bw2 >= 8 && (b.x0 - prv.x1) >= 16))) ||
                                  (bw2 <= 10 && bh2 <= 28 && (b.x0 - prv.x1) >= 2 && bDec < 0);
            if (rightBorderArc) spans.pop_back();
            else break;
        }
    }
    if (spans.size() == 1 && (spans[0].x1 - spans[0].x0 + 1) <= 10) {
        int wideCharCols = 0;
        for (int x = capX0; x <= capX1; ++x) {
            if (x >= spans[0].x0 - 3 && x <= spans[0].x1 + 3) continue;
            if (colHits[x - rx0] >= 5) wideCharCols++;
        }
        if (wideCharCols >= 10) return -1;
    }

    // ONLY when 3+ spans appear AND `spans[0]` is a narrow non-digit compass character `'北'` (`dw <= 16`)
    // with saturated coral-red compass outline (`p.r >= 175 && p.g <= 85 && p.b <= 95`), strip `'北'`
    // (NEVER strip a genuine narrow `'1'` `dw <= 8` that merely has faint anti-aliased red glow from an adjacent red bulb `[← 142]` on `s094106 f217`!):
    if (spans.size() >= 3 && (spans[0].x1 - spans[0].x0 + 1) >= 9 && (spans[0].x1 - spans[0].x0 + 1) <= 16) {
        int redCompassPx = 0;
        for (int y = spans[0].y0; y <= spans[0].y1; y += 2) {
            for (int x = std::max(0, spans[0].x0 - 2); x <= std::min(w - 1, spans[0].x1 + 2); x += 2) {
                Pixel p = getPx(rgba, w, x, y);
                if (p.r >= 175 && p.g <= 105 && p.b <= 115) redCompassPx++;
            }
        }
        if (redCompassPx >= 8) {
            spans.erase(spans.begin());
        }
    }
    // Strip trailing right rounded-pill border fragment (`spans.back()` with `dw <= 10` and `dh + 12 <= prevH` near `capX1 - 18`,
    // e.g. `s094036 f1031` `[↑ 34]` where a 5px right rim fragment `[1626..1630]` caused `spans.size() == 3` to drop `'3'` and return `'4'`!)
    // Also strip trailing narrow vertical capsule rim slice (`S10#1199` `[🔴↑ 19]` where 3rd span `[1628..1631]` `dw <= 6` near `capX1 - 12`
    // is the frosted daytime right capsule border rather than a full `14..22px`-wide 3rd 7-seg digit!):
    if (spans.size() >= 3) {
        const auto& b = spans.back();
        const auto& prv = spans[spans.size() - 2];
        int bwLast = b.x1 - b.x0 + 1, bhLast = b.y1 - b.y0 + 1;
        int bhPrev = prv.y1 - prv.y0 + 1;
        if (b.x1 >= capX1 - 18 &&
            ((bwLast <= 10 && bhLast + 12 <= bhPrev) ||
             (bwLast <= 7 && (b.x0 - prv.x1) >= 14 && b.x1 >= capX1 - 12 &&
              decode7SegDigit(rgba, w, b.x0, b.y0, b.x1, b.y1) != 1))) {
            spans.pop_back();
        }
    }
    // Allow genuine 3-digit countdowns `100..199` when `spans[0]` is a narrow vertical `'1'` (`dw <= 10`, `dh >= 28` AND decodes as `1` — NEVER a 64px left pill border arc!)
    // AND its vertical midpoint matches `ref` (`|midSp - midRef| <= 5` and `sh >= rh - 10 && sh <= rh + 5`, since `'1'` lacks horizontal bars `a`/`d` so `sh=41` vs `'0'`/`'6'` `rh=50`
    // in `frame_000526` `109` AND in `116` (`s094106 f243`) BOTH `spans[0]` AND `spans[1]` are `'1'`s so compare against `spans.back()` as well!)
    auto isLeadingOneSpan = [&](const Span& sp, const Span& ref) -> bool {
        int sw = sp.x1 - sp.x0 + 1;
        int sh = sp.y1 - sp.y0 + 1;
        int rh = ref.y1 - ref.y0 + 1;
        int midSp  = (sp.y0 + sp.y1) / 2;
        int midRef = (ref.y0 + ref.y1) / 2;
        if (!(sw >= 3 && sw <= 10 && sh >= 28 && sh <= 52 && sh >= rh - 10 && sh <= rh + 6 &&
              std::abs(midSp - midRef) <= 5 &&
              (ref.x0 - sp.x1) >= 4 && (ref.x0 - sp.x1) <= 38)) {
            return false;
        }
        // Reject vertical white sky/cloud rim slices at the extreme left edge (`sp.x0 <= capX0 + 4` in `S2#502` `[133 ←]`)
        // unless there is genuine dark capsule margin (`>= 2` dark columns) immediately to the left of `sp.x0`!
        if (sp.x0 <= capX0 + 4) {
            int leftDark = 0;
            for (int lx = std::max(0, sp.x0 - 6); lx <= sp.x0 - 2; ++lx) {
                if (isCapsuleDarkBg(getPx(rgba, w, lx, midSp), theme)) leftDark++;
            }
            if (leftDark < 2) return false;
        }
        return (sp.y0 >= 0) ? (decode7SegDigit(rgba, w, sp.x0, sp.y0, sp.x1, sp.y1) == 1) : true;
    };

    if (spans.size() > 3) {
        // Drop left rounded pill border arc if present before a 3-digit `1xx` countdown
        int firstW = spans[0].x1 - spans[0].x0 + 1;
        int firstH = spans[0].y1 - spans[0].y0 + 1;
        int lastW  = spans.back().x1 - spans.back().x0 + 1;
        int lastH  = spans.back().y1 - spans.back().y0 + 1;
        if ((firstW <= 10 || firstH >= lastH + 10) &&
            isLeadingOneSpan(spans[spans.size() - 3], spans[spans.size() - 2])) {
            spans.erase(spans.begin(), spans.end() - 3);
        } else if (isLeadingOneSpan(spans[0], spans[1]) &&
                   std::abs(spans[1].y0 - spans[2].y0) <= 10 && std::abs(spans[1].y1 - spans[2].y1) <= 12) {
            spans.resize(3);
        } else if ((firstW <= 10 || firstH >= lastH + 10 || (firstW <= 16 && firstH + 8 <= lastH)) && lastW >= 12 &&
                   std::abs(spans[spans.size() - 2].y0 - spans.back().y0) <= 10 &&
                   std::abs(spans[spans.size() - 2].y1 - spans.back().y1) <= 12) {
            spans.erase(spans.begin(), spans.end() - 2);
        } else if (std::abs(spans[0].y0 - spans[1].y0) <= 10 && std::abs(spans[0].y1 - spans[1].y1) <= 12) {
            spans.resize(2);
        }
    }
    if (spans.size() == 3 && !isLeadingOneSpan(spans[0], spans[1])) {
        int firstW = spans[0].x1 - spans[0].x0 + 1;
        int firstH = spans[0].y1 - spans[0].y0 + 1;
        int lastW  = spans.back().x1 - spans.back().x0 + 1;
        int lastH  = spans.back().y1 - spans.back().y0 + 1;
        // Drop left rounded pill border arc (`firstH >= lastH + 10` in `frame_000208`, narrow `firstW <= 10`, or short left rim/pin bleed `firstW <= 16 && firstH + 8 <= lastH` in `frame_000985`)!
        if ((firstW <= 10 || firstH >= lastH + 10 || (firstW <= 16 && firstH + 8 <= lastH)) && lastW >= 12 &&
            std::abs(spans[spans.size() - 2].y0 - spans.back().y0) <= 10 &&
            std::abs(spans[spans.size() - 2].y1 - spans.back().y1) <= 12) {
            spans.erase(spans.begin(), spans.end() - 2);
        } else if (std::abs(spans[0].y0 - spans[1].y0) <= 10 && std::abs(spans[0].y1 - spans[1].y1) <= 12) {
            spans.resize(2);
        }
    }
        // Drop left non-digit clutter (`frame_000375` where white road marking `[1221..1257]` `dh0=35 < dh1=48` sits left of single-digit `'7'`,
        // `frame_000590` where left pill border arc `dh0=67 >= dh1+12` sits left of `'7'`, or tiny fragment `dw0 <= 10 && dh0 + 10 < dh1`),
        // while NEVER dropping `'4'` (`dw0 >= 14, |dh0 - dh1| <= 9` and gap `<= 18px`)!
        if (spans.size() == 2) {
            int dw0 = spans[0].x1 - spans[0].x0 + 1;
            int dh0 = spans[0].y1 - spans[0].y0 + 1;
            int dh1 = spans[1].y1 - spans[1].y0 + 1;
            int gapX = spans[1].x0 - spans[0].x1;
            if ((dh0 < 30 && dw0 <= 10 && dh0 + 10 < dh1) ||
                (dw0 <= 12 && dh0 >= dh1 + 12 && spans[1].x1 - spans[1].x0 + 1 >= 14) ||
                (gapX >= 24 && (dh0 + 10 < dh1 || dw0 >= 28))) {
                spans.erase(spans.begin());
            }
        }
    if (spans.empty() || spans.size() > 3) return -1;
    // Reject road-surface lane stripes / chevron arrows (`090804#2183`, `#2407`, `#3186`, `#1844`, `#2177`) that cross the capsule's
    // top or bottom inner margin without a dark capsule gap: inside ANY genuine non-top-clipped capsule (`ry1 - ry0 >= 50`),
    // 7-segment LED digits are centered at `midY` (`|(sp.y0 + sp.y1)/2 - midY| <= 7`) with at least `3px` of dark capsule padding!
    if (!topClippedDigits && ry0 >= 6 && (ry1 - ry0) >= 50) {
        int allY0 = spans[0].y0, allY1 = spans[0].y1;
        for (const auto& sp : spans) {
            allY0 = std::min(allY0, sp.y0);
            allY1 = std::max(allY1, sp.y1);
        }
        int midDigits = (allY0 + allY1) / 2;
        if (std::abs(midDigits - midY) > 9) return -1;
    }
    if (spans.size() >= 2) {
        size_t lastIdx = spans.size() - 1;
        size_t prevIdx = spans.size() - 2;
        int lastW2 = spans[lastIdx].x1 - spans[lastIdx].x0 + 1;
        int lastH2 = spans[lastIdx].y1 - spans[lastIdx].y0 + 1;
        int prevH2 = spans[prevIdx].y1 - spans[prevIdx].y0 + 1;
        if (!topClippedDigits && (spans[prevIdx].x1 - spans[prevIdx].x0 + 1) <= 24 &&
            ((lastW2 >= 26 && spans[lastIdx].x1 >= capX1 - 3) ||
             (lastW2 >= 21 && lastH2 >= prevH2 + 10 && decode7SegDigit(rgba, w, spans[lastIdx].x0, spans[lastIdx].y0, spans[lastIdx].x1, spans[lastIdx].y1) < 0))) {
            spans[lastIdx].x1 = std::min(spans[lastIdx].x1, spans[lastIdx].x0 + 19);
            // Recompute tight `y0..y1` excluding `<= 3px` top/bottom pill border bleed (`s094106 f217` `[← 142]` where `'2'` touched top/bottom pill border at `x=1573..1574`!)
            int refY0 = std::max(innerRy0, spans[prevIdx].y0 - 6);
            int refY1 = std::min(innerRy1, spans[prevIdx].y1 + 6);
            int ny0 = refY1, ny1 = refY0;
            for (int y = refY0; y <= refY1; ++y) {
                int rh = 0;
                for (int x = spans[lastIdx].x0; x <= spans[lastIdx].x1; ++x) {
                    if (isLedStrokePx(getPx(rgba, w, x, y))) rh++;
                }
                if (rh >= 2) { if (y < ny0) ny0 = y; if (y > ny1) ny1 = y; }
            }
            if (ny1 > ny0) {
                if (topClippedDigits && ny0 <= 2 && (ny1 - ny0 + 1) < 34) ny0 = ny1 - 37;
                spans[lastIdx].y0 = ny0;
                spans[lastIdx].y1 = ny1;
            }
        }
        // If the leftmost or rightmost digit span in a 2/3-digit capsule merged with a shallow top corner rim arc (`s094036 f674..676` `[🔴← 110..108]`
        // OR `s094106 f606..608` `[48..46 🟢↑]` where `spans[0].y0` starts `>= 6px` ABOVE `spans[1].y0` with shallow `1..4px` corner rows above a dark gap!),
        // snap its `y0` down across the dark gap to the true top of the digit BEFORE `|y0_a - y0_b| > 10` rejects the multi-digit group!
        if (!topClippedDigits && spans.size() >= 2) {
            auto snapTopArc = [&](Span& spTarget, const Span& spRef) {
                if (spRef.y0 - spTarget.y0 >= 6 && (spTarget.y1 - spTarget.y0 + 1) >= 46) {
                    for (int yy = spTarget.y0 + 1; yy <= spRef.y0; ++yy) {
                        int rh = 0;
                        for (int xx = spTarget.x0; xx <= spTarget.x1; ++xx) {
                            if (isLedStrokePx(getPx(rgba, w, xx, yy))) rh++;
                        }
                        if (rh <= 1) {
                            for (int y2 = yy + 1; y2 <= spTarget.y1; ++y2) {
                                int rh2 = 0;
                                for (int xx = spTarget.x0; xx <= spTarget.x1; ++xx) {
                                    if (isLedStrokePx(getPx(rgba, w, xx, y2))) rh2++;
                                }
                                if (rh2 >= 2) { spTarget.y0 = y2; break; }
                            }
                            break;
                        }
                    }
                }
            };
            snapTopArc(spans.back(), spans[spans.size() - 2]);
            snapTopArc(spans.front(), spans[1]);
        }
        // Align digit `'4'` (which lacks top/bottom horizontal bars `a`/`d` so its vertical extent is shorter on either side!)
        // with its neighbor digit (`'14'` in `frame_000519` or `'48'` in `frame_000985`) — check compatibility BEFORE overwriting!
            for (size_t k = 1; k < spans.size(); ++k) {
                int dy0Tol = (spans[k - 1].y0 < 0 || spans[k].y0 < 0) ? 14 : 10;
                if (std::abs(spans[k - 1].y0 - spans[k].y0) > dy0Tol || std::abs(spans[k - 1].y1 - spans[k].y1) > 12) {
                    return -1;
                }
                if (spans[k].x0 - spans[k - 1].x1 > 28) return -1;
            }
            // Reject right-clipped 2-digit countdowns at the right border of a top-clipped capsule (`s011314 f462..465` where `[← 34..31]`'s
            // right digit `'4'..'1'` sits within `3px` of `capX1` so only its left vertical bar is inside the capsule and looks like `'1'`/`'3'`!):
            if (topClippedDigits && spans.size() >= 2 &&
                (spans.back().x1 - spans.back().x0 + 1) <= 13 &&
                spans.back().x1 >= capX1 - 3) {
                return -1;
            }
            int alignedY0 = spans[0].y0, alignedY1 = spans[0].y1;
            for (const auto& sp : spans) {
                alignedY0 = std::min(alignedY0, sp.y0);
                alignedY1 = std::max(alignedY1, sp.y1);
            }
            // Only expand full-width digits (`dw >= 11`, e.g. `'4'` lacking `a`/`d` bars in `'14'`/`'48'`/`'142'`);
            // keep narrow `'1'` (`dw <= 10`) on its tight vertical stem so `'1'`'s `lit / total >= 40%` stays crisp!
            // NOTE: When top-clipped (`alignedY0 < 0`), re-anchor `alignedY0 = alignedY1 - 47` from the tallest `alignedY1`
            // so `'1'` (which lacks bottom bar `d` and ends `4px` above `'3'`) doesn't pull `alignedY0` up by 4px!
            // NOTE: When top-clipped (`alignedY0 < 0`), ONLY expand full-width digits (`dw >= 14`) while keeping narrow `'1'` (`dw <= 12`, e.g. `31` in `s011314 f462..465` where `'1'` is 3px wide!) narrow!
            if (alignedY0 < 0) alignedY0 = alignedY1 - 47;
        for (auto& sp : spans) {
            int minExpandW = (alignedY0 < 0) ? 14 : 11;
            if ((sp.x1 - sp.x0 + 1) >= minExpandW) {
                sp.y0 = alignedY0;
                sp.y1 = alignedY1;
            }
        }
    }

    auto decodeTopClippedDigit = [&](const Span& sp) -> int {
        int dw = sp.x1 - sp.x0 + 1;
        int dh = sp.y1 - sp.y0 + 1; // 48 when virtually anchored
        if (dw <= 13) return 1;
        auto sRect = [&](float rx0, float ry0, float rx1, float ry1) -> float {
            int sx0 = sp.x0 + (int)std::floor(rx0 * (dw - 1));
            int sx1 = sp.x0 + (int)std::ceil(rx1 * (dw - 1));
            int sy0 = sp.y0 + (int)std::floor(ry0 * (dh - 1));
            int sy1 = sp.y0 + (int)std::ceil(ry1 * (dh - 1));
            if (sy1 < 1) return -1.0f; // completely off-screen above y=0!
            sy0 = std::max(0, sy0);
            int hits = 0, cnt = 0;
            for (int y = sy0; y <= std::min(h - 1, sy1); ++y) {
                for (int x = sx0; x <= sx1; ++x) {
                    cnt++;
                    if (lumOf(getPx(rgba, w, x, y)) >= 148) hits++;
                }
            }
            return cnt >= 4 ? (float)hits / cnt : -1.0f;
        };
        float segs[7] = {
            sRect(0.24f, 0.00f, 0.72f, 0.15f), // a
            sRect(0.72f, 0.16f, 1.00f, 0.42f), // b
            sRect(0.72f, 0.58f, 1.00f, 0.84f), // c
            sRect(0.24f, 0.85f, 0.72f, 1.00f), // d
            sRect(0.00f, 0.58f, 0.28f, 0.84f), // e
            sRect(0.00f, 0.16f, 0.28f, 0.42f), // f
            sRect(0.24f, 0.43f, 0.72f, 0.57f), // g
        };
        static constexpr int kPat[10][7] = {
            {1,1,1,1,1,1,0},{0,1,1,0,0,0,0},{1,1,0,1,1,0,1},{1,1,1,1,0,0,1},{0,1,1,0,0,1,1},
            {1,0,1,1,0,1,1},{1,0,1,1,1,1,1},{1,1,1,0,0,0,0},{1,1,1,1,1,1,1},{1,1,1,1,0,1,1}
        };
        int bestD = -1; float bestS = -999.0f;
        for (int dig = 0; dig <= 9; ++dig) {
            if (dig == 1) continue;
            float sc = 0.0f; int used = 0;
            for (int s = 0; s < 7; ++s) {
                if (segs[s] < 0.0f) continue; // skip clipped top segment `a`!
                used++;
                sc += kPat[dig][s] ? (segs[s] - 0.30f) : (0.30f - segs[s]);
            }
            if (used >= 4 && sc > bestS) { bestS = sc; bestD = dig; }
        }
        return (bestS >= 0.72f) ? bestD : -1;
    };

    int value = 0;
    for (const auto& sp : spans) {
        int d = (sp.y0 < 0)
                ? decodeTopClippedDigit(sp)
                : decode7SegDigit(rgba, w, sp.x0, sp.y0, sp.x1, sp.y1);
        if (d < 0) return -1;
        value = value * 10 + d;
    }
    if (spans.size() == 3 && (value < 100 || value > 199)) return -1;
    return value;
}

bool classifyBulbArrow(const uint8_t* rgba, int w, int cx, int cy, int rad, ArrowDir& outDir, float* outConf = nullptr, SceneMode mode = SceneMode::AmapNavigating) {
    if (outConf) *outConf = 0.0f;
    auto countCapsuleRect = [&](int rx0, int ry0, int rx1, int ry1) {
        int c = 0, tot = 0;
        for (int y = std::max(0, ry0); y <= std::min(719, ry1); y += 3) {
            for (int x = std::max(0, rx0); x <= std::min(w - 1, rx1); x += 3) {
                tot++;
                if (isCapsuleDarkBg(getPx(rgba, w, x, y))) c++;
            }
        }
        return tot > 0 ? (float)c / tot : 0.0f;
    };

    float capRight = countCapsuleRect(cx + rad + 6, cy - rad + 10, cx + rad + 68, cy + rad - 10);
    float capLeft  = countCapsuleRect(cx - rad - 68, cy - rad + 10, cx - rad - 6, cy + rad - 10);
    float capBelow = countCapsuleRect(cx - rad + 6, cy + rad + 4, cx + rad - 6, cy + rad + 48);

    // Require genuine dark navy traffic-light capsule (>= 50% uniform dark bg; note `capBelow` is ONLY used by multi-bulb
    // horizontal panels where a neighbor bulb sits within `dx <= 115px` — standalone circular countdown bubbles like `🟢 60`
    // in `frame_000433` sit over 3D road asphalt below without a horizontal capsule `capLeft`/`capRight`!)
    if (capRight < 0.50f && capLeft < 0.50f && capBelow < 0.50f) {
        return false;
    }

    int innerR = std::max(10, rad - 7);
    int safeR = std::max(8, innerR - 2);
    int safeR2 = safeR * safeR;

    int wCount = 0;
    int centerVertStem = 0, centerHorizStem = 0;
    int ax0 = 999, ax1 = -999;
    int minShaftY = 999, maxShaftY = -999;

    for (int dy = -innerR; dy <= innerR; ++dy) {
        int rowWideRun = 0;
        for (int dx = -innerR; dx <= innerR; ++dx) {
            if (dx * dx + dy * dy > innerR * innerR) continue;
            Pixel p = getPx(rgba, w, cx + dx, cy + dy);
            if (lumOf(p) >= 180 && p.b >= 140) {
                wCount++;
                if (std::abs(dx) <= 4 && std::abs(dy) <= innerR - 4) centerVertStem++;
                if (std::abs(dy) <= 4 && std::abs(dx) <= innerR - 4) centerHorizStem++;
                if (dx * dx + dy * dy <= safeR2 && std::abs(dy) <= 16) {
                    if (dx < ax0) ax0 = dx;
                    if (dx > ax1) ax1 = dx;
                    rowWideRun++;
                }
            }
        }
        if (rowWideRun >= 16) {
            if (dy < minShaftY) minShaftY = dy;
            if (dy > maxShaftY) maxShaftY = dy;
        }
    }

    int area = (int)(3.14159f * innerR * innerR);
    // Distinguish a real horizontal traffic-light capsule from a standalone circular countdown bubble (`frame_000320` `(62)`,
    // `frame_000407` `(13)`) over dark night sky/asphalt WITHOUT fragile bottom-rim `lum >= 88` (which fails at `lum = 84`
    // when a stopped red-light capsule `[32 🔴↑]` sits over black intersection asphalt in `session_012525/frame_000060`!):
    // A real capsule on left/right has EITHER:
    //   a) readable 7-seg digits (`read7SegNumberInBox >= 0`) inside that adjacent box, OR
    //   b) top bright specular border (`topR >= 3`, `lum >= 80`) + subtle bottom border (`botR >= 2`, `lum >= 68`).
    auto hasVerifiedSideCapsule = [&](int sideSign) -> bool {
        // NEVER mistake Amap's dark navy speedometer ball (`x = 845..962, y = 38..154` in Navigating mode, e.g. `s094737 f183..185`
        // where a half-occluded red bubble `@(993, 92)` sat right next to the dark `[27 km/h]` ball!) for a traffic-light capsule!
        if (mode == SceneMode::AmapNavigating && sideSign < 0 && cx <= 1055 && cy <= 175) {
            return false;
        }
        int xStart = (sideSign < 0) ? (cx - rad - 74) : (cx + rad + 6);
        int xEnd   = (sideSign < 0) ? (cx - rad - 6)  : (cx + rad + 74);
        int darkHits = 0, tot = 0, topR = 0, botR = 0;
        for (int sx = xStart; sx <= xEnd; sx += 6) {
            if (sx < 0 || sx >= w) continue;
            for (int sy = std::max(0, cy - rad + 8); sy <= std::min(718, cy + rad - 8); sy += 4) {
                tot++;
                if (isCapsuleDarkBg(getPx(rgba, w, sx, sy))) darkHits++;
            }
            bool tHit = false, bHit = false;
            int midL = lumOf(getPx(rgba, w, sx, std::clamp(cy, 0, 719)));
            for (int dr = -5; dr <= 5; ++dr) {
                int tl = lumOf(getPx(rgba, w, sx, std::clamp(cy - rad + dr, 0, 719)));
                int bl = lumOf(getPx(rgba, w, sx, std::clamp(cy + rad + dr, 0, 719)));
                if (!tHit && tl >= 75 && tl >= midL + 14) tHit = true;
                if (!bHit && bl >= 65 && bl >= midL + 12) bHit = true;
            }
            if (tHit) topR++;
            if (bHit) botR++;
        }
        if (tot == 0 || darkHits * 100 / tot < 55) return false;
        if ((cy - rad <= 5) ? (botR >= 3) : (topR >= 3 && botR >= 2)) return true;
        int digX0 = (sideSign < 0) ? (cx - rad - 110) : (cx + rad + 6);
        int digX1 = (sideSign < 0) ? (cx - rad - 6)   : (cx + rad + 108);
        if (read7SegNumberInBox(rgba, w, 720, digX0, std::max(0, cy - rad + 1), digX1, std::min(719, cy + rad - 1)) >= 0) {
            return true;
        }
        return false;
    };
    auto hasNeighborBulbSide = [&](int dxSign) -> bool {
        // Dual-panel bulbs sit `78..88px` center-to-center (`s082838 f803..834` where `rad ~ 26..28`, `2*rad+6 = 58px` is between the bulbs!);
        // scan across `step in {2*rad + 6, 72, 84}` using both outer & tinted interior bulb pixels!
        int hits = 0;
        for (int dist : {2 * rad + 6, 72, 84}) {
            int nx = cx + dxSign * dist;
            if (nx < 160 || nx >= w - 20) continue;
            for (int dy = -12; dy <= 12; dy += 6) {
                for (int dx = -8; dx <= 8; dx += 4) {
                    Pixel p = getPx(rgba, w, std::clamp(nx + dx, 0, w - 1), std::clamp(cy + dy, 0, 719));
                    LightColor oc = classifyBulbOuterPixel(p);
                    if (oc != LightColor::None ||
                        matchesBulbTintedInterior(p, LightColor::Red) ||
                        matchesBulbTintedInterior(p, LightColor::Green) ||
                        matchesBulbTintedInterior(p, LightColor::Yellow)) {
                        hits++;
                    }
                }
            }
            if (hits >= 5) return true;
        }
        return false;
    };
    bool realCapBelow = (capBelow >= 0.50f) && (hasNeighborBulbSide(-1) || hasNeighborBulbSide(1));
    if (!realCapBelow && !hasVerifiedSideCapsule(-1) && !hasVerifiedSideCapsule(+1)) {
        return false;
    }
    if (wCount < 18 || wCount > area * 0.62f) return false;

    float spanLen = 9.0f * (2 * (innerR - 4) + 1);
    float vertStemRatio  = (float)centerVertStem / spanLen;
    float horizStemRatio = (float)centerHorizStem / spanLen;

    // Count continuous horizontal white run strictly near `dy in -2..+5` (`maxCenterHorizRun`):
    int maxCenterHorizRun = 0;
    for (int dy = -2; dy <= 5; ++dy) {
        int curRun = 0;
        for (int dx = -safeR; dx <= safeR; ++dx) {
            if (dx * dx + dy * dy > safeR2) continue;
            Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
            if (lumOf(p) >= 180 && p.b >= 145) {
                curRun++;
                if (curRun > maxCenterHorizRun) maxCenterHorizRun = curRun;
            } else {
                curRun = 0;
            }
        }
    }

    // 1. Check Vertical Straight arrow (`↑`) FIRST — tolerant to `±8px` vertical `cy` & `±2px` horizontal `cx` shift:
    //    Scan candidate lower-shaft bands `sdy in {7, 9, 11, 13, 15, 17, 19}`:
    //    - A true `↑` arrow has a vertical shaft strictly confined within `|dx| <= 5` (`bc >= 15`) AND ZERO outer wing pixels
    //      outside `|dx| >= 8` (`bo <= 4`) across ALL rows of the 8px band (`rowHits >= 6` with constant X centroid `|xRowMax - xRowMin| <= 1.4`!).
    //    - By contrast, a `←` or `→` lower diagonal chevron wing (`s082838 f805, f807`) slopes diagonally across X (`|xRowMax - xRowMin| >= 2.5`)!
    //    Testing `|xRowMax - xRowMin| <= 1.4` instead of `bL vs bR` around `dx=0` is 100% immune to a 1..2px `cx` offset (`s012525 f054..091`)!
    {
        int maxScanDy = std::max(safeR + 2, rad - 3);
        int bestBotCenter = 0, bestBotOuter = 99;
        bool bestVertical = false;
        for (int sdy : {7, 9, 11, 13, 15, 17, 19}) {
            if (sdy + 5 > maxScanDy) continue;
            int bc = 0, bo = 0, rowHits = 0;
            float minMeanX = 999.0f, maxMeanX = -999.0f;
            for (int dy = sdy; dy <= std::min(sdy + 7, maxScanDy); ++dy) {
                int rSumX = 0, rCnt = 0;
                for (int dx = -safeR - 2; dx <= safeR + 2; ++dx) {
                    if (dx * dx + dy * dy > maxScanDy * maxScanDy) continue;
                    Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                    if (lumOf(p) >= 180 && p.b >= 145) {
                        if (std::abs(dx) <= 6) {
                            bc++;
                            rSumX += dx;
                            rCnt++;
                        } else if (std::abs(dx) >= 8) {
                            bo++;
                        }
                    }
                }
                if (rCnt >= 3) {
                    rowHits++;
                    float mx = (float)rSumX / rCnt;
                    if (mx < minMeanX) minMeanX = mx;
                    if (mx > maxMeanX) maxMeanX = mx;
                }
            }
            bool trueVerticalStem = (rowHits >= 6 && (maxMeanX - minMeanX) <= 1.4f);
            if (bo <= 5 && trueVerticalStem && bc > bestBotCenter) {
                bestBotCenter = bc;
                bestBotOuter = bo;
                bestVertical = true;
            }
        }
        bool notFullHorizShaft = (maxCenterHorizRun < 31) ||
                                 (maxCenterHorizRun < 38 && vertStemRatio >= 0.50f && bestBotCenter >= 36);
        // Also check upper chevron symmetry (`s094106 f243` where an animated pie-sweep `←` left a vertical right-chevron slice
        // at `dx = +3..+6` with `topLeftWing = 0` vs `topRightWing >= 18`, whereas a genuine `↑` arrow has symmetric left & right wings!):
        int topLeftWing = 0, topRightWing = 0;
        for (int dy = -safeR + 1; dy <= 0; ++dy) {
            for (int dx = -safeR + 2; dx <= safeR - 2; ++dx) {
                if (dx * dx + dy * dy > safeR2) continue;
                Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                if (lumOf(p) >= 180 && p.b >= 145) {
                    if (dx <= -5) topLeftWing++;
                    else if (dx >= 5) topRightWing++;
                }
            }
        }
        bool symmetricUpHead = (topLeftWing >= 3 && topRightWing >= 3) || (std::abs(topLeftWing - topRightWing) <= 10);
        if (bestVertical && symmetricUpHead && bestBotCenter >= 15 && bestBotOuter <= 5 &&
            vertStemRatio >= 0.24f && notFullHorizShaft) {
            outDir = ArrowDir::Straight;
            if (outConf) *outConf = (bestBotCenter >= 24 && bestBotOuter <= 2) ? 1.0f : 0.90f;
            return true;
        }
    }

    // 1b. Half-swept Vertical Straight arrow (`↑`, e.g. `frame_000599`, `s094036 f1031, f1043`, `s012525 f0020`, `s094106 f571, f851` where the animated pie-sweep
    //     cleared the lower shaft `dy >= 4` while leaving the symmetric upper `↑` head & upper stem `dy = -24..+2` intact,
    //     OR `s094106 f437..439` where the upward-scrolling `↑` chevron has its pointed tip at top `dy0` and widens symmetrically downward `w(dy0+10) >= w(dy0) + 12`!):
    if (maxCenterHorizRun < 24 && vertStemRatio >= 0.22f && horizStemRatio <= 0.34f && vertStemRatio >= horizStemRatio + 0.16f) {
        int topStem = 0, topWingL = 0, topWingR = 0, botWide = 0;
        for (int dy = -safeR; dy <= safeR; ++dy) {
            for (int dx = -safeR; dx <= safeR; ++dx) {
                if (dx * dx + dy * dy > safeR2) continue;
                Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                if (lumOf(p) >= 180 && p.b >= 140) {
                    if (dy >= -safeR + 1 && dy <= 2 && std::abs(dx) <= 4) topStem++;
                    if (dy >= -safeR + 1 && dy <= -4 && dx <= -6 && dx >= -16) topWingL++;
                    if (dy >= -safeR + 1 && dy <= -4 && dx >= 6  && dx <= 16)  topWingR++;
                    if (dy >= 6 && std::abs(dx) >= 7) botWide++;
                }
            }
        }
        if (topStem >= 26 && topWingL >= 2 && topWingR >= 2 && botWide <= 24) {
            outDir = ArrowDir::Straight;
            if (outConf) *outConf = 0.85f;
            return true;
        }
    }
    // Upward-scrolling `↑` chevron (`s094106 f437..439`): find first row `tipDy` with `>= 4` white pixels near center (`|dx| <= 6`),
    // verify width grows monotonically across the next 12px (`tipDy .. tipDy + 12`) from `<= 12px` to `>= 26px` with symmetric left/right wings!
    if (vertStemRatio >= 0.30f && vertStemRatio >= horizStemRatio + 0.16f) {
        int tipDy = 999;
        for (int dy = -14; dy <= 8; ++dy) {
            int cHit = 0, oHit = 0;
            for (int dx = -safeR + 2; dx <= safeR - 2; ++dx) {
                if (dx * dx + dy * dy > safeR2) continue;
                Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                if (lumOf(p) >= 180 && p.b >= 145) {
                    if (std::abs(dx) <= 6) cHit++;
                    else oHit++;
                }
            }
            if (cHit >= 4 && oHit <= 4) { tipDy = dy; break; }
        }
        if (tipDy <= 8 && tipDy + 12 <= safeR) {
            int wMid = 0, wLow = 0, symL = 0, symR = 0;
            for (int dx = -safeR + 1; dx <= safeR - 1; ++dx) {
                if (dx * dx + (tipDy + 6) * (tipDy + 6) <= safeR2) {
                    Pixel pm = getPx(rgba, w, cx + dx, std::clamp(cy + tipDy + 6, 0, 719));
                    if (lumOf(pm) >= 180 && pm.b >= 145) wMid++;
                }
                if (dx * dx + (tipDy + 12) * (tipDy + 12) <= safeR2) {
                    Pixel pl = getPx(rgba, w, cx + dx, std::clamp(cy + tipDy + 12, 0, 719));
                    if (lumOf(pl) >= 180 && pl.b >= 145) {
                        wLow++;
                        if (dx <= -4) symL++;
                        else if (dx >= 4) symR++;
                    }
                }
            }
            if (wMid >= 14 && wLow >= wMid + 8 && wLow >= 26 && symL >= 8 && symR >= 8 && std::abs(symL - symR) <= 5) {
                outDir = ArrowDir::Straight;
                if (outConf) *outConf = 0.85f;
                return true;
            }
        }
    }

    // 1c. Off-center Straight `↑` arrow (`s011532 f640..720`, `s011456 f820..880`, `S7#365` where the bulb bbox center `cx` shifted
    //     left or right due to edge occlusion or capsule boundary, leaving a clean vertical `↑` shaft `>= 18px` tall below a
    //     horizontal chevron base `w >= 16px` with ZERO white shaft pixels outside the stem in the lower half!):
    {
        int stemCx = -999, bestStemLen = 0;
        for (int dx = -22; dx <= 16; ++dx) {
            int run = 0, maxR = 0;
            for (int dy = -6; dy <= safeR + 2; ++dy) {
                if (dx * dx + dy * dy > (safeR + 6) * (safeR + 6)) continue;
                Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                if (lumOf(p) >= 180 && p.b >= 140) { if (++run > maxR) maxR = run; }
                else run = 0;
            }
            if (maxR > bestStemLen) { bestStemLen = maxR; stemCx = dx; }
        }
        // Require `maxCenterHorizRun < 24` so a genuine Left/Right horizontal arrow (`←` in `S1#805` where the left arrowhead
        // at `dx = -10` is `19px` tall!) NEVER triggers `1c` off-center `↑`, while allowing both negative (`stemCx <= -5`) AND
        // positive (`stemCx >= +3` in `S7#365`) horizontal shifts!
        if (maxCenterHorizRun < 24 && bestStemLen >= 18 &&
            ((stemCx <= -5 && stemCx >= -22) || (stemCx >= 3 && stemCx <= 14))) {
            int lowerOutL = 0, lowerOutR = 0, upperFlareL = 0, upperFlareR = 0;
            for (int dy = -safeR + 2; dy <= safeR + 1; ++dy) {
                for (int dx = -safeR - 2; dx <= safeR - 1; ++dx) {
                    if (dx * dx + dy * dy > (safeR + 6) * (safeR + 6)) continue;
                    Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                    if (lumOf(p) >= 180 && p.b >= 140) {
                        if (dy >= 10) {
                            if (dx < stemCx - 6) lowerOutL++;
                            else if (dx > stemCx + 6) lowerOutR++;
                        } else if (dy >= -16 && dy <= 4) {
                            if (dx < stemCx - 5) upperFlareL++;
                            else if (dx > stemCx + 5) upperFlareR++;
                        }
                    }
                }
            }
            if (lowerOutL <= 4 && lowerOutR <= 8 && upperFlareR >= 16 && upperFlareL >= 12) {
                outDir = ArrowDir::Straight;
                if (outConf) *outConf = 0.88f;
                return true;
            }
        }
    }

    // 2. Horizontal arrow (Left `←` or Right `→`) — including `maxCenterHorizRun >= 25` (`frame_000224`, `frame_000395`) and animated pie-sweep (`227`, `748`, `773`, `s094106 f243`)!
    if (maxCenterHorizRun >= 25 ||
        (horizStemRatio >= 0.36f && horizStemRatio >= vertStemRatio - 0.02f) ||
        (horizStemRatio >= 0.24f && vertStemRatio < 0.22f && ax1 >= ax0 + 8) ||
        (horizStemRatio >= 0.16f && vertStemRatio < 0.28f && ax1 >= ax0 + 6)) {
        int shaftDy = (minShaftY <= maxShaftY) ? ((minShaftY + maxShaftY) / 2) : 0;
        shaftDy = std::clamp(shaftDy, -6, 8);

        int chevR2 = std::max(64, (safeR - 4) * (safeR - 4));
        double sumDxInner = 0.0, sumDxOuter = 0.0;
        int cntInner = 0, cntOuter = 0;
        int leftWing = 0, rightWing = 0;
        for (int dy = -16; dy <= 16; ++dy) {
            int ady = std::abs(dy - shaftDy);
            if (ady < 5 || ady > 14) continue;
            for (int dx = -safeR + 3; dx <= safeR - 3; ++dx) {
                if (dx * dx + dy * dy > chevR2) continue;
                Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                if (lumOf(p) >= 180 && p.b >= 145) {
                    if (dx < -2) leftWing++;
                    else if (dx > 2) rightWing++;
                    if (ady >= 6 && ady <= 10) {
                        sumDxInner += dx;
                        cntInner++;
                    } else if (ady >= 11) {
                        sumDxOuter += dx;
                        cntOuter++;
                    }
                }
            }
        }
        // Check if animated pie-sweep left a gap between outer rim arc (`dx <= -10` or `dx >= 10`) and main chevron (`frame_000227`, `frame_000773`):
        // In an animated pie-sweep `◀` (`frame_000227`, `frame_000656`, `frame_000773`), the main filled triangle sits on the RIGHT half (`rightWing >> leftWing`)
        // and flares vertically from tip (`dx ≈ +1`) to base (`dx ≈ +16`)!
        bool hasShaftGap = false;
        if (ax1 - ax0 >= 14) {
            int zeroRun = 0;
            for (int dx = ax0 + 3; dx <= ax1 - 3; ++dx) {
                Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + shaftDy, 0, 719));
                if (lumOf(p) >= 180 && p.b >= 145) zeroRun = 0;
                else if (++zeroRun >= 4) hasShaftGap = true;
            }
        }
        if (hasShaftGap) {
            if (std::abs(rightWing - leftWing) >= 10) {
                // In an animated pie-sweep `◀` (`frame_000227`, `frame_000656`, `frame_000773`, `s094106 f243`), `domSign > 0` (`rightWing >> leftWing`):
                // NEVER require `meanWingX >= tipX + 1.8` when `tipX` starts mid-chevron due to the sweep (`f243` had `tipX = 11, meanWingX = 8.9`),
                // because a RIGHT arrow `▶` NEVER has its wing triangle on `dx > 0` with `hasShaftGap` and `rightWing >> leftWing`!
                outDir = (rightWing > leftWing) ? ArrowDir::Left : ArrowDir::Right;
                if (outConf) *outConf = 0.72f;
                return true;
            }
            int leftCorePx = 0, rightCorePx = 0, leftOuterShaft = 0, rightOuterShaft = 0;
            for (int dy = -12; dy <= 12; ++dy) {
                for (int dx = -safeR + 2; dx <= safeR - 2; ++dx) {
                    if (dx * dx + dy * dy > safeR2) continue;
                    Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                    if (lumOf(p) >= 180 && p.b >= 145) {
                        if (std::abs(dy - shaftDy) >= 4) {
                            if (dx < -1) leftCorePx++;
                            else if (dx > 1) rightCorePx++;
                        }
                        if (std::abs(dy - shaftDy) <= 3) {
                            if (dx < 0) leftOuterShaft++;
                            else if (dx > 0) rightOuterShaft++;
                        }
                    }
                }
            }
            if (std::abs(rightCorePx - leftCorePx) >= 4) {
                outDir = (rightCorePx > leftCorePx) ? ArrowDir::Left : ArrowDir::Right;
            } else {
                outDir = (leftOuterShaft >= rightOuterShaft) ? ArrowDir::Left : ArrowDir::Right;
            }
            if (outConf) *outConf = 0.55f;
            return true;
        }

        if (!hasShaftGap && cntInner >= 8 && cntOuter >= 6) {
            double meanInner = sumDxInner / cntInner;
            double meanOuter = sumDxOuter / cntOuter;
            if (std::abs(meanOuter - meanInner) >= 1.5) {
                outDir = (meanOuter >= meanInner) ? ArrowDir::Left : ArrowDir::Right;
                if (outConf) *outConf = (std::abs(meanOuter - meanInner) >= 2.2) ? 0.95f : 0.75f;
            } else {
                outDir = (leftWing >= rightWing) ? ArrowDir::Left : ArrowDir::Right;
                if (outConf) *outConf = 0.72f;
            }
        } else if (std::abs(rightWing - leftWing) >= 12) {
            // If `hasShaftGap == false` ONLY because `ax0` skipped a thin sweep arc (`s094106 f243` where `rightWing >> leftWing`
            // on the RIGHT half `dx = +6..+24` of a swept `←` arrow!), check whether the dominant wing sits on `dx > +6` (`←` base)
            // vs `dx < -6` (`→` base): wait — for a normal FULL `←` arrow (`leftWing > rightWing`), `leftWing > rightWing` gives `Left`,
            // WHEREAS for a right-heavy swept `←` (`f243`, where `ax0 >= 0` because the entire left half of the arrow was swept away!),
            // `ax0 >= -2` proves the left half was swept clean, so a triangle on `dx >= 0` tapering LEFT toward `dx ≈ 0` is `←`!
            if (ax0 >= -2 && rightWing > leftWing) {
                outDir = ArrowDir::Left;
            } else if (ax1 <= 2 && leftWing > rightWing) {
                outDir = ArrowDir::Right;
            } else {
                outDir = (leftWing >= rightWing) ? ArrowDir::Left : ArrowDir::Right;
            }
            if (outConf) *outConf = 0.70f;
        } else {
            outDir = (leftWing >= rightWing) ? ArrowDir::Left : ArrowDir::Right;
            if (outConf) *outConf = 0.68f;
        }
        return true;
    }

    // 2c. Half-swept Vertical Straight arrow (`↑`, e.g. `frame_000599`, `s094036 f1031, f1043`, `s012525 f0020` where the animated pie-sweep
    //     cleared the lower shaft `dy >= 4` while leaving the upper `↑` head & upper stem `dy = -24..+2` intact!):
    if (maxCenterHorizRun < 24 && vertStemRatio >= 0.22f && horizStemRatio <= 0.24f) {
        int topStem = 0, topWing = 0, botWide = 0;
        for (int dy = -safeR; dy <= safeR; ++dy) {
            for (int dx = -safeR; dx <= safeR; ++dx) {
                if (dx * dx + dy * dy > safeR2) continue;
                Pixel p = getPx(rgba, w, cx + dx, std::clamp(cy + dy, 0, 719));
                if (lumOf(p) >= 180 && p.b >= 140) {
                    if (dy >= -safeR + 1 && dy <= 2 && std::abs(dx) <= 4) topStem++;
                    if (dy >= -safeR + 1 && dy <= -4 && std::abs(dx) >= 6 && std::abs(dx) <= 16) topWing++;
                    if (dy >= 6 && std::abs(dx) >= 7) botWide++;
                }
            }
        }
        if (topStem >= 26 && topWing >= 3 && botWide <= 24) {
            outDir = ArrowDir::Straight;
            if (outConf) *outConf = 0.85f;
            return true;
        }
    }

    // 3. Check for genuine U-Turn (`↩`) topology BEFORE falling back:
    //    Require ZERO red destination-pin (`终`) overlap inside OR directly above `cy - rad - 16 .. cy + 10` (`redPinPx <= 4`,
    //    so a red `'终'` pin overlapping the top of standalone green bubble `(20)` in `s094036 f957` NEVER looks like `↩ 0`!)
    int topArch = 0, leftLeg = 0, rightLeg = 0, centerGap = 0, redPinPx = 0;
    for (int dy = -rad - 16; dy <= 10; ++dy) {
        for (int dx = -safeR; dx <= safeR; ++dx) {
            Pixel p = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), std::clamp(cy + dy, 0, 719));
            if (p.r >= 165 && p.g <= 95 && (int)p.r - (int)p.g >= 75) redPinPx++;
            if (dy >= -14 && dx * dx + dy * dy <= safeR2 && std::abs(dx) <= 13 && lumOf(p) >= 180 && p.b >= 145) {
                if (dy >= -14 && dy <= -5 && std::abs(dx) <= 5) topArch++;
                if (dy >= -4 && dy <= 10 && dx >= -13 && dx <= -4) leftLeg++;
                if (dy >= -4 && dy <= 10 && dx >= 4 && dx <= 13) rightLeg++;
                if (dy >= -2 && dy <= 8 && std::abs(dx) <= 2) centerGap++;
            }
        }
    }
    if (redPinPx <= 4 && topArch >= 12 && leftLeg >= 18 && rightLeg >= 18 && centerGap <= 6) {
        outDir = ArrowDir::UTurn;
        if (outConf) *outConf = 0.92f;
        return true;
    }

    // 4. Animated pie-sweep circular full-phase bulb (`frame_000290` `[ 🟢 41 ]`)
    //    OR solid glossy circular bulb (`frame_000299` `[ 23 🔴 ]`):
    //    CRITICAL: Reject Red `'X'` closed-lane marks (`090804#1864, #2183, #3186`, `120242#1621`) and narrow green route ribbons (`090804#2177`)!
    //    A Red `'X'` or route ribbon has dark road asphalt V-notches inside `r <= innerR` (`darkVNotch > 4%`), whereas a real circular bulb has `0%`!
    if (vertStemRatio < 0.20f && horizStemRatio < 0.20f) {
        int centerColTicks = 0, glossyCoreTicks = 0, darkNotchPx = 0, discSamples = 0;
        for (int dy = -innerR + 2; dy <= innerR - 2; ++dy) {
            for (int dx = -5; dx <= 5; ++dx) {
                Pixel p = getPx(rgba, w, cx + dx, cy + dy);
                if (lumOf(p) >= 175 && p.b >= 135) centerColTicks++;
                if (lumOf(p) >= 135 && std::min({p.r, p.g, p.b}) >= 95) glossyCoreTicks++;
            }
        }
        int rCheckCircle = std::max(16, rad - 3);
        for (int dy = -rCheckCircle; dy <= rCheckCircle; dy += 3) {
            for (int dx = -rCheckCircle; dx <= rCheckCircle; dx += 3) {
                if (dx * dx + dy * dy > rCheckCircle * rCheckCircle) continue;
                discSamples++;
                Pixel dp = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), std::clamp(cy + dy, 0, 719));
                bool isColOrWhite = (classifyBulbOuterPixel(dp) != LightColor::None) ||
                                    matchesBulbTintedInterior(dp, LightColor::Red) ||
                                    matchesBulbTintedInterior(dp, LightColor::Green) ||
                                    matchesBulbTintedInterior(dp, LightColor::Yellow) ||
                                    (lumOf(dp) >= 145);
                if (!isColOrWhite && lumOf(dp) <= 95) darkNotchPx++;
            }
        }
        if ((centerColTicks >= 14 || (glossyCoreTicks >= 24 && wCount == 0)) &&
            discSamples > 0 && darkNotchPx * 100 <= discSamples * 3) {
            outDir = ArrowDir::Circle;
            if (outConf) *outConf = 0.45f;
            return true;
        }
    }

    return false;
}

// Read 1 or 2 white 7-segment digits inside a standalone circular countdown bubble (`frame_000320` `(62)`,
// `frame_000407` `(49)` / `(13)`, `frame_000433` `(60)`, `frame_000816` `(39)`).
// Rejects destination pins `终`, warning icons `!`, and speed-limit rings!
int readCircularBubbleSeconds(const uint8_t* rgba, int w, int h, int cx, int cy, int rad, LightColor col) {
    if (rad < 21 || rad > 38 || cx - rad < 160 || cx + rad >= w - 10) return -1;

    // 1) Circular geometry check: outside the circle at `r = rad + 6..9` on at least 6 of 8 directions,
    //    pixels must NOT be `col` (rejects long 3D green/red route ribbons and wide pills!),
    //    AND top arc (`dir 5, 6, 7` at `dr = 0..5`) must have bright glossy top highlight (`lum >= 120` or `minCh >= 95`)!
    static constexpr int kDx8[8] = {100, 71, 0, -71, -100, -71, 0, 71};
    static constexpr int kDy8[8] = {0, 71, 100, 71, 0, -71, -100, -71};
    int nonColOutside = 0, testedOutside = 0, topHighlight = 0;
    int colRightOut = 0, colLeftOut = 0;
    for (int k = 0; k < 8; ++k) {
        int ox = cx + ((rad + 8) * kDx8[k]) / 100;
        int oy = cy + ((rad + 8) * kDy8[k]) / 100;
        if (ox >= 0 && ox < w && oy >= 2 && oy < h - 2) {
            testedOutside++;
            Pixel op = getPx(rgba, w, ox, oy);
            if (classifyBulbOuterPixel(op) != col && !matchesBulbTintedInterior(op, col)) {
                nonColOutside++;
            } else {
                if (k == 0 || k == 1 || k == 7) colRightOut++;
                if (k == 3 || k == 4 || k == 5) colLeftOut++;
            }
        }
        if (k >= 5) {
            for (int dr = -2; dr <= 5; ++dr) {
                int ax = cx + ((rad + dr) * kDx8[k]) / 100;
                int ay = cy + ((rad + dr) * kDy8[k]) / 100;
                if (ax >= 0 && ax < w && ay >= 1 && ay < h - 2) {
                    Pixel tp = getPx(rgba, w, ax, ay);
                    if (lumOf(tp) >= 120 && std::min({tp.r, tp.g, tp.b}) >= 92) { topHighlight++; break; }
                }
            }
        }
    }
    // Allow up to 2 adjacent outer hits ON ONE SIDE ONLY (`colRightOut == 0 || colLeftOut == 0`), so a destination pin `'终'`
    // touching the right edge of a standalone red bubble (`s094106 f912` `(8)` at `(1259,75)`) still decodes cleanly as `(8)`,
    // while long bilateral route ribbons (`colRightOut > 0 && colLeftOut > 0`) remain strictly rejected!
    bool validOutside = (nonColOutside >= testedOutside - 1) ||
                        (nonColOutside >= testedOutside - 2 && (colRightOut == 0 || colLeftOut == 0));
    if (testedOutside < 5 || !validOutside) return -1;
    if (cy - rad >= 4 && topHighlight < 1) return -1;

    // Re-center `cy` vertically if bottom cyan rim of a green bubble was excluded from `maxY` (`frame_000407` `(13)` where bottom is `(16,195,145)`):
    if (col == LightColor::Green && cy + rad + 10 < h) {
        for (int dy = rad; dy <= rad + 12; ++dy) {
            Pixel bp = getPx(rgba, w, cx, cy + dy);
            if (bp.g >= 150 && bp.r <= 50 && (int)bp.g - bp.r >= 110) {
                int trueBot = cy + dy;
                int topY = std::max(0, cy - rad);
                cy = (topY + trueBot) / 2;
                rad = std::clamp((trueBot - topY) / 2, 24, 36);
            }
        }
    }

    int innerR = std::max(17, rad - 3);
    int bgColCnt = 0, pureWhiteBgCnt = 0, totIn = 0;
    for (int dy = -innerR + 2; dy <= innerR - 2; dy += 2) {
        for (int dx = -innerR + 2; dx <= innerR - 2; dx += 2) {
            if (dx * dx + dy * dy > (innerR - 2) * (innerR - 2)) continue;
            int pxX = cx + dx, pxY = cy + dy;
            if (pxY < 0 || pxY >= h) continue;
            totIn++;
            Pixel p = getPx(rgba, w, pxX, pxY);
            if (classifyBulbOuterPixel(p) == col || matchesBulbTintedInterior(p, col)) bgColCnt++;
            else if (lumOf(p) >= 205 && std::min({p.r, p.g, p.b}) >= 190) pureWhiteBgCnt++;
        }
    }
    // Two bold digits like `62` (`frame_000320`) + anti-aliased pink/mint halo take up ~58% of inner area,
    // leaving ~42% pure `col` glass, whereas a white speed-limit sign has `bgColCnt == 0` and `pureWhiteBgCnt > 50%`!
    // Three bold digits like `(122)` / `(126)` / `(105)` + anti-aliased pink/mint halo take up ~72..80% of inner area (`bgColCnt ~ 18..28%`),
    // whereas a white speed-limit sign has `bgColCnt == 0` and `pureWhiteBgCnt > 50%`!
    if (totIn < 40 || bgColCnt * 100 < totIn * 18 || pureWhiteBgCnt * 100 > totIn * 46) return -1;

    int sx0 = cx - innerR + 2, sx1 = cx + innerR - 2;
    int sy0 = std::max(1, cy - 22), sy1 = std::min(h - 2, cy + 22);
    if (sx1 - sx0 < 16 || sy1 - sy0 < 24) return -1;

    auto isWhiteStroke = [&](int x, int y) -> bool {
        int dx = x - cx, dy = y - cy;
        if (dx * dx + dy * dy > (innerR - 1) * (innerR - 1)) return false;
        Pixel p = getPx(rgba, w, x, y);
        return lumOf(p) >= 158 && std::min({p.r, p.g, p.b}) >= 108;
    };

    int bw = sx1 - sx0 + 1;
    std::vector<int> colCnt(bw, 0);
    for (int x = sx0; x <= sx1; ++x) {
        int c = 0;
        for (int y = sy0; y <= sy1; ++y) if (isWhiteStroke(x, y)) c++;
        colCnt[x - sx0] = c;
    }

    struct DSpan { int x0, x1, y0, y1; };
    std::vector<DSpan> spans;
    int st = -1;
    for (int i = 0; i <= bw; ++i) {
        bool on = (i < bw && colCnt[i] >= 2);
        if (on && st < 0) st = i;
        else if (!on && st >= 0) {
            int dx0 = sx0 + st, dx1 = sx0 + i - 1;
            if (dx1 - dx0 + 1 >= 3 && dx1 - dx0 + 1 <= 24) {
                int dy0 = sy1, dy1 = sy0;
                int minReqRowHits = (dx1 - dx0 + 1 <= 7) ? 1 : 2;
                for (int y = sy0; y <= sy1; ++y) {
                    int rh = 0;
                    for (int x = dx0; x <= dx1; ++x) if (isWhiteStroke(x, y)) rh++;
                    if (rh >= minReqRowHits) { if (y < dy0) dy0 = y; if (y > dy1) dy1 = y; }
                }
                if (dy1 - dy0 + 1 >= 24 && dy1 - dy0 + 1 <= 42) {
                    spans.push_back({dx0, dx1, dy0, dy1});
                }
            }
            st = -1;
        }
    }
    if (spans.empty() || spans.size() > 3) return -1;

    if (spans.size() == 3) {
        // 3-digit standalone circular countdown bubble (`100..199`, e.g. `(142)` in `s011532 f400`, `(101)` in `s104112 f5755`):
        // Leading digit MUST be a narrow `'1'` (`w <= 10`), and all 3 digits share vertical baseline (`|y0 diff| <= 8, |y1 diff| <= 10`)!
        if (spans[0].x1 - spans[0].x0 + 1 > 10) return -1;
        int yMin = std::min({spans[0].y0, spans[1].y0, spans[2].y0});
        int yMax = std::max({spans[0].y1, spans[1].y1, spans[2].y1});
        if (yMax - yMin > 38) return -1;
        if (std::abs(spans[1].y0 - spans[2].y0) > 10 || std::abs(spans[1].y1 - spans[2].y1) > 12) return -1;
        spans[0].y0 = spans[1].y0 = spans[2].y0 = yMin;
        spans[0].y1 = spans[1].y1 = spans[2].y1 = yMax;
    } else if (spans.size() == 2) {
        int yMin = std::min(spans[0].y0, spans[1].y0);
        int yMax = std::max(spans[0].y1, spans[1].y1);
        // Note: digit `'4'` lacks top horizontal bar `a` AND bottom horizontal bar `d`, so `'4'` is ~4px shorter on top and ~8px shorter on bottom (`49` in `frame_000407`)!
        if (std::abs(spans[0].y0 - spans[1].y0) > 10 || std::abs(spans[0].y1 - spans[1].y1) > 12) return -1;
        if (spans[1].x0 - spans[0].x1 > 16) return -1;
        spans[0].y0 = spans[1].y0 = yMin;
        spans[0].y1 = spans[1].y1 = yMax;
    } else {
        const auto& sp = spans[0];
        if (sp.x1 - sp.x0 + 1 <= 9) {
            int gapRows = 0;
            for (int y = std::max(1, sp.y0 + 4); y <= sp.y1 - 4; ++y) {
                bool any = false;
                for (int x = sp.x0; x <= sp.x1; ++x) if (isWhiteStroke(x, y)) { any = true; break; }
                if (!any) gapRows++;
            }
            if (gapRows >= 3) return -1; // Reject `!` warning bubble!
        }
        if (std::abs((sp.x0 + sp.x1) / 2 - cx) > 8) return -1;
    }

    int val = 0;
    for (const auto& sp : spans) {
        int d = decode7SegDigit(rgba, w, sp.x0, sp.y0, sp.x1, sp.y1);
        if (d < 0) return -1;
        val = val * 10 + d;
    }
    // 3) Real yellow traffic lights NEVER exceed 5 seconds in China/Amap (typically `3..1s`)!
    //    Reject any standalone yellow bubble reading `> 9s` (`s012525 f308` where 3D golden waiting-zone arrows looked like `16`)!
    if (col == LightColor::Yellow && val > 9) return -1;
    return (val >= 1 && val <= 199) ? val : -1;
}

struct DetectedBulb {
    LightColor color;
    ArrowDir dir;
    int cx, cy, rad;
    int rightEdge;
    bool carOccluded;
    int bubbleSeconds = -1;
    float dirConf = 1.0f;
};

void detectTrafficLights(const uint8_t* rgba, int w, int h, SceneMode mode, MapTheme theme, int turnCardBottomY,
                         bool intervalCapsuleActive,
                         std::vector<TrafficLightPhase>& outLights,
                         std::vector<IntersectionLightGroup>& outGroups,
                         bool isCompact123 = false, bool isSplitNav = false, int splitMapMaxX = 0) {
    outLights.clear();
    outGroups.clear();
    if (mode != SceneMode::AmapNavigating && mode != SceneMode::AmapCruise) return;

    std::vector<DetectedBulb> bulbs;

    const int maxScanY = isSplitNav ? 610 : ((mode == SceneMode::AmapNavigating) ? 632 : 665);
    const int minScanX = isCompact123 ? 132 : 220;
    const int maxScanX = isSplitNav ? std::min(1824, (splitMapMaxX > 800 ? splitMapMaxX - 16 : 1170)) : 1824;
    for (int y = 10; y <= maxScanY; y += 6) {
        for (int x = minScanX; x <= maxScanX; x += 6) {
            if (!isSplitNav && x >= 1790 && y > 410) continue;
            if (isInsideFixedAmapUiChrome(x, y, mode, turnCardBottomY, intervalCapsuleActive, isCompact123, isSplitNav, splitMapMaxX) && x < 1790) continue;

            LightColor col = classifyBulbOuterPixel(getPx(rgba, w, x, y));
            if (col == LightColor::None) continue;

            bool dup = false;
            for (const auto& b : bulbs) {
                if (std::abs(x - b.cx) <= b.rad + 10 && std::abs(y - b.cy) <= b.rad + 10) {
                    dup = true;
                    break;
                }
            }
            if (dup) continue;

            int minX = x, maxX = x, minY = y, maxY = y;
            for (int iter = 0; iter < 3; ++iter) {
                int midX = (minX + maxX) / 2;
                int midY = (minY + maxY) / 2;
                int nx0 = 9999, nx1 = -1, ny0 = 9999, ny1 = -1, colHits = 0;
                int winR = (iter == 0) ? 38 : 34;
                for (int sy = std::max(0, midY - winR); sy <= std::min(h - 10, midY + winR); sy += 2) {
                    for (int sx = std::max(150, midX - winR); sx <= std::min(w - 10, midX + winR); sx += 2) {
                        if (iter > 0 && ((sx - midX) * (sx - midX) + (sy - midY) * (sy - midY) > 34 * 34)) continue;
                        Pixel sp = getPx(rgba, w, sx, sy);
                        // Exclude 3D cyan-mint route ribbon (`sp.b >= 130 && sp.g - sp.b < 76`, e.g. `(15,196,139)` in `session_012525/frame_000032`)
                        // from expanding green bulb bbox!
                        if (classifyBulbOuterPixel(sp) == col &&
                            !(col == LightColor::Green && sp.b >= 114 && (int)sp.g - (int)sp.b < 76) &&
                            !(mode == SceneMode::AmapNavigating && col == LightColor::Red && sp.r < 122 &&
                              !(sp.r >= 96 && sp.g <= 36 && sp.b <= 44 && (int)sp.r - (int)sp.g >= 74))) {
                            colHits++;
                            if (sx < nx0) nx0 = sx;
                            if (sx > nx1) nx1 = sx;
                            if (sy < ny0) ny0 = sy;
                            if (sy > ny1) ny1 = sy;
                        } else if (matchesBulbTintedInterior(sp, col) &&
                                   !(col == LightColor::Green && sp.b >= 125 && (int)sp.g - (int)sp.b < 70)) {
                            colHits++;
                            // Compact dual-panel red bulbs (`Cruise`) AND emerald-cyan green bulbs (`ny0 <= 12` or `S8#738`/`012518#195` where
                            // the lower/mid bulb glass is `(0,111,75)`..`(26,188,133)`..`(14,206,177)` with `R <= 28`, while the 3D route ribbon
                            // underneath is brighter cyan-mint `G ~ 155..195, B ~ 115..165` — NEVER 3D route ribbons or highway gantry teal `(R~38..55, G~165..180)`!)
                            if ((mode == SceneMode::AmapCruise && col == LightColor::Red &&
                                 sp.r >= 88 && (int)sp.r - (int)sp.g >= 45 && (int)sp.r - (int)sp.b >= 28) ||
                                (col == LightColor::Green && ny0 <= 12 &&
                                 sp.g >= 98 && sp.r <= 36 && (int)sp.g - (int)sp.r >= 70 && (int)sp.g - (int)sp.b >= 28) ||
                                (col == LightColor::Green &&
                                 sp.g >= 184 && sp.r <= 28 && sp.b <= 178 && (int)sp.g - (int)sp.b >= 22) ||
                                (col == LightColor::Green &&
                                 sp.g >= 100 && sp.g <= 136 && sp.r <= 18 && sp.b >= 50 && sp.b <= 96 && (int)sp.g - (int)sp.b >= 24)) {
                                if (sx < nx0) nx0 = sx;
                                if (sx > nx1) nx1 = sx;
                                if (sy < ny0) ny0 = sy;
                                if (sy > ny1) ny1 = sy;
                            }
                        }
                    }
                }
                int minReqHits = (ny0 <= 12) ? 45 : 80;
                if (colHits < minReqHits || nx1 < nx0) { minX = maxX; break; }
                minX = nx0; maxX = nx1; minY = ny0; maxY = ny1;
            }

            int bw = maxX - minX + 1;
            int bh = maxY - minY + 1;
            // For green circular bubbles (`frame_000406` `(14)`) AND green capsule/dual bulbs (`session_012525/frame_000025`, `s094036/f511, f811..812, f1127..1132, f1032`, `s082838/f808..834`, `s094106/f1237`),
            // the bottom glass/rim transitions through dark emerald `(11,110,69)` (`G - B ~ 33..45`) to cyan rim `(19,205,180)` (`G - B >= 12`, `B = 150..185`), so scan up to `+36px` below `maxY` (`bh >= 28`)!
            if (col == LightColor::Green && bw >= 48 && bw <= 78 && bh >= 28 && bh < bw - 2 && maxY + 36 < h) {
                int midX = (minX + maxX) / 2;
                int scanEnd = std::min(h - 2, maxY + 36);
                for (int sy = maxY + 1; sy <= scanEnd; ++sy) {
                    bool botRim = false;
                    for (int ox : {0, -12, 12}) {
                        Pixel bp = getPx(rgba, w, std::clamp(midX + ox, 0, w - 1), sy);
                        if ((bp.g >= 150 && bp.r <= 50 && (int)bp.g - bp.r >= 110 && (int)bp.g - bp.b >= 12) ||
                            (bp.g >= 100 && bp.r <= 38 && (int)bp.g - bp.r >= 75 && (int)bp.g - bp.b >= 24)) {
                            botRim = true;
                            break;
                        }
                    }
                    if (botRim) {
                        Pixel pDeep = getPx(rgba, w, midX, std::min(h - 1, sy + 10));
                        bool continuesRibbon = (pDeep.g >= 150 && pDeep.r <= 55 && (int)pDeep.g - pDeep.r >= 105 && (int)pDeep.g - pDeep.b >= 25);
                        if (!continuesRibbon && (sy - minY + 1) <= bw + 8) maxY = sy;
                    }
                }
                bh = maxY - minY + 1;
            }
            bool topEdgeClipped = (minY <= 12 && bw >= 44 && bw <= 78 && bh >= 24 && bh <= 72);
            bool carOccludedCrescent = (!topEdgeClipped && minY >= 415 &&
                ((bh >= 44 && bh <= 78 && bw >= 12 && bw <= 62 && std::abs(bw - bh) > 8) ||
                 (minY >= 575 && bw >= 40 && bw <= 78 && bh >= 22 && bh <= 52)));
            // Reject hollow white speed-limit rings (`090804#1844, #1886, #2407`, `120242#1615`), red `'X'` lane marks (`090804#2183, #3186`, `120242#1621`),
            // and 3D compass `'北'` (`120242#1361`): a genuine car-occluded traffic-light crescent (`minY >= 415`) MUST have:
            //   1) Rich colored bulb glass on its unoccluded right half (`rightHalfCol >= 16` of 35 samples in `maxX-24..maxX-4, cy-16..cy+16`,
            //      eliminating thin `6px`-thick red speed-limit rings and tiny `'北'` strokes which have `<= 10`!), AND
            //   2) An enclosed dark capsule tray on its right (`maxX + 28`) bounded by BOTH top & bottom pill borders (`hasTopRim && hasBotRim`)!
            if (carOccludedCrescent) {
                int probeCy = (minY >= 575 && bh < 46) ? (minY + std::clamp(std::max(bw, bh) / 2, 28, 35)) : ((minY + maxY) / 2);
                int rightHalfCol = 0;
                for (int dy = -16; dy <= 16; dy += 4) {
                    for (int ox = 4; ox <= 20; ox += 4) {
                        Pixel rp = getPx(rgba, w, std::clamp(maxX - ox, 0, w - 1), std::clamp(probeCy + dy, 0, h - 1));
                        if (classifyBulbOuterPixel(rp) == col || matchesBulbTintedInterior(rp, col)) rightHalfCol++;
                    }
                }
                auto hasBoundedSideTray = [&](int px) -> bool {
                    if (px < 160 || px >= w - 20) return false;
                    int midL = lumOf(getPx(rgba, w, px, std::clamp(probeCy, 0, h - 1)));
                    if (!isCapsuleDarkBg(getPx(rgba, w, px, std::clamp(probeCy, 0, h - 1)), theme)) return false;
                    bool topRim = false, botRim = false;
                    for (int dy = 22; dy <= 38; ++dy) {
                        if (probeCy - dy >= 0) {
                            int tl = lumOf(getPx(rgba, w, px, probeCy - dy));
                            if (tl >= 72 && tl >= midL + 16) topRim = true;
                        }
                        if (probeCy + dy < h) {
                            int bl = lumOf(getPx(rgba, w, px, probeCy + dy));
                            if (bl >= 65 && bl >= midL + 14) botRim = true;
                        }
                    }
                    return topRim && botRim;
                };
                if (rightHalfCol < 15 || (!hasBoundedSideTray(maxX + 26) && !(minY >= 575 && hasBoundedSideTray(minX - 26)))) {
                    carOccludedCrescent = false;
                }
            }
            if (!topEdgeClipped && !carOccludedCrescent &&
                (bw < 44 || bw > 78 || bh < 44 || bh > 78 || std::abs(bw - bh) > 14)) continue;

            int rad = topEdgeClipped ? std::clamp(bw / 2, 26, 36)
                    : (carOccludedCrescent ? std::clamp(std::max(bw, bh) / 2, 28, 35) : ((bw + bh) / 4));
            int cx = carOccludedCrescent ? (maxX - rad) : ((minX + maxX) / 2);
            int cy = topEdgeClipped ? std::max(14, maxY - rad)
                   : ((minY >= 575 && bh < 46) ? (minY + rad) : ((minY + maxY) / 2));
            // In Cruise mode, reject far-off-road parallel-street capsules in the extreme left/right map margins (`cx < 480 || cx > 1640`,
            // e.g. `s082838 f910` `(259, 563)` ~850px left of car, and `s082838 f839` `(1676, 233)` ~530px right of road near `停车推荐`)!
            if (mode == SceneMode::AmapCruise && (cx < 480 || cx > 1640)) continue;

            if (col == LightColor::Green && cy >= 400 && maxX + 55 < w) {
                int trueMaxX = maxX;
                for (int sx = minX + 12; sx <= std::min(w - 20, maxX + 36); ++sx) {
                    int darkCenter = 0;
                    bool anyRimGreen = false;
                    for (int sy = std::max(10, cy - 14); sy <= std::min(h - 10, cy + 14); sy += 4) {
                        Pixel sp = getPx(rgba, w, sx, sy);
                        if (isCapsuleDarkBg(sp, theme)) darkCenter++;
                        if (classifyBulbOuterPixel(sp) == col && (int)sp.g - (int)sp.b >= 36) {
                            anyRimGreen = true;
                        }
                    }
                    if (anyRimGreen) {
                        trueMaxX = sx;
                    } else if (sx > maxX - 6 && darkCenter >= 5) {
                        break;
                    }
                }

                int rightCapHits = 0, rightCapTot = 0;
                for (int sy = std::max(0, cy - 16); sy <= std::min(h - 2, cy + 16); sy += 4) {
                    for (int sx = trueMaxX + 8; sx <= std::min(w - 2, trueMaxX + 72); sx += 6) {
                        rightCapTot++;
                        if (isCapsuleDarkBg(getPx(rgba, w, sx, sy), theme)) rightCapHits++;
                    }
                }
                if (rightCapTot > 0 && rightCapHits * 100 / rightCapTot >= 60) {
                    // Verify bounded capsule top & bottom bright pill outline (`lum >= 115`) so open dark road asphalt NEVER triggers `carOccludedCrescent`!
                    int probeX = std::min(w - 4, trueMaxX + 26);
                    int capTop = -1, capBot = -1;
                    bool hasBrightTopRim = false, hasBrightBotRim = false;
                    for (int sy = cy; sy >= std::max(8, cy - 42); --sy) {
                        Pixel sp = getPx(rgba, w, probeX, sy);
                        if (isCapsuleDarkBg(sp, theme)) capTop = sy;
                        else if (lumOf(sp) >= 115) { hasBrightTopRim = true; break; }
                    }
                    for (int sy = cy; sy <= std::min(h - 2, cy + 42); ++sy) {
                        Pixel sp = getPx(rgba, w, probeX, sy);
                        if (isCapsuleDarkBg(sp, theme)) capBot = sy;
                        else if (lumOf(sp) >= 115) { hasBrightBotRim = true; break; }
                    }
                    if (capTop >= 0 && capBot >= 0 && capBot - capTop >= 38 && capBot - capTop <= 72 &&
                        (hasBrightTopRim || hasBrightBotRim)) {
                        maxX = trueMaxX;
                        cy = (capTop + capBot) / 2;
                        rad = std::clamp((capBot - capTop + 4) / 2, 28, 35);
                        cx = maxX - rad;
                        int leftBulbGreen = 0;
                        for (int dy = -12; dy <= 12; dy += 6) {
                            Pixel lp = getPx(rgba, w, std::max(0, cx - rad / 2), std::clamp(cy + dy, 0, h - 1));
                            if (classifyBulbOuterPixel(lp) == col || matchesBulbTintedInterior(lp, col)) leftBulbGreen++;
                        }
                        if (leftBulbGreen <= 2) {
                            carOccludedCrescent = true;
                        }
                        for (const auto& b : bulbs) {
                            if (std::abs(cx - b.cx) <= 34 && std::abs(cy - b.cy) <= 34) { dup = true; break; }
                        }
                        if (dup) continue;
                    } else if (carOccludedCrescent) {
                        continue; // Reject unbounded dark asphalt!
                    }
                } else if (carOccludedCrescent) {
                    continue;
                }
            }
            // In Navigating mode (`S8#742` `[↑ 52]` at top-right `cx=1751, cy=43`, or `S8#738` `[71 ←]` at `cx=1771, cy=259`),
            // only mask `x >= 1790` when `cy >= 88` (since Amap's right traffic-progress bar & buttons sit at `x >= 1825, y >= 88`,
            // while top-right `高德鹰眼守护` shield at `x=1852..1895, y=28..76` is tiny blue-white and NEVER red/green)!
            const int maxBulbCx = (cy <= 88) ? 1835 : ((cy <= 420) ? 1825 : 1788);
            if (isInsideFixedAmapUiChrome(cx, cy, mode, turnCardBottomY, intervalCapsuleActive, isCompact123, isSplitNav, splitMapMaxX) && cx >= maxBulbCx) continue;
            if (!isSplitNav && mode == SceneMode::AmapNavigating && cx <= (isCompact123 ? 684 : AmapFixedLayout::kNavCardMaxX + 10) && cy <= turnCardBottomY + 12) continue;
            if (!isSplitNav && mode == SceneMode::AmapNavigating && cx <= (isCompact123 ? 560 : AmapFixedLayout::kBottomLeftOverlayMaxX) && cy >= AmapFixedLayout::kBottomLeftOverlayMinY) continue;
            if (!isSplitNav && mode == SceneMode::AmapNavigating && intervalCapsuleActive &&
                cx >= (isCompact123 ? 704 : AmapFixedLayout::kIntervalBoxX0) && cx <= (isCompact123 ? 842 : AmapFixedLayout::kIntervalBoxX1) &&
                cy >= AmapFixedLayout::kIntervalBoxY0 && cy <= AmapFixedLayout::kIntervalBoxY1) continue;
            if (mode == SceneMode::AmapNavigating && cy >= (isSplitNav ? 612 : AmapFixedLayout::kBottomRoadBarMinY)) continue;
            if (!isSplitNav && mode == SceneMode::AmapNavigating && cx >= (isCompact123 ? 692 : 830) && cx <= (isCompact123 ? 866 : 1004) && cy <= 165) continue;
            if (isSplitNav && (cx >= (splitMapMaxX > 800 ? splitMapMaxX - 10 : 1176) || (cx <= 315 && cy <= 185))) continue;
            if (cx < (isCompact123 ? 130 : 160) || cx >= maxBulbCx || cy >= h - 18) continue;

            // Reject solid red `多人被拍` / `应急车道` horizontal warning banners (`f3214 @(1787,376)` & `f3551 @(1564,104)`)
            // AND `下轮 ↑153` dark-crimson next-cycle sub-rows attached underneath a primary green/yellow traffic-light capsule (`s104112 f0885 @(1477,340)`):
            if (col == LightColor::Red) {
                int maxRedRow = 0;
                for (int dy : {-18, -14, 14, 18}) {
                    int rr = 0;
                    for (int dx = -44; dx <= 44; dx += 8) {
                        Pixel p = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), std::clamp(cy + dy, 0, h - 1));
                        if (p.r >= 185 && p.g <= 48 && p.b <= 48 && (int)p.r - (int)p.g >= 140) rr++;
                    }
                    if (rr > maxRedRow) maxRedRow = rr;
                }
                if (maxRedRow >= 6) continue;

                // Check if this red candidate is the lower `下轮 🔴↑153` preview row directly beneath a primary Green/Yellow capsule (`cy - 92 .. cy - 26`)!
                // Require `bw <= 54 && bh <= 54` (since a `下轮` mini-icon is a tiny `24..38px` dot, NEVER a full `64..72px` primary `[↑ 3]` bulb
                // that happens to sit near a 3D green route ribbon in `S1#266` or a far green bubble in `S7#196`!)
                // Check if this red candidate is the lower `下轮 🔴↑153` preview row directly beneath a primary Green/Yellow capsule (`cy - 92 .. cy - 26`)!
                // Note: `maroonWideCols >= 8` ONLY occurs on horizontal `下轮` sub-row maroon backgrounds (`S9#885 @(1477,340)`), NEVER on primary bulbs (`S1#266`, `S7#196`)!
                if (cy >= 48) {
                    int maroonWideCols = 0;
                    for (int dx = -56; dx <= 56; dx += 8) {
                        Pixel mp = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), std::clamp(cy + 10, 0, h - 1));
                        if (mp.r >= 60 && mp.r <= 125 && mp.g <= 24 && mp.b <= 30 && (int)mp.r - mp.g >= 45) maroonWideCols++;
                    }
                    if (maroonWideCols >= 8) continue;
                    if (bw <= 56 && bh <= 56) {
                        int upperGreenYellow = 0;
                        for (int uy = std::max(4, cy - 92); uy <= cy - 26; uy += 6) {
                            for (int ux = std::max(160, cx - 50); ux <= std::min(w - 10, cx + 50); ux += 8) {
                                Pixel up = getPx(rgba, w, ux, uy);
                                if (up.b >= 122 && (int)up.g - (int)up.b < 65) continue;
                                LightColor uc = classifyBulbOuterPixel(up);
                                if (uc == LightColor::Green || uc == LightColor::Yellow) upperGreenYellow++;
                            }
                        }
                        if (upperGreenYellow >= 6) continue;
                    }
                }
            }

            // Reject rectangular green highway gantry guide signs (`[Sxx 出口指路牌]`):
            if (col == LightColor::Green) {
                int flatSignTeal = 0, discSamples = 0;
                for (int dy = -22; dy <= 22; dy += 4) {
                    if (cy + dy < 2 || cy + dy >= h - 2) continue;
                    for (int dx = -22; dx <= 22; dx += 4) {
                        if (dx * dx + dy * dy > 23 * 23) continue;
                        discSamples++;
                        Pixel gp = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), cy + dy);
                        if (gp.b >= 122 && gp.g >= 155 && gp.g <= 198 && gp.r <= 58 && (int)gp.g - (int)gp.b <= 58) {
                            flatSignTeal++;
                        }
                    }
                }
                if (discSamples > 0 && flatSignTeal * 100 / discSamples >= 42) {
                    int neutralCapL = 0, neutralCapR = 0;
                    for (int dx = 38; dx <= 80; dx += 7) {
                        Pixel pl = getPx(rgba, w, std::max(0, cx - dx), std::clamp(cy, 4, h - 5));
                        Pixel pr = getPx(rgba, w, std::min(w - 1, cx + dx), std::clamp(cy, 4, h - 5));
                        if (lumOf(pl) <= 78 && (int)pl.b - (int)pl.r <= 34 && (int)pl.g - (int)pl.r <= 24) neutralCapL++;
                        if (lumOf(pr) <= 78 && (int)pr.b - (int)pr.r <= 34 && (int)pr.g - (int)pr.r <= 24) neutralCapR++;
                    }
                    if (neutralCapL < 4 && neutralCapR < 4) continue;
                }
            }

            // Reject hollow rings, ego-car rear roof/taillights (`f2203, f2508`, `fillPct <= 17%`), and red `'X'` closed-lane marks:
            // Every genuine luminous bulb (`!carOccludedCrescent`) has `>= 24%` colored disc fill inside `r <= 21`!
            if (!carOccludedCrescent) {
                int discHits = 0, discTot = 0;
                for (int dy = -20; dy <= 20; dy += 4) {
                    if (cy + dy < 2 || cy + dy >= h - 2) continue;
                    for (int dx = -20; dx <= 20; dx += 4) {
                        if (dx * dx + dy * dy > 21 * 21) continue;
                        discTot++;
                        Pixel dp = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), cy + dy);
                        if (classifyBulbOuterPixel(dp) == col || matchesBulbTintedInterior(dp, col)) discHits++;
                    }
                }
                if (discTot > 0 && discHits * 100 / discTot < 24) continue;
            }

            // 1b) Reject 3D green/red route ribbons on the road AND multi-bulb vertical poles (`frame_000430`, `frame_000615`):
            //     For `cy >= 400` where the bulb sits beside the green route ribbon on the left, probe above/below at `maxX - 14` (right side of bulb, away from route ribbon!).
            //     Note: NEVER mistake white/silver road zebra markings (`lum >= 125, max-min <= 30` in `s094036 f580..586` `(162,172,176)`) for a colored route ribbon —
            //     `matchesBulbTintedInterior` has a grey-halo fallback (`max-min <= 42`), so use `matchesStrongBulbColor` (strictly chromatic!) for `pAbove`/`pBelow`/`pRightOut`/`pLeftOut`!
            auto matchesStrongBulbColor = [&](Pixel p) -> bool {
                if (col == LightColor::Green && p.b >= 140 && (int)p.g - (int)p.b < 72) return false;
                if (classifyBulbOuterPixel(p) == col) return true;
                switch (col) {
                    case LightColor::Red:    return p.r >= 95 && p.r > p.g + 42 && p.r > p.b + 42 && p.g <= 115 && p.b <= 115;
                    case LightColor::Green:  return p.g >= 92 && p.g > p.r + 34 && p.g > p.b + 8 && p.r <= 115;
                    case LightColor::Yellow: return p.r >= 115 && p.g >= 68 && p.b <= 95 && (int)p.r - (int)p.g >= 34 && p.r > p.b + 48;
                    default: return false;
                }
            };
            if (maxX + 6 < w) {
                Pixel pRightOut = getPx(rgba, w, maxX + 6, cy);
                bool rightIsRibbon = (col == LightColor::Green && pRightOut.b >= 114 && (int)pRightOut.g - (int)pRightOut.b < 55);
                bool savedByLeftCapsule = (col == LightColor::Red && minX >= 72 &&
                                           isCapsuleDarkBg(getPx(rgba, w, minX - 28, cy), theme) &&
                                           isCapsuleDarkBg(getPx(rgba, w, minX - 52, cy), theme) &&
                                           (maxX + 18 >= w || !matchesStrongBulbColor(getPx(rgba, w, maxX + 18, cy))));
                if (!isCapsuleDarkBg(pRightOut) && !rightIsRibbon && !savedByLeftCapsule && matchesStrongBulbColor(pRightOut)) continue;
                // Also reject wide horizontal red warning banners (`s012525 f395..405` `[多人被拍 60米 🚦 车道]` where a white
                // circle inside the banner split the red pill into left & right red halves separated by `55..85px` of white circle!).
                // Note: NEVER mistake red anti-aliased LED glow inside a dark right-side capsule (`s011532 f628` `[🔴↑ 101]` where `'1'` at
                // `maxX + 26` is `(133,56,64)` surrounded by `isCapsuleDarkBg` at `maxX + 14` & `maxX + 38`!) for a solid red warning banner
                // (a genuine red banner is bright solid red `p.r >= 155 && p.r > p.g + 65 && p.r > p.b + 65`)!
                if (col == LightColor::Red && maxX + 42 < w && minX >= 42) {
                    int redBannerL = 0, redBannerR = 0;
                    for (int ox : {-38, -26, -14}) {
                        int tx = minX + ox;
                        if (tx >= 0 && tx < w) {
                            Pixel bp = getPx(rgba, w, tx, cy);
                            if (bp.r >= 155 && bp.r > bp.g + 65 && bp.r > bp.b + 65 && bp.g <= 95 && bp.b <= 95) redBannerL++;
                        }
                    }
                    for (int ox : {14, 26, 38}) {
                        int tx = maxX + ox;
                        if (tx >= 0 && tx < w) {
                            Pixel bp = getPx(rgba, w, tx, cy);
                            if (bp.r >= 155 && bp.r > bp.g + 65 && bp.r > bp.b + 65 && bp.g <= 95 && bp.b <= 95) redBannerR++;
                        }
                    }
                    // Require solid red banner extension (`>= 2` of 3 probes on the SAME side!) so 1 isolated anti-aliased digit halo
                    // on the left (`S2#500` `[135 ←]`) + 1 distant road/pin pixel on the right NEVER falsely cancels a real bulb!
                    if (redBannerL >= 2 || redBannerR >= 2) continue;
                }
            }
            if (!carOccludedCrescent && !topEdgeClipped && cy < 400 && minX - 6 >= 0) {
                Pixel pLeftOut = getPx(rgba, w, minX - 6, cy);
                if (!isCapsuleDarkBg(pLeftOut) && !(col == LightColor::Green && pLeftOut.b >= 140) && matchesStrongBulbColor(pLeftOut)) continue;
            }
            // Reject wide dark-crimson congestion road ribbons (`s104112 f2756` `@(1345,598)` where both left `minX-10` AND right `maxX+10`
            // are dark maroon `R >= 92 && R - G >= 38 && R - B >= 38` instead of neutral dark capsule grey `|R - B| <= 24`!):
            if (col == LightColor::Red && cy >= 400 && minX >= 14 && maxX + 14 < w) {
                Pixel pL = getPx(rgba, w, minX - 10, cy);
                Pixel pR = getPx(rgba, w, maxX + 10, cy);
                bool maroonL = (pL.r >= 90 && (int)pL.r - (int)pL.g >= 36 && (int)pL.r - (int)pL.b >= 36);
                bool maroonR = (pR.r >= 90 && (int)pR.r - (int)pR.g >= 36 && (int)pR.r - (int)pR.b >= 36);
                if (maroonL && maroonR) continue;
            }
            int vCheckX = (carOccludedCrescent || (col == LightColor::Green && cy >= 400)) ? (maxX - 14) : cx;
            if (cy - rad - 10 >= 0) {
                Pixel pAbove = getPx(rgba, w, vCheckX, cy - rad - 10);
                if (matchesStrongBulbColor(pAbove)) {
                    bool savedByCapsule = false;
                    // Only save a genuine traffic-light capsule when `minX - 36` is an ENCLOSED dark capsule (`topRim && botRim`),
                    // NEVER open dark map asphalt next to a vertical red congestion ribbon (`s104112 f2756` `@(1320,632)`)!
                    if (col == LightColor::Red && cy - rad - 28 >= 0 && minX - 70 >= 0) {
                        Pixel pFarAbove = getPx(rgba, w, vCheckX, cy - rad - 28);
                        if (!matchesStrongBulbColor(pFarAbove) && isCapsuleDarkBg(getPx(rgba, w, minX - 36, cy))) {
                            bool tRim = false, bRim = false;
                            for (int dy = 14; dy <= 38; ++dy) {
                                if (cy - dy >= 0 && lumOf(getPx(rgba, w, minX - 36, cy - dy)) >= 115) tRim = true;
                                if (cy + dy < h && lumOf(getPx(rgba, w, minX - 36, cy + dy)) >= 115) bRim = true;
                            }
                            if (tRim && bRim) savedByCapsule = true;
                        }
                    }
                    if (!savedByCapsule) continue;
                }
            }
                if (cy + rad + 12 < h) {
                    Pixel pBelow = getPx(rgba, w, vCheckX, cy + rad + 12);
                    // Do NOT reject a primary Green/Yellow capsule (`S8#738` `[71 ←]`, `012518#195` `[12 🟢←]`) just because
                    // a secondary `"下轮 🔴141"` preview row OR the 3D green navigation route ribbon sits below the bulb
                    // when an enclosed horizontal dark capsule sits on its left or right!
                    bool greenWithSideCap = (col == LightColor::Green &&
                                             ((minX >= 72 && isCapsuleDarkBg(getPx(rgba, w, minX - 28, cy), theme) &&
                                               isCapsuleDarkBg(getPx(rgba, w, minX - 52, cy), theme)) ||
                                              (maxX + 72 < w && isCapsuleDarkBg(getPx(rgba, w, maxX + 28, cy), theme) &&
                                               isCapsuleDarkBg(getPx(rgba, w, maxX + 52, cy), theme))));
                    if (!isCapsuleDarkBg(pBelow, theme) && !greenWithSideCap && matchesStrongBulbColor(pBelow)) {
                        continue;
                    }
                }

            // 2) Reject hollow white speed-limit rings AND cyan-blue 3D lane chevrons (`frame_000426` where center is light blue `181,214,232`):
            //    Note: standalone circular countdown bubbles (`(62)` in `frame_000320`) have thick white digits covering up to 5 of the 8 `0.58 * rad` probes,
            //    so also count `0.78 * rad` outer glass ring (`tintedOuterHits`) while still rejecting white speed-limit interiors (`whiteBgHits >= 5`)!
            if (!carOccludedCrescent && !topEdgeClipped) {
                int tintedHits = 0, tintedOuterHits = 0, whiteBgHits = 0, cyanRoadHits = 0;
                int rCheck = (int)(rad * 0.58f);
                int rOuter = std::max(rCheck + 2, (int)(rad * 0.80f));
                static constexpr int kCos8[8] = {100, 71, 0, -71, -100, -71, 0, 71};
                static constexpr int kSin8[8] = {0, 71, 100, 71, 0, -71, -100, -71};
                for (int k = 0; k < 8; ++k) {
                    Pixel sp = getPx(rgba, w, cx + (rCheck * kCos8[k]) / 100, cy + (rCheck * kSin8[k]) / 100);
                    Pixel op = getPx(rgba, w, std::clamp(cx + (rOuter * kCos8[k]) / 100, 0, w - 1),
                                              std::clamp(cy + (rOuter * kSin8[k]) / 100, 0, h - 1));
                    if (classifyBulbOuterPixel(sp) == col || matchesBulbTintedInterior(sp, col)) tintedHits++;
                    else if (lumOf(sp) >= 200 && std::min({sp.r, sp.g, sp.b}) >= 185) whiteBgHits++;
                    if (classifyBulbOuterPixel(op) == col || matchesBulbTintedInterior(op, col)) tintedOuterHits++;
                    if (col == LightColor::Green && (int)sp.b - (int)sp.g >= 8 &&
                        !(lumOf(sp) >= 195 && std::min({sp.r, sp.g, sp.b}) >= 180)) {
                        cyanRoadHits++;
                    }
                }
                int diagColCorners = 0;
                for (int dyS : {-1, 1}) {
                    for (int dxS : {-1, 1}) {
                        Pixel cp = getPx(rgba, w, std::clamp(cx + dxS * (rad - 1), 0, w - 1),
                                                  std::clamp(cy + dyS * (rad - 1), 0, h - 1));
                        // Ignore white/grey leader lines (`s094106 f414, f447, f485, f586`) and 3D cyan-mint navigation route ribbons (`B >= 130 && G - B < 76`) at diagonal corners!
                        if ((classifyBulbOuterPixel(cp) == col && !(col == LightColor::Green && cp.b >= 130 && (int)cp.g - (int)cp.b < 76)) ||
                            (matchesBulbTintedInterior(cp, col) && !(col == LightColor::Green && cp.b >= 135 && (int)cp.g - (int)cp.b < 70))) {
                            diagColCorners++;
                        }
                    }
                }
                if ((tintedHits < 4 && (tintedOuterHits < 5 || whiteBgHits >= 6)) ||
                    cyanRoadHits >= 2 || diagColCorners >= 3) continue;
            }

            for (const auto& b : bulbs) {
                if (std::abs(cx - b.cx) <= 34 && std::abs(cy - b.cy) <= 34) {
                    dup = true;
                    break;
                }
            }
            if (dup) continue;

            ArrowDir dir = ArrowDir::Straight;
            int bubbleSeconds = -1;
            float dirConf = 0.85f;
            if (carOccludedCrescent) {
                int darkCnt = 0, totCnt = 0;
                for (int sy = std::max(0, cy - rad + 10); sy <= std::min(h - 2, cy + rad - 10); sy += 3) {
                    for (int sx = maxX + 4; sx <= std::min(w - 2, maxX + 75); sx += 3) {
                        totCnt++;
                        if (isCapsuleDarkBg(getPx(rgba, w, sx, sy), theme)) darkCnt++;
                    }
                }
                if (totCnt == 0 || darkCnt * 100 / totCnt < 55) continue;
                dir = ArrowDir::Straight;
                dirConf = 0.30f;
            } else if (topEdgeClipped) {
                // Top-edge clipped bulb (`frame_000611..000613` `[ 26..24 🔴↑ ]`, `frame_000453..000466` `[ 🟢← 40..30 ]`, or standalone bubble `frame_000433..000438` `(60..55)` at `y = 0..66`):
                bool hasSideCap = false;
                for (int side : {-1, 1}) {
                    int sx0 = (side < 0) ? (minX - 74) : (maxX + 8);
                    int sx1 = (side < 0) ? (minX - 8)  : (maxX + 74);
                    int dHits = 0, tot = 0, botRim = 0;
                    for (int sx = sx0; sx <= sx1; sx += 6) {
                        if (sx < 0 || sx >= w) continue;
                        for (int sy = 4; sy <= std::max(8, maxY - 6); sy += 4) {
                            tot++;
                            if (isCapsuleDarkBg(getPx(rgba, w, sx, sy), theme)) dHits++;
                        }
                        for (int dr = -4; dr <= 5; ++dr) {
                            if (lumOf(getPx(rgba, w, sx, std::clamp(maxY + dr, 0, h - 1))) >= 90) { botRim++; break; }
                        }
                    }
                    int digX0 = (side < 0) ? (cx - rad - 110) : (cx + rad + 6);
                    int digX1 = (side < 0) ? (cx - rad - 6)   : (cx + rad + 108);
                    if (tot > 0 && dHits * 100 / tot >= 55 &&
                        (botRim >= 4 || read7SegNumberInBox(rgba, w, h, digX0, 0, digX1, std::min(h - 1, maxY + 4), theme) >= 0)) {
                        hasSideCap = true;
                    }
                }
                // Evaluate `readCircularBubbleSeconds` FIRST even for top-clipped standalone circular bubbles (`s094106 f377` `(53)` at `y=0..56`
                // over dark night sky where `hasSideCap` saw dark sky on the side and misread `(53)` as `[→ 66]`)!
                int bSecTop = readCircularBubbleSeconds(rgba, w, h, cx, std::max(26, maxY - rad + 2), rad, col);
                if (bSecTop >= 0) {
                    int sR = read7SegNumberInBox(rgba, w, h, cx + rad + 6, 0, cx + rad + 106, std::min(h - 1, maxY + 4), theme);
                    int sL = read7SegNumberInBox(rgba, w, h, cx - rad - 108, 0, cx - rad - 6, std::min(h - 1, maxY + 4), theme);
                    if (sR < 0 && sL < 0) {
                        dir = ArrowDir::Circle;
                        bubbleSeconds = bSecTop;
                        dirConf = 0.75f;
                    }
                }
                if (bubbleSeconds < 0 && !hasSideCap) {
                    continue;
                } else if (bubbleSeconds < 0) {
                    int cyCenter = std::max(14, maxY - rad);
                    bool fullOk = (cyCenter >= 26) && classifyBulbArrow(rgba, w, cx, cyCenter, rad, dir, &dirConf, mode);
                    if (!fullOk) {
                        int stemHits = 0, lowerCenterStem = 0, lowerOuterPx = 0, maxMidHRun = 0, maxAnyHRun = 0;
                        int shaftStartY = std::max(10, cyCenter + 5);
                        int midCutY = std::max(0, cyCenter - 16);
                        int minMidWhiteX = 9999, maxMidWhiteX = -1;
                        for (int sy = 0; sy <= std::max(8, maxY - 5); ++sy) {
                            int run = 0;
                            for (int dx = -rad + 6; dx <= rad - 6; ++dx) {
                                Pixel sp = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), sy);
                                if (lumOf(sp) >= 180 && sp.b >= 145) {
                                    run++;
                                    if (run > maxAnyHRun) maxAnyHRun = run;
                                    if (sy >= midCutY && sy <= cyCenter + 5 && run > maxMidHRun) maxMidHRun = run;
                                    if (sy <= cyCenter + 8) {
                                        if (dx < minMidWhiteX) minMidWhiteX = dx;
                                        if (dx > maxMidWhiteX) maxMidWhiteX = dx;
                                    }
                                    if (std::abs(dx) <= 4) {
                                        stemHits++;
                                        if (sy >= shaftStartY) lowerCenterStem++;
                                    } else if (sy >= shaftStartY + 3 && std::abs(dx) >= 8) {
                                        lowerOuterPx++;
                                    }
                                } else {
                                    run = 0;
                                }
                            }
                        }
                        dirConf = 0.78f;
                        if (lowerCenterStem >= 14 && lowerOuterPx <= 8 && stemHits >= 24 && maxAnyHRun <= 22) {
                            dir = ArrowDir::Straight;
                        } else if ((maxMidHRun >= 20 || (maxAnyHRun >= 20 && lowerCenterStem <= 12)) && lowerCenterStem < 16) {
                            // Measure vertical white span at the LEFT tip (`minMidWhiteX + 4..7`) vs RIGHT tip (`maxMidWhiteX - 7..4`):
                            // Left arrow `←` has flared vertical wings on the LEFT (`leftTipV >> rightTipV`), while Right arrow `→` has flared wings on the RIGHT!
                            int leftTipV = 0, rightTipV = 0;
                            if (maxMidWhiteX > minMidWhiteX + 12) {
                                for (int sy = 0; sy <= std::max(8, maxY - 5); ++sy) {
                                    bool lOn = false, rOn = false;
                                    for (int ox = 2; ox <= 6; ++ox) {
                                        Pixel pl = getPx(rgba, w, std::clamp(cx + minMidWhiteX + ox, 0, w - 1), sy);
                                        Pixel pr = getPx(rgba, w, std::clamp(cx + maxMidWhiteX - ox, 0, w - 1), sy);
                                        if (lumOf(pl) >= 180 && pl.b >= 145) lOn = true;
                                        if (lumOf(pr) >= 180 && pr.b >= 145) rOn = true;
                                    }
                                    if (lOn) leftTipV++;
                                    if (rOn) rightTipV++;
                                }
                            }
                            dir = (leftTipV >= rightTipV) ? ArrowDir::Left : ArrowDir::Right;
                        } else if (stemHits >= 26) {
                            dir = ArrowDir::Straight;
                        } else {
                            continue;
                        }
                    }
                }
            } else {
                // Evaluate `readCircularBubbleSeconds` FIRST for standalone circular countdown bubbles (`(67)` in `s094036 f315`, `(48)` in `s082838 f589`)!
                // Over night skyline buildings (`f315`), `classifyBulbArrow` can otherwise mistake `(67)`'s vertical white digit stems for `ArrowDir::Circle` (`bSec == -1`),
                // whereas a genuine arrow/gloss capsule (`[23 🔴]`, `[↑ 36]`) NEVER decodes a valid 2-digit/centered 7-seg number inside the colored circle!
                int bSecPre = readCircularBubbleSeconds(rgba, w, h, cx, cy, rad, col);
                if (bSecPre >= 0) {
                    auto validSideCapSec = [&](int sx0, int sx1) -> int {
                        int sv = read7SegNumberInBox(rgba, w, h, sx0, std::max(0, cy - rad + 1), sx1, std::min(h - 1, cy + rad - 1), theme);
                        if (sv < 0) return -1;
                        // Verify real horizontal capsule dark interior (`darkH >= 58%`) before letting a side read override a verified 7-seg bubble
                        // (`s094106 f912` where `'终'` pin read `7`, or `S8#398` where daytime bridge text `(36,100,135)` read `>= 10` next to `(105)` bubble!)
                        int darkH = 0, totH = 0, topR = 0, botR = 0;
                        for (int sx = sx0 + 8; sx <= sx1 - 12; sx += 6) {
                            if (sx < 0 || sx >= w) continue;
                            for (int sy = std::max(0, cy - rad + 8); sy <= std::min(h - 2, cy + rad - 8); sy += 4) {
                                totH++;
                                if (isCapsuleDarkBg(getPx(rgba, w, sx, sy), theme)) darkH++;
                            }
                            bool tHit = false, bHit = false;
                            for (int dr = -4; dr <= 4; ++dr) {
                                int midLum = lumOf(getPx(rgba, w, sx, std::clamp(cy, 0, h - 1)));
                                int tl = lumOf(getPx(rgba, w, sx, std::clamp(cy - rad + dr, 0, h - 1)));
                                int bl = lumOf(getPx(rgba, w, sx, std::clamp(cy + rad + dr, 0, h - 1)));
                                if (tl >= 75 && tl >= midLum + 18) tHit = true;
                                if (bl >= 68 && bl >= midLum + 16) bHit = true;
                            }
                            if (tHit) topR++;
                            if (bHit) botR++;
                        }
                        if (sv >= 10) {
                            return (totH > 0 && darkH * 100 / totH >= 52) ? sv : -1;
                        }
                        if (totH == 0 || darkH * 100 / totH < 65 || topR < 4 || botR < 4) return -1;
                        return sv;
                    };
                    int sideSecR = validSideCapSec(cx + rad + 6, cx + rad + 106);
                    int sideSecL = validSideCapSec(cx - rad - 108, cx - rad - 6);
                    if (sideSecR < 0 && sideSecL < 0) {
                        dir = ArrowDir::Circle;
                        bubbleSeconds = bSecPre;
                        dirConf = 0.75f;
                    }
                }
                if (bubbleSeconds < 0 && !classifyBulbArrow(rgba, w, cx, cy, rad, dir, &dirConf, mode)) {
                    {
                        auto hasRealHorizontalCapsule = [&](int sideSign) -> bool {
                            if (!isSplitNav && mode == SceneMode::AmapNavigating && sideSign < 0 && cx <= 1055 && cy <= 175) return false;
                            if (isSplitNav && sideSign < 0 && cx <= 425 && cy <= 190) return false;
                            int xStart = (sideSign < 0) ? (minX - 82) : (maxX + 8);
                            int xEnd   = (sideSign < 0) ? (minX - 8)  : (maxX + 82);
                            int darkHits = 0, tot = 0, topRim = 0, botRim = 0, roadStripeCols = 0;
                            for (int sx = xStart; sx <= xEnd; sx += 6) {
                                if (sx < 0 || sx >= w) continue;
                                int colBright = 0;
                                for (int sy = std::max(0, cy - rad + 8); sy <= std::min(h - 2, cy + rad - 8); sy += 4) {
                                    tot++;
                                    Pixel sp = getPx(rgba, w, sx, sy);
                                    if (isCapsuleDarkBg(sp, theme)) darkHits++;
                                    if (lumOf(sp) >= 135 && sp.b >= sp.r + 18) colBright++;
                                }
                                if (colBright >= 6) roadStripeCols++;
                                bool tHit = false, bHit = false;
                                for (int dr = -5; dr <= 5; ++dr) {
                                    int ty = std::clamp(cy - rad + dr, 0, h - 1);
                                    int by = std::clamp(cy + rad + dr, 0, h - 1);
                                    if (!tHit && lumOf(getPx(rgba, w, sx, ty)) >= 80) tHit = true;
                                    if (!bHit && lumOf(getPx(rgba, w, sx, by)) >= 68) bHit = true;
                                }
                                if (tHit) topRim++;
                                if (bHit) botRim++;
                            }
                            if (tot == 0 || darkHits * 100 / tot < 62 || roadStripeCols >= 3) return false;
                            int digX0 = (sideSign < 0) ? (cx - rad - 110) : (cx + rad + 6);
                            int digX1 = (sideSign < 0) ? (cx - rad - 6)   : (cx + rad + 108);
                            if (read7SegNumberInBox(rgba, w, h, digX0, std::max(0, cy - rad + 1), digX1, std::min(h - 1, cy + rad - 1), theme) >= 0) {
                                return true;
                            }
                            return (cy - rad <= 5) ? (botRim >= 4) : (topRim >= 4 && botRim >= 4);
                        };
                        bool realLeftCap  = hasRealHorizontalCapsule(-1);
                        bool realRightCap = hasRealHorizontalCapsule(+1);
                        int centerGloss = 0, darkNonBulbInDisc = 0, totInDisc = 0;
                        int rDiscCheck = std::max(16, rad - 3);
                        for (int dy = -rDiscCheck; dy <= rDiscCheck; dy += 2) {
                            for (int dx = -rDiscCheck; dx <= rDiscCheck; dx += 2) {
                                if (dx * dx + dy * dy > rDiscCheck * rDiscCheck) continue;
                                totInDisc++;
                                Pixel cp = getPx(rgba, w, std::clamp(cx + dx, 0, w - 1), std::clamp(cy + dy, 0, h - 1));
                                if (std::abs(dx) <= 10 && std::abs(dy) <= 10) {
                                    // Glossy solid circular red/green bulbs (`s012525` `[23 🔴]` AND `s094106 f1237..1239` `[37..35 🟢]` where
                                    // bright mint-emerald specular core is `(34,222,156)`..`(41,232,165)` with `lum ~ 162..170, R ~ 33..41`):
                                    if ((lumOf(cp) >= 115 && std::min({cp.r, cp.g, cp.b}) >= 75) ||
                                        (col == LightColor::Green && cp.g >= 198 && cp.b >= 132 && lumOf(cp) >= 145)) {
                                        centerGloss++;
                                    }
                                }
                                bool isBulbCol = (classifyBulbOuterPixel(cp) == col) || matchesBulbTintedInterior(cp, col);
                                if (!isBulbCol && lumOf(cp) <= 95) darkNonBulbInDisc++;
                            }
                        }
                        // Reject Red `'X'` closed-lane marks (`090804#1864, #2183, #3186`, `120242#1621`) and narrow green route ribbons (`090804#2177`):
                        // a genuine solid glossy circular bulb has ZERO dark asphalt V-notches inside `r <= rad - 6` (`darkNonBulbInDisc <= 2%`)!
                        bool solidCircularGlass = (totInDisc > 0 && darkNonBulbInDisc * 100 <= totInDisc * 2);
                        if ((realLeftCap || realRightCap) && centerGloss >= 12 && solidCircularGlass) {
                            dir = ArrowDir::Circle;
                            dirConf = 0.45f;
                        } else if (cy >= 430 && solidCircularGlass) {
                            // Verify cardinal top/bottom aren't open asphalt inside a Red `'X'` closed-lane mark (`f2827 @(1355,452)`)
                            // or hollow white speed/camera icon (`f2508 @(1246,628)`):
                            Pixel pMid = getPx(rgba, w, cx, cy);
                            Pixel pRightRim = getPx(rgba, w, std::min(w - 2, maxX - 8), cy);
                            bool validCrescentBulb = (classifyBulbOuterPixel(pRightRim) == col || matchesBulbTintedInterior(pRightRim, col)) &&
                                                     !(lumOf(pMid) >= 200 && std::min({pMid.r, pMid.g, pMid.b}) >= 185);
                            if (col == LightColor::Red && cy <= 610) {
                                Pixel pN  = getPx(rgba, w, cx, std::max(0, cy - 18));
                                Pixel pS  = getPx(rgba, w, cx, std::min(h - 1, cy + 18));
                                Pixel pE  = getPx(rgba, w, std::min(w - 1, cx + 18), cy);
                                // Red `'X'` closed-lane marks (`090804#2183, #3186`, `120242#1621`) have deep V-notches on N/S/E cardinal axes!
                                int cardRedHits = (matchesStrongBulbColor(pN) ? 1 : 0) +
                                                  (matchesStrongBulbColor(pS) ? 1 : 0) +
                                                  (matchesStrongBulbColor(pE) ? 1 : 0);
                                if (cardRedHits < 2) validCrescentBulb = false;
                            }
                            int probeX = std::min(w - 4, maxX + 26);
                            int capTop = -1, capBot = -1;
                            bool hasTopRim = false, hasBotRim = false;
                            for (int sy = cy; sy >= std::max(8, cy - 42); --sy) {
                                Pixel sp = getPx(rgba, w, probeX, sy);
                                if (isCapsuleDarkBg(sp, theme)) capTop = sy;
                                else if (lumOf(sp) >= 115) { hasTopRim = true; break; }
                            }
                            for (int sy = cy; sy <= std::min(h - 2, cy + 42); ++sy) {
                                Pixel sp = getPx(rgba, w, probeX, sy);
                                if (isCapsuleDarkBg(sp, theme)) capBot = sy;
                                else if (lumOf(sp) >= 115) { hasBotRim = true; break; }
                            }
                            if (validCrescentBulb && hasTopRim && hasBotRim &&
                                capTop >= 0 && capBot >= 0 && capBot - capTop >= 38 && capBot - capTop <= 72) {
                                carOccludedCrescent = true;
                                dir = ArrowDir::Straight;
                                dirConf = 0.30f;
                            } else {
                                continue;
                            }
                        } else {
                            continue;
                        }
                    }
                }
            }

            bulbs.push_back({col, dir, cx, cy, rad, maxX, carOccludedCrescent, bubbleSeconds, dirConf});
        }
    }

    if (bulbs.empty()) return;

    std::sort(bulbs.begin(), bulbs.end(), [](const DetectedBulb& a, const DetectedBulb& b) {
        return a.cx < b.cx;
    });

    std::vector<std::vector<DetectedBulb>> groups;
    for (const auto& b : bulbs) {
        bool placed = false;
        for (auto& g : groups) {
            const auto& last = g.back();
            if (b.bubbleSeconds < 0 && last.bubbleSeconds < 0 &&
                std::abs(b.cy - last.cy) <= 14 && (b.cx - last.cx) <= 115) {
                g.push_back(b);
                placed = true;
                break;
            }
        }
        if (!placed) groups.push_back({b});
    }

    // Multi-light arbitration:
    // 1) Detect 3-dot intersection pole icons (`🚦` on the 3D road) and trace Amap's white callout leader line from each
    //    floating bubble/capsule to its true road-surface intersection pole (`anchorY`), so a nearer intersection whose
    //    floating callout happens to be drawn higher on screen (`frame_000406` `(14)` -> pole `y=103` vs distant `(50)` -> pole `y=88`)
    //    is ALWAYS selected in true driving-route order!
    // 2) Only give `isArrowCapsule` priority over a standalone bubble when the arrow capsule's intersection (`anchorY >= 105`)
    //    is actually in the mid/foreground (or closer than the bubble), NEVER jumping early to a distant horizon intersection (`frame_000429` `[↑ 81]`)!
    struct PoleIcon { int x, y; };
    std::vector<PoleIcon> poles;
    auto scanPolesInWindow = [&](int wx0, int wy0, int wx1, int wy1) {
        wx0 = std::max(350, wx0);
        wy0 = std::max(25, wy0);
        wx1 = std::min(1780, wx1);
        wy1 = std::min(540, wy1);
        for (int py = wy0; py <= wy1; py += 2) {
            for (int px = wx0; px <= wx1; px += 2) {
                Pixel p = getPx(rgba, w, px, py);
                if (p.r >= 160 && p.g >= 105 && p.b <= 100 && (int)p.r - p.b >= 80) {
                    bool hasRedAbove = false, hasGrnBelow = false;
                    for (int dy = -16; dy <= -4; ++dy) {
                        Pixel pr = getPx(rgba, w, px, std::max(0, py + dy));
                        if (pr.r >= 140 && pr.g <= 95 && pr.b <= 95 && (int)pr.r - std::max(pr.g, pr.b) >= 55) { hasRedAbove = true; break; }
                    }
                    if (!hasRedAbove) continue;
                    for (int dy = 4; dy <= 16; ++dy) {
                        Pixel pg = getPx(rgba, w, px, std::min(h - 1, py + dy));
                        if (pg.g >= 120 && pg.r <= 95 && (int)pg.g - pg.r >= 40 && (int)pg.g - pg.b >= 18) { hasGrnBelow = true; break; }
                    }
                    if (hasRedAbove && hasGrnBelow) {
                        bool dupP = false;
                        for (const auto& ex : poles) if (std::abs(ex.x - px) <= 18 && std::abs(ex.y - py) <= 24) { dupP = true; break; }
                        if (!dupP) poles.push_back({px, py});
                    }
                }
            }
        }
    };
    // Scan poles whenever `groups.size() >= 2`, OR when a single horizon bubble (`cy <= 125`) needs off-route pole verification,
    // OR when a lower-screen horizontal capsule (`cy >= 300`, e.g. `s094036 f1141..1146` post-stopline left-turn `[79..74 🔴←]` at `cy = 332..527`)
    // may be connected to a traffic-light pole BEHIND / ABOVE the capsule (`po.y < cy - 55`) after our car already crossed the stopline!
    bool needSinglePoleScan = (groups.size() == 1 && mode == SceneMode::AmapNavigating &&
                               (groups[0][0].bubbleSeconds >= 0 || groups[0][0].cy >= 300));
    if (groups.size() >= 2 || needSinglePoleScan) {
        int minGx = 9999, maxGx = 0, minGy = 9999, maxGy = 0;
        for (const auto& g : groups) {
            minGx = std::min(minGx, g.front().cx);
            maxGx = std::max(maxGx, g.back().cx);
            minGy = std::min(minGy, g.front().cy);
            maxGy = std::max(maxGy, g.front().cy);
        }
        scanPolesInWindow(minGx - 320, std::max(25, minGy - 200), maxGx + 260, maxGy + 240);
    }

    // Filter out off-route next-intersection standalone bubbles BEFORE ranking!
    // Look at `sheet_410_481.jpg`: in `406..455`, the left bubble `(50) .. (1)` is connected to the NEXT intersection (`pole @(1158, 89)`)
    // AFTER turning right, which sits ~170..230px LEFT of the active green 3D navigation route ribbon (`routeUpperX ~ 1345`)!
    // Whenever a standalone circle bubble (`!isArrowCapsule`) sits far off the active green route (`|poleX - routeUpperX| >= 115`)
    // AND its pole is high on the horizon (`anchorY <= 112`), it belongs to a future post-turn intersection — NEVER display it prematurely!
    struct RoadAnchor { int y; int x; bool matchedPole; };
    auto resolveRoadAnchor = [&](int pillX0, int pillX1, int by, int rad) -> RoadAnchor {
        RoadAnchor best{by, (pillX0 + pillX1) / 2, false};
        int bestPct = -1;
        int bx = (pillX0 + pillX1) / 2;
        for (const auto& po : poles) {
            // Allow poles ABOVE a bottom-screen callout (`by >= 300 && po.y >= by - 190`, e.g. `s094036 f1141..1146` where the
            // floating callout `[79 🔴←]` sits BELOW its intersection pole as the car turns across the stopline!)
            if (po.y < (by >= 300 ? (by - 190) : (by - 25))) continue;
            int edgeY = (po.y < by) ? (by - rad) : (by + rad);
            int edgeSkip = (po.y < by) ? -3 : 3;
            struct StartPt { int x, y, skip; };
            StartPt starts[3] = {{bx, by, rad + 4}, {po.x, edgeY, std::abs(edgeSkip)}, {bx, edgeY, std::abs(edgeSkip)}};
            for (const auto& st : starts) {
                if (st.x < pillX0 - 8 || st.x > pillX1 + 8) continue;
                double dx = po.x - st.x, dy = po.y - st.y;
                double dist = std::hypot(dx, dy);
                if (dist < 10.0 || dist > 250.0) continue;
                double t0 = std::min(0.40, st.skip / dist);
                double t1 = std::max(t0 + 0.15, 1.0 - 15.0 / dist);
                int hits = 0, tot = 0;
                for (int s = 0; s <= 12; ++s) {
                    double t = t0 + (t1 - t0) * (s / 12.0);
                    int sx = (int)std::round(st.x + dx * t);
                    int sy = (int)std::round(st.y + dy * t);
                    bool ok = false;
                    for (int oy = -2; oy <= 2 && !ok; ++oy) {
                        for (int ox = -2; ox <= 2; ++ox) {
                            Pixel q = getPx(rgba, w, std::clamp(sx + ox, 0, w - 1), std::clamp(sy + oy, 0, h - 1));
                            if (lumOf(q) >= 160 && std::min({q.r, q.g, q.b}) >= 125) { ok = true; break; }
                        }
                    }
                    tot++;
                    if (ok) hits++;
                }
                int pct = (hits * 100) / tot;
                if (pct >= 72 && pct > bestPct) {
                    bestPct = pct;
                    best = {po.y, po.x, true};
                }
            }
        }
        return best;
    };

    struct EvaluatedGroup {
        int avgCy = 0;
        int anchorY = 0;
        int anchorX = 0;
        bool matchedPole = false;
        int pillX0 = 0, pillX1 = 0, rad = 30;
        bool hasValidSeconds = false;
        bool isArrowCapsule = false;
        std::vector<TrafficLightPhase> phases;
    };
    std::vector<EvaluatedGroup> evalGroups;

    for (const auto& grp : groups) {
        EvaluatedGroup eg;
        for (const auto& b : grp) eg.avgCy += b.cy;
        eg.avgCy /= (int)grp.size();
        eg.pillX0 = grp.front().cx - grp.front().rad;
        eg.pillX1 = grp.back().cx + grp.back().rad;
        eg.rad = grp.front().rad;

        if (grp.size() >= 2) {
            // Genuine dual-phase panels ONLY exist in Cruise mode AND have a readable 7-seg countdown below EVERY bulb (`allPhasesHaveSec`):
            // NEVER emit a multi-bulb group in Navigating mode or when any bulb has `seconds < 0` (`s012525 f395, f402` `[↑ 5 | → -1]`)!
            if (mode == SceneMode::AmapNavigating) {
                continue;
            }
            eg.isArrowCapsule = true;
            bool allPhasesHaveSec = true;
            for (size_t bi = 0; bi < grp.size(); ++bi) {
                const auto& b = grp[bi];
                TrafficLightPhase ph;
                ph.color = b.color;
                ph.dir = b.dir;
                ph.dirConfidence = b.dirConf;
                ph.cx = b.cx;
                ph.cy = b.cy;
                ph.hasArrowCapsule = true;
                int padL = (bi == 0) ? (b.rad + 14) : (b.rad + 8);
                int padR = (bi + 1 == grp.size()) ? (b.rad + 12) : (b.rad + 8);
                ph.seconds = read7SegNumberInBox(
                    rgba, w, h,
                    b.cx - padL,
                    b.cy + b.rad + 4,
                    b.cx + padR,
                    b.cy + b.rad + 64,
                    theme
                );
                if (ph.seconds < 0) allPhasesHaveSec = false;
                eg.phases.push_back(ph);
            }
            if (allPhasesHaveSec && !eg.phases.empty()) eg.hasValidSeconds = true;
        } else {
            const auto& b = grp[0];
            TrafficLightPhase ph;
            ph.color = b.color;
            ph.dir = b.dir;
            ph.dirConfidence = b.dirConf;
            ph.cx = b.cx;
            ph.cy = b.cy;
            ph.hasArrowCapsule = true;

            auto countCap = [&](int rx0, int ry0, int rx1, int ry1) {
                int c = 0;
                for (int y = std::max(0, ry0); y <= std::min(h - 1, ry1); y += 3) {
                    for (int x = std::max(0, rx0); x <= std::min(w - 1, rx1); x += 3) {
                        if (isCapsuleDarkBg(getPx(rgba, w, x, y), theme)) c++;
                    }
                }
                return c;
            };
            int rightStart = b.carOccluded ? (b.rightEdge + 6) : (b.cx + b.rad + 6);
            int capProbeY0 = std::max(0, b.cy - b.rad + 6);
            int capRight = countCap(rightStart - 2, capProbeY0, rightStart + 102, b.cy + b.rad - 6);
            int capLeft  = (b.carOccluded ||
                            (!isSplitNav && mode == SceneMode::AmapNavigating && b.cx <= 1055 && b.cy <= 175) ||
                            (isSplitNav && b.cx <= 425 && b.cy <= 190))
                           ? 0
                           : countCap(b.cx - b.rad - 105, capProbeY0, b.cx - b.rad - 4, b.cy + b.rad - 6);

            auto tryReadRight3Digit = [&](auto& readCapBoxFn) -> int {
                for (int lShift : {4, 2, 0}) {
                    for (int rWidth : {150, 144, 156}) {
                        int s3 = readCapBoxFn(rightStart - lShift, rightStart + rWidth);
                        if (s3 >= 100 && s3 <= 199) return s3;
                    }
                }
                return -1;
            };
            auto tryReadLeft3Digit = [&](auto& readCapBoxFn) -> int {
                int leftEdge = b.cx - b.rad;
                for (int rPad : {2, 6, 1}) {
                    for (int lWidth : {150, 146, 154}) {
                        int s3 = readCapBoxFn(leftEdge - lWidth, leftEdge - rPad);
                        if (s3 >= 100 && s3 <= 199) return s3;
                    }
                }
                return -1;
            };

            int sec = b.bubbleSeconds;
            if (sec >= 0) {
                ph.hasArrowCapsule = false;
                eg.isArrowCapsule = false;
            } else {
                eg.isArrowCapsule = true;
                int boxY0 = std::max(0, b.cy - b.rad + 1);
                int boxY1 = std::min(h - 1, b.cy + b.rad - 1);
                auto readCapBox = [&](int x0, int x1) -> int {
                    int v = read7SegNumberInBox(rgba, w, h, x0, boxY0, x1, boxY1, theme);
                    if (v < 10 && boxY1 - boxY0 >= 36 && boxY0 >= 6) {
                        for (int shrink : {2, 4, 6, 8}) {
                            int v2 = read7SegNumberInBox(rgba, w, h, x0, boxY0 + shrink, x1, boxY1 - shrink, theme);
                            if (v2 >= 10 || (v < 0 && v2 >= 0)) { v = v2; break; }
                        }
                    }
                    return v;
                };
                auto hasVerifiedCapsuleRim = [&](int rx0, int rx1) -> bool {
                    // Only needed in the upper horizon/sky zone (`b.cy <= 220` in Night mode, e.g. `s094106 f241` at `cy=73` where open night sky
                    // right of `[←]` bulb had NO capsule and a diagonal leader line crossed `cy ± (rad + 8)` reading `'2'`!).
                    // In Day mode (`012518 #178..186` `[9..1 ←]`, `082838 #215..223` `[9..1 ←]`, `000500 #9722..9726` `[9..5 ←]`),
                    // open sky/buildings are BRIGHT (`lum >= 180`), so `darkPct >= 62%` inside `rx0..rx1` ALREADY proves a real dark capsule!
                    // In Night mode, also accept whenever `topEdges >= 10 && botEdges >= 3` (since 3D cyan/green route ribbon underneath
                    // can cover part of the bottom rim while the entire top pill rim `topEdges = 13..15` is crisp!).
                    if (b.cy > 220) return true;
                    int contrastEdges = 0, topEdges = 0, botEdges = 0, outCross = 0, darkIn = 0, totIn = 0;
                    for (int sx = rx0 + 8; sx <= std::min(w - 2, rx1 - 8); sx += 4) {
                        if (sx < 0) continue;
                        for (int dyIn : {-10, 0, 10}) {
                            totIn++;
                            if (isCapsuleDarkBg(getPx(rgba, w, sx, std::clamp(b.cy + dyIn, 0, h - 1)), theme)) darkIn++;
                        }
                        int inMidLum = lumOf(getPx(rgba, w, sx, b.cy));
                        int maxTopRimLum = 0, maxBotRimLum = 0;
                        for (int dr = -4; dr <= 4; ++dr) {
                            maxTopRimLum = std::max(maxTopRimLum, lumOf(getPx(rgba, w, sx, std::clamp(b.cy - b.rad + dr, 0, h - 1))));
                            maxBotRimLum = std::max(maxBotRimLum, lumOf(getPx(rgba, w, sx, std::clamp(b.cy + b.rad + dr, 0, h - 1))));
                        }
                        bool tOk = (maxTopRimLum >= inMidLum + 18 && maxTopRimLum >= 65);
                        bool bOk = (maxBotRimLum >= inMidLum + 16 && maxBotRimLum >= 58);
                        if (tOk) topEdges++;
                        if (bOk) botEdges++;
                        if (tOk && bOk) contrastEdges++;
                        bool outT = (b.cy - b.rad - 8 >= 0 && lumOf(getPx(rgba, w, sx, b.cy - b.rad - 8)) >= 115);
                        bool outB = (b.cy + b.rad + 8 < h  && lumOf(getPx(rgba, w, sx, b.cy + b.rad + 8)) >= 115);
                        if (outT || outB) outCross++;
                    }
                    if (theme == MapTheme::Day && totIn > 0 && darkIn * 100 / totIn >= 62 && topEdges >= 9) {
                        return true;
                    }
                    if (topEdges >= 12 && botEdges >= 2 && outCross >= 12) {
                        return true;
                    }
                    if (outCross >= 2 && contrastEdges < 9) return false;
                    return true;
                };
                if (capRight >= capLeft && !(capLeft >= 180 && capRight < capLeft * 2)) {
                    // Standard `[bulb | digits]` right-side capsule:
                    // Note: When `rightStart >= 1755 && b.cy >= 430` (`090804#4053..#4080` `[🔴← 28..1]` at `(1728,464)`),
                    // Amap's `3D 车道级` button (`x = 1838..1908, y = 468..556`) overlaps the right tail of the capsule!
                    // Try `1835` first for 2-digit (`10..29`), then `1824` (when the right digit of `28..20` is occluded by `3D` button,
                    // wait — if only 1 left digit `'2'` is visible while `'8'` is hidden under `3D`, `hud_tracker`'s monotonic clock keeps
                    // ticking `31 -> 30 -> 29 .. -> 12` cleanly as long as `hasSameColorBulb` refreshes `lastSeenMs` or `resolvedSpeed <= 1`!).
                    int safeRightEnd = (mode == SceneMode::AmapNavigating && rightStart >= 1755 && b.cy >= 430)
                                       ? std::min(rightStart + 106, 1835)
                                       : (rightStart + 106);
                    eg.pillX1 = safeRightEnd;
                    sec = readCapBox(rightStart, safeRightEnd);
                    if (sec < 0 && safeRightEnd < rightStart + 106) {
                        sec = readCapBox(rightStart, rightStart + 106);
                    }
                    if ((sec < 0 || (sec >= 10 && sec <= 19) || countCap(rightStart + 96, boxY0 + 6, rightStart + 142, boxY1 - 6) >= 8) &&
                        countCap(rightStart + 88, boxY0 + 6, rightStart + 142, boxY1 - 6) >= 8) {
                        int sec3 = tryReadRight3Digit(readCapBox);
                        if (sec3 >= 100 && sec3 <= 199) { sec = sec3; eg.pillX1 = rightStart + 150; }
                    }
                    // Reject single-digit open night-sky / leader-line noise (`s094106 f241` where `[←]` bulb has NO capsule on right,
                    // just dark night sky + diagonal white callout leader line reading `2s`!):
                    if (sec >= 0 && sec < 10 && !hasVerifiedCapsuleRim(rightStart, rightStart + 76)) {
                        sec = -1;
                    }
                    if (sec < 0 && capLeft > 18) {
                        eg.pillX0 = b.cx - b.rad - 108;
                        if (countCap(b.cx - b.rad - 142, boxY0 + 6, b.cx - b.rad - 102, boxY1 - 6) >= 8 ||
                            countCap(b.cx - b.rad - 122, boxY0 + 6, b.cx - b.rad - 88, boxY1 - 6) >= 10) {
                            int sec3 = tryReadLeft3Digit(readCapBox);
                            if (sec3 >= 100 && sec3 <= 199) { sec = sec3; eg.pillX0 = b.cx - b.rad - 150; }
                        }
                        if (sec < 0) {
                            sec = readCapBox(b.cx - b.rad - 108, b.cx - b.rad - 6);
                            if ((sec < 0 || (sec >= 10 && sec <= 19)) &&
                                (countCap(b.cx - b.rad - 134, boxY0 + 8, b.cx - b.rad - 100, boxY1 - 8) >= 8 ||
                                 countCap(b.cx - b.rad - 118, boxY0 + 8, b.cx - b.rad - 84, boxY1 - 8) >= 10)) {
                                int sec3w = tryReadLeft3Digit(readCapBox);
                                if (sec3w >= 100 && sec3w <= 199) { sec = sec3w; eg.pillX0 = b.cx - b.rad - 152; }
                            }
                            if (sec >= 0 && sec < 10 && !hasVerifiedCapsuleRim(b.cx - b.rad - 78, b.cx - b.rad - 4)) {
                                sec = -1;
                            }
                        }
                    }
                    // Also check if `capRight` only won because dark map building/sky (`S2#500` at `(1190,56)`) sat on the right,
                    // while a genuine 2/3-digit capsule (`[135 ←]`) sits on the left (`capLeft >= 105`)!
                    if (sec < 10 && capLeft >= 105) {
                        int sL = readCapBox(b.cx - b.rad - 108, b.cx - b.rad - 6);
                        if (countCap(b.cx - b.rad - 142, boxY0 + 6, b.cx - b.rad - 96, boxY1 - 6) >= 8) {
                            int sL3 = tryReadLeft3Digit(readCapBox);
                            if (sL3 >= 100 && sL3 <= 199) sL = sL3;
                        }
                        if (sL >= 10) {
                            sec = sL;
                            eg.pillX0 = (sL >= 100) ? (b.cx - b.rad - 152) : (b.cx - b.rad - 108);
                            eg.pillX1 = b.cx + b.rad;
                        }
                    }
                } else if (capRight >= capLeft) {
                    // Both left AND right look dark (`s094036 f1031` `[🟢↑ 34]` over black night asphalt where `capLeft` is asphalt and `capRight` is the real capsule,
                    // OR `[14 🔴↑]` over dark night road on the right): read BOTH sides and prefer a valid 2-digit countdown (`>= 10`) over single-digit road-stripe noise!
                    int sR = readCapBox(rightStart, rightStart + 106);
                    if ((sR < 0 || (sR >= 10 && sR <= 19) || countCap(rightStart + 96, boxY0 + 6, rightStart + 142, boxY1 - 6) >= 8) &&
                        countCap(rightStart + 88, boxY0 + 6, rightStart + 142, boxY1 - 6) >= 8) {
                        int sR3 = tryReadRight3Digit(readCapBox);
                        if (sR3 >= 100 && sR3 <= 199) sR = sR3;
                    }
                    int sL = readCapBox(b.cx - b.rad - 108, b.cx - b.rad - 6);
                    if ((sL < 0 || (sL >= 10 && sL <= 19) || countCap(b.cx - b.rad - 142, boxY0 + 6, b.cx - b.rad - 96, boxY1 - 6) >= 8) &&
                        countCap(b.cx - b.rad - 142, boxY0 + 8, b.cx - b.rad - 96, boxY1 - 8) >= 8) {
                        int sL3 = tryReadLeft3Digit(readCapBox);
                        if (sL3 >= 100 && sL3 <= 199) sL = sL3;
                    }
                    if (sR >= 0 && sR < 10 && !hasVerifiedCapsuleRim(rightStart, rightStart + 76)) sR = -1;
                    if (sL >= 0 && sL < 10 && !hasVerifiedCapsuleRim(b.cx - b.rad - 78, b.cx - b.rad - 4)) sL = -1;
                    if (sR >= 10 && sR >= sL) {
                        sec = sR;
                        eg.pillX1 = (sR >= 100) ? (rightStart + 148) : (rightStart + 106);
                    } else if (sL >= 10 || (sL >= 0 && sR < 0)) {
                        sec = sL;
                        eg.pillX0 = (sL >= 100) ? (b.cx - b.rad - 152) : (b.cx - b.rad - 108);
                    } else if (sR >= 0) {
                        sec = sR;
                        eg.pillX1 = rightStart + 106;
                    }
                } else {
                    eg.pillX0 = b.cx - b.rad - 108;
                    if (countCap(b.cx - b.rad - 142, boxY0 + 6, b.cx - b.rad - 102, boxY1 - 6) >= 8 ||
                        countCap(b.cx - b.rad - 122, boxY0 + 6, b.cx - b.rad - 88, boxY1 - 6) >= 10) {
                        int sec3 = tryReadLeft3Digit(readCapBox);
                        if (sec3 >= 100 && sec3 <= 199) { sec = sec3; eg.pillX0 = b.cx - b.rad - 150; }
                    }
                    if (sec < 0) {
                        sec = readCapBox(b.cx - b.rad - 108, b.cx - b.rad - 6);
                    }
                    if ((sec < 0 || (sec >= 10 && sec <= 19)) &&
                        (countCap(b.cx - b.rad - 134, boxY0 + 8, b.cx - b.rad - 100, boxY1 - 8) >= 8 ||
                         countCap(b.cx - b.rad - 118, boxY0 + 8, b.cx - b.rad - 84, boxY1 - 8) >= 10)) {
                        int sec3w = tryReadLeft3Digit(readCapBox);
                        if (sec3w >= 100 && sec3w <= 199) { sec = sec3w; eg.pillX0 = b.cx - b.rad - 154; }
                    }
                    if (sec >= 0 && sec < 10 && !hasVerifiedCapsuleRim(b.cx - b.rad - 78, b.cx - b.rad - 4)) {
                        sec = -1;
                    }
                    if (capRight >= 180 && sec < 10) {
                        int sR = readCapBox(rightStart, rightStart + 106);
                        if (sR >= 0 && countCap(rightStart + 100, boxY0 + 6, rightStart + 138, boxY1 - 6) >= 12) {
                            int sR3 = readCapBox(rightStart - 4, rightStart + 148);
                            if (sR3 < 100 || sR3 > 199) sR3 = readCapBox(rightStart, rightStart + 144);
                            if (sR3 >= 100 && sR3 <= 199) sR = sR3;
                        }
                        if (sR >= 0 && sR < 10 && !hasVerifiedCapsuleRim(rightStart, rightStart + 76)) sR = -1;
                        if (sR >= 10 || (sec < 0 && sR >= 1)) {
                            sec = sR;
                            eg.pillX0 = b.cx - b.rad;
                            eg.pillX1 = (sR >= 100) ? (rightStart + 148) : (rightStart + 106);
                        }
                    } else if (sec < 0 && capRight > 18) {
                        int sR = readCapBox(rightStart, rightStart + 106);
                        if (sR >= 0 && countCap(rightStart + 100, boxY0 + 6, rightStart + 138, boxY1 - 6) >= 12) {
                            int sR3 = readCapBox(rightStart - 4, rightStart + 148);
                            if (sR3 < 100 || sR3 > 199) sR3 = readCapBox(rightStart, rightStart + 144);
                            if (sR3 >= 100 && sR3 <= 199) sR = sR3;
                        }
                        if (sR >= 0 && sR < 10 && !hasVerifiedCapsuleRim(rightStart, rightStart + 76)) sR = -1;
                        sec = sR;
                        eg.pillX1 = (sR >= 100) ? (rightStart + 148) : (rightStart + 106);
                    }
                    if (b.dir == ArrowDir::Circle && sec == 0) sec = -1;
                }
            }
            // Do NOT fall back to `b.cy + b.rad + 4` for a single standalone bulb (`grp.size() == 1`):
            // single-phase capsules ALWAYS place digits horizontally (`capRight` or `capLeft`); probing below a standalone
            // circular bubble (`frame_000433` `🟢 60`) only hits 3D road lane markings!
            ph.seconds = sec;
            if (sec >= 0) eg.hasValidSeconds = true;
            eg.phases.push_back(ph);
        }
        if (eg.hasValidSeconds) {
            // Scan poles even when `groups.size() == 1` if `eg` is a standalone bubble (`!eg.isArrowCapsule`),
            // so off-route post-turn bubbles (`439..448` `(17..8)` when `[71..62 🔴↑]` is top-clipped!) are also checked against the green route!
            if (poles.empty() && !eg.isArrowCapsule && mode == SceneMode::AmapNavigating) {
                scanPolesInWindow(eg.pillX0 - 260, 25, eg.pillX1 + 420, std::min(280, eg.avgCy + 220));
            }
            RoadAnchor ra = (!poles.empty()) ? resolveRoadAnchor(eg.pillX0, eg.pillX1, eg.avgCy, eg.rad)
                                             : RoadAnchor{eg.avgCy, (eg.pillX0 + eg.pillX1) / 2, false};
            eg.anchorY = ra.y;
            eg.anchorX = ra.x;
            eg.matchedPole = ra.matchedPole;
        } else {
            eg.anchorY = eg.avgCy;
            eg.anchorX = (eg.pillX0 + eg.pillX1) / 2;
        }
        evalGroups.push_back(std::move(eg));
    }

    // Measure the active 3D green navigation route X AT THE TOP HORIZON (`y = 40..125`) in Navigating mode
    // so curved highways (`s011314 f430..439` where `y=180` is at `x=950` while `y=65` curves right to `x=1205`)
    // compare horizon bubbles against the route's actual horizon position rather than mid-screen!
    // CRITICAL: Exclude Amap's green cruise-speed ball (`x = 830..985, y = 40..158` in `s094106 f390..409` `[46 km/h]`)
    // so the green speed circle NEVER corrupts `routeHorizonX` to `~890`!
    int routeHorizonX = -1;
    if (mode == SceneMode::AmapNavigating) {
        const int rxMin1 = isSplitNav ? 340 : 988;
        const int rxMax  = isSplitNav ? std::max(rxMin1 + 60, (splitMapMaxX > 800 ? splitMapMaxX - 60 : 1120)) : 1760;
        long sumRx = 0; int cntRx = 0;
        for (int ry = 50; ry <= 102; ry += 4) {
            for (int rx = rxMin1; rx <= rxMax; rx += 6) {
                Pixel rp = getPx(rgba, w, rx, ry);
                if (rp.g >= 170 && rp.r <= 75 && (int)rp.g - rp.r >= 105 && (int)rp.g - rp.b >= 12) {
                    sumRx += rx; cntRx++;
                }
            }
        }
        if (cntRx < 5) {
            const int rxMin2 = isSplitNav ? 340 : 820;
            for (int ry = 106; ry <= 190; ry += 6) {
                for (int rx = rxMin2; rx <= rxMax; rx += 6) {
                    if (!isSplitNav && rx <= 988 && ry <= 165) continue;
                    Pixel rp = getPx(rgba, w, rx, ry);
                    if (rp.g >= 170 && rp.r <= 75 && (int)rp.g - rp.r >= 105 && (int)rp.g - rp.b >= 12) {
                        sumRx += rx; cntRx++;
                    }
                }
            }
        }
        if (cntRx >= 5) routeHorizonX = (int)(sumRx / cntRx);
    }

    int bestRank = -999999;
    for (size_t i = 0; i < evalGroups.size(); ++i) {
        auto& eg = evalGroups[i];
        // Suppress Amap's secondary `"下轮 🔴↑ 33"` / `"下轮 🔴← 146"` next-cycle preview sub-row (`s094036 f811..813`, `s094106 f367`):
        //   1) When an active primary green/yellow capsule (`egTop`, even if its digits just rolled off at `cy >= 450`!) sits `16..98px` ABOVE it (`|dx| <= 115`), OR
        //   2) Near the car marker (`avgCy >= 470` in Navigating mode), when a green traffic-light bulb rim sits directly `24..85px` ABOVE this red bulb (`s094106 f367`
        //      where the 3D car icon occluded the green `[22 ←]` bulb's left half at `y=470..488` while `"下轮 ← 146"` + `"北"` sat at `y=522`!).
        if (eg.hasValidSeconds && eg.phases.size() == 1 && eg.phases[0].color == LightColor::Red) {
            int myX = (eg.pillX0 + eg.pillX1) / 2;
            for (size_t j = 0; j < evalGroups.size(); ++j) {
                if (j == i || !evalGroups[j].isArrowCapsule) continue;
                if (!evalGroups[j].hasValidSeconds && evalGroups[j].avgCy < 440) continue;
                LightColor topCol = evalGroups[j].phases.empty() ? LightColor::None : evalGroups[j].phases[0].color;
                if (topCol == LightColor::Green || topCol == LightColor::Yellow) {
                    int topX = (evalGroups[j].pillX0 + evalGroups[j].pillX1) / 2;
                    int dySub = eg.avgCy - evalGroups[j].avgCy;
                    if (dySub >= 16 && dySub <= 98 && std::abs(myX - topX) <= 115) {
                        eg.hasValidSeconds = false;
                        break;
                    }
                }
            }
            if (eg.hasValidSeconds && mode == SceneMode::AmapNavigating && eg.avgCy >= 470) {
                int grnBulbAbove = 0;
                int bx0 = std::max(200, eg.phases[0].cx - 35);
                int bx1 = std::min(w - 20, eg.phases[0].cx + 95);
                for (int sy = std::max(380, eg.avgCy - 85); sy <= eg.avgCy - 20; sy += 3) {
                    for (int sx = bx0; sx <= bx1; sx += 3) {
                        Pixel gp = getPx(rgba, w, sx, sy);
                        // Note: 3D green bulb rim in `s094106 f367` is bright emerald-cyan (`G >= 155, R <= 55, G - B >= 12`),
                        // while there is ZERO green route ribbon below the car (`y >= 470`) during a turn!
                        if (gp.g >= 150 && gp.r <= 55 && (int)gp.g - (int)gp.r >= 105 && (int)gp.g - (int)gp.b >= 12) {
                            grnBulbAbove++;
                        }
                    }
                }
                if (grnBulbAbove >= 10) {
                    eg.hasValidSeconds = false;
                }
            }
        }
        // Also suppress post-stopline side-road capsules in the bottom-right corner (`s094036 f1141..1146` where the car is actively
        // turning LEFT onto a side street, the green route ribbon sits to the LEFT of `cx >= 1615`, and `[🔴← 79..74]` at `cy >= 330` is
        // the side-road's red light behind/beside our car after crossing the stopline!).
        // CRITICAL: Do NOT suppress a pre-stopline waiting capsule (`090804#4040..#4088` `[🔴← 38..1 -> 🟢← 22..15]` at `cx=1707..1734, cy=372..485`)
        // where the green left-turn route ribbon starts directly from our ego car (`x=1520..1620, y=380..450`) and curves left ahead of us!
        if (eg.hasValidSeconds && mode == SceneMode::AmapNavigating && eg.isArrowCapsule &&
            eg.avgCy >= 325 && eg.phases.size() == 1 && eg.phases[0].cx >= 1605) {
            int grnLeft = 0, grnHere = 0;
            for (int ry = 140; ry <= std::min(h - 20, eg.avgCy + 40); ry += 6) {
                for (int rx = 1150; rx <= eg.phases[0].cx - 190; rx += 8) {
                    Pixel rp = getPx(rgba, w, rx, ry);
                    if (rp.g >= 155 && rp.r <= 75 && (int)rp.g - rp.r >= 95 && (int)rp.g - rp.b >= 12) grnLeft++;
                }
                if (ry >= eg.avgCy - 110) {
                    for (int rx = eg.phases[0].cx - 185; rx <= std::min(w - 20, eg.phases[0].cx + 80); rx += 8) {
                        Pixel rp = getPx(rgba, w, rx, ry);
                        if (rp.g >= 155 && rp.r <= 75 && (int)rp.g - rp.r >= 95 && (int)rp.g - rp.b >= 12) grnHere++;
                    }
                }
            }
            if (grnLeft >= 14 && grnHere <= 2) {
                eg.hasValidSeconds = false;
            }
        }
        // Suppress post-stopline passed capsules behind/underneath the 3D ego car (`avgCy >= 518` in Navigating mode):
        //   1) Multi-intersection handoff (`S3#525`, `S5#597`, `S7#495`, `S8#232`, `S9#5490`): when another valid intersection
        //      light is ALREADY visible ahead on the road (`evalGroups[j].avgCy <= 320 && evalGroups[j].hasValidSeconds`),
        //      any capsule down at `avgCy >= 518` (at or below the ego car's rear bumper) has ALREADY been crossed!
        //   2) Single-intersection post-turn/post-stopline lingering (`S17#574` at `avgCy = 557` with ZERO green route ribbon
        //      in `y = 430..500` ahead of the capsule!): once `avgCy >= 550` and there is no active green route ribbon leading
        //      into this stopline, the intersection is behind our car!
        if (eg.hasValidSeconds && mode == SceneMode::AmapNavigating && eg.avgCy >= 518) {
            bool hasAheadLight = false;
            for (size_t j = 0; j < evalGroups.size(); ++j) {
                if (j != i && evalGroups[j].hasValidSeconds && evalGroups[j].avgCy <= 320) {
                    hasAheadLight = true;
                    break;
                }
            }
            if (hasAheadLight) {
                eg.hasValidSeconds = false;
            } else if (eg.avgCy >= 550) {
                int grnAheadOfCar = 0;
                const int gaX0 = isSplitNav ? 420 : 1180;
                const int gaX1 = isSplitNav ? std::max(gaX0 + 60, (splitMapMaxX > 800 ? splitMapMaxX - 180 : 960)) : 1520;
                for (int ry = 420; ry <= 485; ry += 8) {
                    for (int rx = gaX0; rx <= gaX1; rx += 10) {
                        Pixel rp = getPx(rgba, w, rx, ry);
                        if (rp.g >= 165 && rp.r <= 70 && (int)rp.g - rp.r >= 100 && (int)rp.g - rp.b >= 12) grnAheadOfCar++;
                    }
                }
                if (grnAheadOfCar <= 2) {
                    eg.hasValidSeconds = false;
                }
            }
        }
        if (eg.hasValidSeconds && eg.isArrowCapsule && eg.phases.size() == 1 &&
            eg.avgCy <= 125 && eg.phases[0].seconds >= 0 && eg.phases[0].seconds < 10 &&
            routeHorizonX > 0 && std::abs(((eg.pillX0 + eg.pillX1) / 2) - routeHorizonX) >= 240) {
            // Only suppress a single-digit top capsule (`s094106 f241` noise `2s`) when it did NOT match a real traffic-light pole
            // AND `eg.avgCy >= 65` (whereas `S7#196..198` `[↑ 3]` / `[↑ 1]` at `cy = 45` over curved night road is a genuine approaching capsule!)
            if (!eg.matchedPole && eg.avgCy >= 65) {
                eg.hasValidSeconds = false;
            }
        }
        // Reject off-route post-turn standalone bubbles (`!eg.isArrowCapsule && eg.anchorY <= 125`):
        // - Case 1 (`s094036 f406..448`): `eg.matchedPole` is FAR off the active green route (`|eg.anchorX - routeHorizonX| >= 115`),
        //   while another pole sits closer ON the active green route (`|po.x - routeHorizonX| <= 90`)!
        // - Case 2 (`s094036 f421..425`): standalone bubble sits far off-route (`|eg.anchorX - routeHorizonX| >= 220`) even without a pole match!
        // Note: on multi-lane boulevards with left/right service roads (`s082838 f573..594`), the 3 poles of the SAME intersection sit at
        // `dx ~ -180, 0, +160` (`dy <= 14px` apart) while the bubble itself (`eg.pillX0..pillX1`) sits right over the center green route (`|bubbleMidX - routeHorizonX| <= 115`)!
        // Never suppress a bubble whose own screen X is aligned with the green route unless a genuinely nearer intersection (`po.y >= eg.anchorY + 22`) exists!
        if (eg.hasValidSeconds && !eg.isArrowCapsule && eg.anchorY <= 125) {
            int bubbleMidX = (eg.pillX0 + eg.pillX1) / 2;
            // Only suppress a bubble when BOTH its pole (`anchorX`) AND its own screen position (`bubbleMidX`) sit off-route (`>= 180px`),
            // OR when a genuinely nearer on-route pole (`po.y >= eg.anchorY + 10`) exists!
            // When `eg` is a 3-digit standalone circular bubble (`seconds >= 100`, e.g. `s104112 f760..770` `(112..102)` on a side road while
            // the main highway overpass has NO traffic light pole and the green route sits at `x ~ 1380` vs pole `x = 1238`!),
            // check the active green route across mid-screen (`y = 180..320`) as well when `routeHorizonX <= 0`!
            int effRouteX = routeHorizonX;
            if (effRouteX <= 0 && mode == SceneMode::AmapNavigating) {
                long sMid = 0; int cMid = 0;
                const int mrX0 = isSplitNav ? 340 : 988;
                const int mrX1 = isSplitNav ? std::max(mrX0 + 60, (splitMapMaxX > 800 ? splitMapMaxX - 60 : 1120)) : 1760;
                for (int ry = 180; ry <= 320; ry += 8) {
                    for (int rx = mrX0; rx <= mrX1; rx += 8) {
                        Pixel rp = getPx(rgba, w, rx, ry);
                        if (rp.g >= 170 && rp.r <= 75 && (int)rp.g - rp.r >= 105 && (int)rp.g - rp.b >= 12) { sMid += rx; cMid++; }
                    }
                }
                if (cMid >= 8) effRouteX = (int)(sMid / cMid);
            }
            if (effRouteX > 0 && std::abs(eg.anchorX - effRouteX) >= 240 &&
                std::abs(bubbleMidX - effRouteX) >= 240) {
                eg.hasValidSeconds = false;
            } else if (eg.phases.size() == 1 && eg.phases[0].seconds >= 100 && effRouteX > 0 &&
                       std::abs(eg.anchorX - effRouteX) >= 135 && std::abs(bubbleMidX - effRouteX) >= 115) {
                // Only suppress a 3-digit circular bubble (`S9#760..765` `(112..107)` on a side road beside an overpass)
                // when `effRouteX` has NO traffic-light pole anywhere near the route (`!hasOnRoutePole`), NEVER suppressing
                // a genuine main-road curved/left-turn intersection (`S8#396..402` `(106..101)` or `S17#416..418` `(126..124)`)
                // whose traffic-light pole sits right on the road ahead!
                // Note: On curvature-shifted intersections (`S17#416..418` `(126..124)`), `eg.anchorX=1119` sits ~230px left of `effRouteX=1355`
                // while `bubbleMidX=1227` sits within `<= 145px` of `effRouteX` and `eg.matchedPole` is true; whereas on an overpass with a
                // side-road light (`S9#760..765` `(112..107)`), `eg.anchorX <= 1132` sits `>= 195px` off-route AND `turnDistanceMeters >= 1200`!
                bool hasMainRoadPole = eg.matchedPole && std::abs(eg.anchorX - effRouteX) <= 245;
                if (!hasMainRoadPole && std::abs(eg.anchorX - effRouteX) >= 185 && std::abs(bubbleMidX - effRouteX) >= 155) {
                    eg.hasValidSeconds = false;
                } else if (!eg.matchedPole && std::abs(bubbleMidX - effRouteX) >= 135) {
                    eg.hasValidSeconds = false;
                }
            } else if (eg.matchedPole && (effRouteX <= 0 || std::abs(eg.anchorX - effRouteX) >= 115)) {
                int minDyNearer = (routeHorizonX > 0 && std::abs(bubbleMidX - routeHorizonX) <= 115) ? 24 : 10;
                bool nearerOnRoutePole = false;
                for (const auto& po : poles) {
                    if (po.y >= eg.anchorY + minDyNearer && std::abs(po.x - eg.anchorX) >= 45 &&
                        (routeHorizonX <= 0 || std::abs(po.x - routeHorizonX) <= 90)) {
                        nearerOnRoutePole = true;
                        break;
                    }
                }
                if (nearerOnRoutePole) {
                    eg.hasValidSeconds = false;
                }
            }
        }

        int capsuleBonus = (eg.hasValidSeconds && eg.isArrowCapsule) ? 800 : 0;
        int routeAlignBonus = (!eg.isArrowCapsule && routeHorizonX > 0)
                              ? -std::min(120, std::abs(eg.anchorX - routeHorizonX) / 5)
                              : 0;
        int rank = (eg.hasValidSeconds ? 10000 : 0)
                 + capsuleBonus
                 + eg.anchorY * 3
                 + routeAlignBonus;
        if (rank > bestRank) {
            bestRank = rank;
        }
    }

    // Emit ALL valid candidate intersection groups sorted nearest-first (`rank` descending) so `HudTemporalTracker`
    // maintains simultaneous Near & Far intersection tracks with zero near/far ping-pong!
    struct RankedIdx { size_t idx; int rank; };
    std::vector<RankedIdx> ranked;
    for (size_t i = 0; i < evalGroups.size(); ++i) {
        const auto& eg = evalGroups[i];
        if (!eg.hasValidSeconds || eg.phases.empty()) continue;
        int capsuleBonus = eg.isArrowCapsule ? 800 : 0;
        int routeAlignBonus = (!eg.isArrowCapsule && routeHorizonX > 0)
                              ? -std::min(120, std::abs(eg.anchorX - routeHorizonX) / 5)
                              : 0;
        int r = 10000 + capsuleBonus + eg.anchorY * 3 + routeAlignBonus;
        ranked.push_back({i, r});
    }
    std::sort(ranked.begin(), ranked.end(), [](const RankedIdx& a, const RankedIdx& b) {
        return a.rank > b.rank;
    });
    for (const auto& ri : ranked) {
        const auto& eg = evalGroups[ri.idx];
        IntersectionLightGroup outG;
        outG.anchorX = eg.anchorX;
        outG.anchorY = eg.anchorY;
        outG.avgCy = eg.avgCy;
        outG.pillMidX = (eg.pillX0 + eg.pillX1) / 2;
        outG.routeDistX = (routeHorizonX > 0) ? std::abs(eg.anchorX - routeHorizonX) : 0;
        outG.matchedPole = eg.matchedPole;
        outG.isArrowCapsule = eg.isArrowCapsule;
        outG.phases = eg.phases;
        outGroups.push_back(std::move(outG));
    }
    if (!outGroups.empty()) {
        outLights = outGroups.front().phases;
    }
}

// Bold sans-serif digit classifier using 7x5 normalized template matching
// (`invertWhiteOnDark = false`: black ink on white pill; `invertWhiteOnDark = true`: white ink on red/blue pill!)
int decodeBoldSansDigit(const uint8_t* rgba, int w, int x0, int y0, int x1, int y1, bool invertWhiteOnDark = false) {
    int dw = x1 - x0 + 1;
    int dh = y1 - y0 + 1;
    if (dh < 15 || dh > 46 || dw < 3 || dw > 34) return -1;

    auto isInk = [&](int x, int y) -> bool {
        Pixel p = getPx(rgba, w, x, y);
        if (invertWhiteOnDark) return lumOf(p) >= 182 && std::min({p.r, p.g, p.b}) >= 140;
        return lumOf(p) < 135;
    };

    float aspect = (float)dw / dh;
    if (aspect <= 0.49f) {
        int rightStem = 0, stemTot = 0;
        for (int y = y0 + 2; y <= y1 - 2; ++y) {
            for (int x = x0 + dw / 2; x <= x1; ++x) {
                stemTot++;
                if (isInk(x, y)) rightStem++;
            }
        }
        return (stemTot > 0 && rightStem * 100 / stemTot >= 52) ? 1 : -1;
    }
    if (aspect > 0.92f) return -1;

    float g[7][5] = {};
    for (int gy = 0; gy < 7; ++gy) {
        int sy0 = y0 + (gy * dh) / 7;
        int sy1 = y0 + ((gy + 1) * dh - 1) / 7;
        for (int gx = 0; gx < 5; ++gx) {
            int sx0 = x0 + (gx * dw) / 5;
            int sx1 = x0 + ((gx + 1) * dw - 1) / 5;
            int hits = 0, cnt = 0;
            for (int y = sy0; y <= sy1; ++y) {
                for (int x = sx0; x <= sx1; ++x) {
                    cnt++;
                    if (isInk(x, y)) hits++;
                }
            }
            g[gy][gx] = cnt > 0 ? (float)hits / cnt : 0.0f;
        }
    }

    // Handle wide-serif `'1'` (`aspect = 0.50..0.58`) without ever misclassifying `'4'` (`aspect ~ 0.65`, which has full crossbar `g[5][0..1] >= 0.45`):
    if (aspect <= 0.57f && g[3][0] < 0.20f && g[4][0] < 0.25f && g[5][0] < 0.25f) {
        int rightStem = 0, stemTot = 0;
        for (int y = y0 + 2; y <= y1 - 2; ++y) {
            for (int x = x0 + dw / 2; x <= x1; ++x) {
                stemTot++;
                if (isInk(x, y)) rightStem++;
            }
        }
        if (stemTot > 0 && rightStem * 100 / stemTot >= 52) return 1;
    }

    // 7x5 reference bitmaps of Amap's bold DIN/PingFang sans-serif digits (0, 2, 3, 4, 5, 6, 7, 8, 9)
    static constexpr uint8_t kTemplates[10][7][5] = {
        // 0
        {{0,1,1,1,0},{1,1,0,1,1},{1,0,0,0,1},{1,0,0,0,1},{1,0,0,0,1},{1,1,0,1,1},{0,1,1,1,0}},
        // 1 (handled above)
        {{0,0,1,1,0},{0,1,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0}},
        // 2
        {{0,1,1,1,0},{1,0,0,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,0,0},{1,1,0,0,0},{1,1,1,1,1}},
        // 3 (note top flat bar + diagonal/middle pinch in Amap font!)
        {{1,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,1,1},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}},
        // 4
        {{0,0,0,1,1},{0,0,1,1,1},{0,1,0,1,1},{1,0,0,1,1},{1,1,1,1,1},{0,0,0,1,1},{0,0,0,1,1}},
        // 5
        {{1,1,1,1,1},{1,1,0,0,0},{1,1,1,1,0},{0,0,0,1,1},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}},
        // 6
        {{0,1,1,1,0},{1,1,0,0,0},{1,1,1,1,0},{1,1,0,1,1},{1,0,0,0,1},{1,1,0,1,1},{0,1,1,1,0}},
        // 7
        {{1,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,0,1,0,0},{0,1,1,0,0},{0,1,1,0,0},{0,1,0,0,0}},
        // 8
        {{0,1,1,1,0},{1,1,0,1,1},{1,1,0,1,1},{0,1,1,1,0},{1,1,0,1,1},{1,1,0,1,1},{0,1,1,1,0}},
        // 9
        {{0,1,1,1,0},{1,1,0,1,1},{1,0,0,1,1},{0,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,0,0}},
    };

    // Also add classic rounded-top '3' variant so both flat-top '3' (`385米`) and round-top '3' match!
    static constexpr uint8_t kAlt3[7][5] = {
        {0,1,1,1,0},{1,0,0,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}
    };

    int bestDig = -1;
    float bestErr = 999.0f;
    for (int d = 0; d <= 9; ++d) {
        if (d == 1) continue;
        float err = 0.0f;
        for (int gy = 0; gy < 7; ++gy) {
            for (int gx = 0; gx < 5; ++gx) {
                float diff = g[gy][gx] - (float)kTemplates[d][gy][gx];
                err += diff * diff;
            }
        }
        if (d == 3) {
            float errAlt = 0.0f;
            for (int gy = 0; gy < 7; ++gy) {
                for (int gx = 0; gx < 5; ++gx) {
                    float diff = g[gy][gx] - (float)kAlt3[gy][gx];
                    errAlt += diff * diff;
                }
            }
            err = std::min(err, errAlt);
        }
        if (err < bestErr) {
            bestErr = err;
            bestDig = d;
        }
    }

    if (bestDig == 5 || bestDig == 6) {
        float lowerLeftInk = std::max(g[4][0], g[4][1] * 0.85f);
        float upperRightInk = std::max(g[1][4], g[2][4]);
        if (lowerLeftInk >= 0.42f) {
            bestDig = (upperRightInk >= 0.42f) ? 8 : 6;
        } else {
            bestDig = 5;
        }
    }
    if (bestDig == 8 && g[1][4] < 0.25f && g[2][4] < 0.24f && g[4][0] >= 0.50f) {
        bestDig = 6;
    }
    if (bestDig == 6 && g[1][4] >= 0.50f && g[4][0] >= 0.50f) {
        bestDig = 8;
    }
    // Disambiguate '9' vs '8' (when '9' has open lower-left `g[4][0] < 0.32` while '8' has closed lower-left `>= 0.55`):
    if (bestDig == 8 && g[4][0] < 0.30f && g[1][4] >= 0.55f) {
        bestDig = 9;
    }
    if (bestDig == 9 && g[4][0] >= 0.55f && g[1][4] >= 0.55f) {
        bestDig = 8;
    }

    // Disambiguate '0' vs '8' strictly by center cell `g[3][2]`!
    if (bestDig == 0 || bestDig == 8) {
        bestDig = (g[3][2] >= 0.35f) ? 8 : 0;
    }

    return (bestErr <= 10.8f) ? bestDig : -1;
}

int decodeBoldBlackDigit(const uint8_t* rgba, int w, int x0, int y0, int x1, int y1) {
    return decodeBoldSansDigit(rgba, w, x0, y0, x1, y1, false);
}

int readSpeedLimitInsideRing(const uint8_t* rgba, int w, int cx, int cy, int outerR) {
    int innerR = outerR - 6;
    if (innerR < 14) return -1;

    int interiorRed = 0, interiorWhite = 0, interiorDark = 0, interiorTot = 0;
    for (int y = cy - innerR + 3; y <= cy + innerR - 3; ++y) {
        for (int x = cx - innerR + 2; x <= cx + innerR - 2; ++x) {
            int dx = x - cx, dy = y - cy;
            if (dx * dx + dy * dy > (innerR - 1) * (innerR - 1)) continue;
            interiorTot++;
            Pixel p = getPx(rgba, w, x, y);
            if (p.r >= 175 && p.g <= 95 && p.b <= 95) interiorRed++;
            int lum = lumOf(p);
            if (lum >= 190) interiorWhite++;
            else if (lum < 135) interiorDark++;
        }
    }
    if (interiorRed >= 4) return -1;
    if (interiorWhite < interiorTot * 0.40f || interiorDark < interiorTot * 0.12f) return -1;

    int sy0 = cy - 14, sy1 = cy + 14;
    int sx0 = cx - innerR + 1, sx1 = cx + innerR - 1;
    int bw = sx1 - sx0 + 1;
    std::vector<int> colDark(bw, 0);
    for (int x = sx0; x <= sx1; ++x) {
        int c = 0;
        for (int y = sy0; y <= sy1; ++y) {
            int dx = x - cx, dy = y - cy;
            if (dx * dx + dy * dy > innerR * innerR) continue;
            if (lumOf(getPx(rgba, w, x, y)) < 135) c++;
        }
        colDark[x - sx0] = c;
    }

    struct CharBox { int x0, x1, y0, y1; };
    std::vector<CharBox> chars;
    int st = -1;
    for (int i = 0; i <= bw; ++i) {
        bool on = (i < bw && colDark[i] >= 2);
        if (on && st < 0) st = i;
        else if (!on && st >= 0) {
            int cx0 = sx0 + st, cx1 = sx0 + i - 1;
            int cyMin = sy1, cyMax = sy0;
            for (int y = sy0; y <= sy1; ++y) {
                for (int x = cx0; x <= cx1; ++x) {
                    int dx = x - cx, dy = y - cy;
                    if (dx * dx + dy * dy <= innerR * innerR &&
                        lumOf(getPx(rgba, w, x, y)) < 135) {
                        if (y < cyMin) cyMin = y;
                        if (y > cyMax) cyMax = y;
                    }
                }
            }
            if (cyMax - cyMin + 1 >= 15 && cyMax - cyMin + 1 <= 30) {
                int cw = cx1 - cx0 + 1;
                int ch = cyMax - cyMin + 1;
                // On 3-digit `(100)` / `(120)` speed-limit rings (`s104112 f4584`, `w=32, h=24`), the two rightmost digits (`00` or `20`)
                // have anti-aliased inner edges (`lum ~ 125 < 135`) that touch by 1px at the pinch column!
                // Split cleanly at the minimum-ink column near the midpoint whenever `cw >= ch * 1.18f`!
                if (cw >= 24 && cw >= (int)(ch * 1.18f)) {
                    int midI = st + cw / 2;
                    int bestSplitI = midI, bestSplitCnt = 999;
                    for (int si = std::max(st + 8, midI - 4); si <= std::min(i - 9, midI + 4); ++si) {
                        if (colDark[si] < bestSplitCnt) { bestSplitCnt = colDark[si]; bestSplitI = si; }
                    }
                    int splitX = sx0 + bestSplitI;
                    chars.push_back({cx0, splitX - 1, cyMin, cyMax});
                    chars.push_back({splitX + 1, cx1, cyMin, cyMax});
                } else {
                    chars.push_back({cx0, cx1, cyMin, cyMax});
                }
            }
            st = -1;
        }
    }

    if (chars.size() != 2 && chars.size() != 3) return -1;
    if (std::abs(chars.front().y0 - chars.back().y0) > 3 ||
        std::abs(chars.front().y1 - chars.back().y1) > 3) return -1;

    int val = 0;
    for (const auto& cb : chars) {
        int d = decodeBoldBlackDigit(rgba, w, cb.x0, cb.y0, cb.x1, cb.y1);
        if (d < 0) return -1;
        val = val * 10 + d;
    }

    switch (val) {
        case 20: case 30: case 35: case 40: case 45:
        case 50: case 60: case 70: case 80: case 90:
        case 100: case 110: case 120:
            return val;
        default:
            return -1;
    }
}

int readPillDistanceMeters(const uint8_t* rgba, int w, int pillX0, int pillX1, int cy) {
    int sy0 = cy - 16, sy1 = cy + 16;
    if (pillX1 - pillX0 < 24) return -1;

    auto isWhiteOrPinkBg = [](Pixel q) {
        int l = lumOf(q);
        return (l >= 202 && std::abs((int)q.r - q.b) <= 38) ||
               (l >= 194 && q.r >= 225 && q.g >= 168 && q.b >= 160 && (int)q.r - q.b <= 85);
    };

    // Trim any outside dark road/ramp pixels at the outer rounded pill corners (`pillX0` / `pillX1`)
    // BEFORE column scanning so dark asphalt (`100米` on `f07004` or `140米` on `f01825`) NEVER creates a fake leading `'1'`!
    while (pillX0 < pillX1 - 24) {
        Pixel pt = getPx(rgba, w, pillX0, cy - 12);
        Pixel pm = getPx(rgba, w, pillX0, cy);
        Pixel pb = getPx(rgba, w, pillX0, cy + 12);
        if (isWhiteOrPinkBg(pt) && isWhiteOrPinkBg(pm) && isWhiteOrPinkBg(pb)) break;
        pillX0++;
    }
    while (pillX1 > pillX0 + 24) {
        Pixel pt = getPx(rgba, w, pillX1, cy - 12);
        Pixel pm = getPx(rgba, w, pillX1, cy);
        Pixel pb = getPx(rgba, w, pillX1, cy + 12);
        if (isWhiteOrPinkBg(pt) && isWhiteOrPinkBg(pm) && isWhiteOrPinkBg(pb)) break;
        pillX1--;
    }

    int bw = pillX1 - pillX0 + 1;
    std::vector<int> colDark(bw, 0);
    for (int x = pillX0; x <= pillX1; ++x) {
        // Inside the white pill (including pink-tinted overspeed screen-edge flash where white pill is `(251,194,187)`, `lum=206`),
        // `cy - 17` or `cy + 17` (safely outside the `cy-13..cy+13` bold digit height!) has bright pill background (`lum >= 196`)!
        bool hasWhiteBg = (lumOf(getPx(rgba, w, x, cy - 17)) >= 196) ||
                          (lumOf(getPx(rgba, w, x, cy + 17)) >= 196);
        if (!hasWhiteBg) continue;
        int c = 0;
        for (int y = sy0 + 1; y <= sy1 - 1; ++y) {
            Pixel p = getPx(rgba, w, x, y);
            if (lumOf(p) < 130 && p.r < 140) c++;
        }
        colDark[x - pillX0] = c;
    }

    struct Span { int x0, x1, y0, y1; };
    std::vector<Span> spans;
    int st = -1;
    for (int i = 0; i <= bw; ++i) {
        bool on = (i < bw && colDark[i] >= 2);
        if (on && st < 0) st = i;
        else if (!on && st >= 0) {
            int cx0 = pillX0 + st, cx1 = pillX0 + i - 1;
            int cyMin = sy1, cyMax = sy0;
            for (int y = sy0 + 1; y <= sy1 - 1; ++y) {
                for (int x = cx0; x <= cx1; ++x) {
                    if (lumOf(getPx(rgba, w, x, y)) < 130) {
                        if (y < cyMin) cyMin = y;
                        if (y > cyMax) cyMax = y;
                    }
                }
            }
            int sh = cyMax - cyMin + 1;
            int sw = cx1 - cx0 + 1;
            if (sh >= 17 && sh <= 30) {
                // Split touching bold digits (`77` in `775米` on `f04623`, or `73` in `735米` on `f04658` where `sw >= sh * 1.12`)!
                if (sw >= 24 && sw >= (int)(sh * 1.12f) && sw <= 48) {
                    int midI = st + sw / 2;
                    int bestSi = midI, bestCnt = 999;
                    for (int si = std::max(st + 8, midI - 5); si <= std::min(i - 9, midI + 5); ++si) {
                        if (colDark[si] < bestCnt) { bestCnt = colDark[si]; bestSi = si; }
                    }
                    int splitX = pillX0 + bestSi;
                    spans.push_back({cx0, splitX - 1, cyMin, cyMax});
                    spans.push_back({splitX + 1, cx1, cyMin, cyMax});
                } else {
                    spans.push_back({cx0, cx1, cyMin, cyMax});
                }
            }
            st = -1;
        }
    }

    for (size_t startIdx = 0; startIdx < spans.size(); ++startIdx) {
        int dist = 0, digitsRead = 0;
        bool hasUnitMi = false;
        for (size_t k = startIdx; k < spans.size(); ++k) {
            if (k > startIdx && spans[k].x0 - spans[k - 1].x1 > 16) break;
            int sw = spans[k].x1 - spans[k].x0 + 1;
            int sh = spans[k].y1 - spans[k].y0 + 1;
            // Chinese char `"米"` (`sw >= sh * 0.85` and `sw <= 34`): MUST have central cross ink (`midInk >= 22%`)
            // AND must NOT have solid vertical border walls along BOTH `x0` and `x1` (rejects `[C]`/`[E]` boxes in `(ETC)`
            // without rejecting `"米"` whose left horizontal crossbar touches `x0..x0+1` on a few middle rows!).
            if (digitsRead >= 1 && sw >= sh * 0.85f && sw <= 34) {
                int midInk = 0, midTot = 0, leftWall = 0, rightWall = 0;
                int xM0 = spans[k].x0 + sw / 4, xM1 = spans[k].x1 - sw / 4;
                int yM0 = spans[k].y0 + sh / 4, yM1 = spans[k].y1 - sh / 4;
                for (int my = yM0; my <= yM1; ++my) {
                    if (lumOf(getPx(rgba, w, spans[k].x0, my)) < 125) leftWall++;
                    if (lumOf(getPx(rgba, w, spans[k].x1, my)) < 125) rightWall++;
                    for (int mx = xM0; mx <= xM1; ++mx) {
                        midTot++;
                        if (lumOf(getPx(rgba, w, mx, my)) < 135) midInk++;
                    }
                }
                int wallRows = yM1 - yM0 + 1;
                if (midTot > 0 && midInk * 100 / midTot >= 22 &&
                    !(wallRows >= 8 && leftWall == wallRows && rightWall == wallRows)) {
                    hasUnitMi = true;
                }
                break;
            }
            int d = decodeBoldBlackDigit(rgba, w, spans[k].x0, spans[k].y0, spans[k].x1, spans[k].y1);
            if (d < 0) break;
            dist = dist * 10 + d;
            digitsRead++;
            if (digitsRead >= 4) break;
        }
        // Amap floating camera distances are ALWAYS quantized in 5m steps (`10, 15, 20, 25, ..., 395, 410, 775` — verified 0 exceptions across 2,829 GT frames!),
        // so background road lane stripes / guardrail posts reading `8m`, `11m`, `111m`, `411m` (`dist % 5 != 0` or `dist < 10`) are 100% non-pill artifacts!
        if (digitsRead >= 1 && hasUnitMi && dist >= 10 && dist <= 1999 && (dist % 5) == 0) return dist;
    }
    return -1;
}

// Read 2-line white-on-red camera distance (`多人被拍 / 265米`, `近期新增 / 135米`, `495米` in `f05986, f06006, f06944, f06962, f07034`):
int readRedPillDistanceMeters(const uint8_t* rgba, int w, int h, int pillX0, int pillX1, int cy) {
    pillX0 = std::max(120, pillX0);
    pillX1 = std::min(w - 10, pillX1);
    if (pillX1 - pillX0 < 28) return -1;

    auto isWhiteOnRed = [&](int x, int y) -> bool {
        Pixel p = getPx(rgba, w, x, y);
        return lumOf(p) >= 185 && std::min({p.r, p.g, p.b}) >= 145;
    };
    auto isRedBgPx = [&](int x, int y) -> bool {
        Pixel p = getPx(rgba, w, x, y);
        return p.r >= 155 && p.g <= 88 && p.b <= 88 && (int)p.r - (int)p.g >= 85;
    };

    // Trim `pillX0` & `pillX1` strictly to columns backed by the red enforcement pill (`cy - 10` or `cy + 8`)
    // so bright daytime sky/buildings outside the left cap NEVER merge into `colW`!
    while (pillX0 < pillX1 - 28 && !isRedBgPx(pillX0, std::max(0, cy - 8)) && !isRedBgPx(pillX0, std::min(h - 1, cy + 8))) pillX0++;
    while (pillX1 > pillX0 + 28 && !isRedBgPx(pillX1, std::max(0, cy - 8)) && !isRedBgPx(pillX1, std::min(h - 1, cy + 8))) pillX1--;

    // Locate exact vertical gap between Row 1 (`多人被拍` / `近期新增`, ending around `cy + 2..cy + 6`)
    // and Row 2 (`265米`, starting around `cy + 7..cy + 12` and extending to `cy + 28..cy + 31`):
    int sy0 = std::max(0, cy + 5);
    int sy1 = std::min(h - 2, cy + 33);
    for (int y = std::max(0, cy + 2); y <= std::min(h - 2, cy + 12); ++y) {
        int rowW = 0;
        for (int x = pillX0 + 6; x <= pillX1 - 6; ++x) if (isWhiteOnRed(x, y)) rowW++;
        if (rowW <= 1) {
            sy0 = y + 1; // Clean blank red separator row right above Row-2 distance!
        } else if (sy0 > cy + 5 && rowW >= 6) {
            break;
        }
    }
    if (sy1 - sy0 < 15) return -1;

    int bw = pillX1 - pillX0 + 1;
    std::vector<int> colW(bw, 0);
    for (int x = pillX0; x <= pillX1; ++x) {
        if (!isRedBgPx(x, std::max(0, sy0 - 2)) && !isRedBgPx(x, std::min(h - 1, sy1 + 1)) && !isWhiteOnRed(x, (sy0 + sy1) / 2)) continue;
        int c = 0;
        for (int y = sy0; y <= sy1; ++y) {
            if (isWhiteOnRed(x, y)) c++;
        }
        colW[x - pillX0] = c;
    }

    struct Span { int x0, x1, y0, y1; };
    std::vector<Span> spans;
    int st = -1;
    for (int i = 0; i <= bw; ++i) {
        bool on = (i < bw && colW[i] >= 2);
        if (on && st < 0) st = i;
        else if (!on && st >= 0) {
            int cx0 = pillX0 + st, cx1 = pillX0 + i - 1;
            int cyMin = sy1, cyMax = sy0, maxCol = 0;
            for (int ii = st; ii < i; ++ii) maxCol = std::max(maxCol, colW[ii]);
            for (int y = sy0; y <= sy1; ++y) {
                for (int x = cx0; x <= cx1; ++x) {
                    if (isWhiteOnRed(x, y)) {
                        if (y < cyMin) cyMin = y;
                        if (y > cyMax) cyMax = y;
                    }
                }
            }
            int sh = cyMax - cyMin + 1;
            int sw = cx1 - cx0 + 1;
            if (maxCol >= 3 && sh >= 14 && sh <= 25) {
                // Split adjacent digits on compact red pills ONLY when genuinely wide enough for 2 digits (`sw >= sh * 1.15 && sw >= 21`);
                // NEVER split a single wide `'0'` (`sw=18..19, sh=16..17` in `410米` on `S10#1826`) into two `'1'`s (`411`)!
                if (sw >= 21 && sw >= (int)(sh * 1.15f) && sw <= 42) {
                    int midI = st + sw / 2;
                    int bestSi = midI, bestCnt = 999;
                    for (int si = std::max(st + 6, midI - 4); si <= std::min(i - 7, midI + 4); ++si) {
                        if (colW[si] < bestCnt) { bestCnt = colW[si]; bestSi = si; }
                    }
                    if (sw >= 22 || bestCnt <= 2) {
                        int splitX = pillX0 + bestSi;
                        spans.push_back({cx0, splitX - 1, cyMin, cyMax});
                        spans.push_back({splitX + 1, cx1, cyMin, cyMax});
                    } else {
                        spans.push_back({cx0, cx1, cyMin, cyMax});
                    }
                } else if (sw <= 26) {
                    spans.push_back({cx0, cx1, cyMin, cyMax});
                }
            }
            st = -1;
        }
    }

    for (size_t startIdx = 0; startIdx < spans.size(); ++startIdx) {
        int dist = 0, digitsRead = 0;
        bool hasUnitMi = false;
        for (size_t k = startIdx; k < spans.size(); ++k) {
            if (k > startIdx && spans[k].x0 - spans[k - 1].x1 > 14) break;
            int sw = spans[k].x1 - spans[k].x0 + 1;
            int sh = spans[k].y1 - spans[k].y0 + 1;
            if (digitsRead >= 1 && sw >= sh * 0.85f) {
                hasUnitMi = true;
                break;
            }
            int d = decodeBoldSansDigit(rgba, w, spans[k].x0, spans[k].y0, spans[k].x1, spans[k].y1, true);
            if (d < 0) break;
            dist = dist * 10 + d;
            digitsRead++;
            if (digitsRead >= 4) break;
        }
        if (digitsRead >= 1 && hasUnitMi && dist >= 10 && dist <= 1999 && (dist % 5) == 0) return dist;
    }
    return -1;
}

// Detect continuous vertical Interval Average-Speed Capsule (`区间车速` + `剩余公里/剩余米`, `x = 840..960, y = 170..366`)
// directly below Amap's `(904, 96)` speedometer ball!
// Populates `outInterval` with:
//   - `isOverspeedRed`: true when capsule background turns crimson/coral (`83 区间车速 / 981 剩余米` or daytime coral `(250, 92, 94)` in `f6020`), false when blue (`117 / 7.8公里` in `f1556`)
//   - `avgSpeedKmh`: upper white bold digits (`y = 176..228`, e.g. `117`, `83`)
//   - `remainingMeters`: lower white bold digits + decimal + unit (`y = 276..354`, e.g. `7800` for `7.8公里`, `981` for `981米`)
bool detectVerticalIntervalSpeedCapsule(const uint8_t* rgba, int w, int h, bool navTopButtonsOpen, IntervalSpeedStatus& outInterval, bool isCompact123 = false) {
    outInterval = {};
    // Note: Do NOT gate on `turnCardBottomY > 380`! A 3D highway junction zoom card (`effectiveCardMaskBottomY = 610`)
    // sits purely on the left (`x <= 804`) and does NOT hide or shift the vertical interval capsule at `x = 840..960`!
    // Only skip when `navTopButtonsOpen` (top action bar open, which pushes the speedometer/capsule down).
    if (navTopButtonsOpen || h < 720) return false;
    const int xShift = isCompact123 ? -132 : 0;
    auto isCapsuleBluePx = [](Pixel q) {
        return q.b >= 175 && q.r <= 65 && q.g >= 68 && (int)q.b - (int)q.r >= 125;
    };
    // Daytime overspeed red capsule has a vertical crimson-to-coral gradient (`(250,48,50)` top -> `(251,100,101)` bottom)!
    auto isCapsuleRedPx = [](Pixel q) {
        return q.r >= 190 && q.g <= 116 && q.b <= 116 &&
               (int)q.r - (int)q.g >= 115 && (int)q.r - (int)q.b >= 115;
    };
    int bluePx = 0, redPx = 0, totPx = 0;
    for (int y = 178; y <= 362; y += 8) {
        for (int x = 852 + xShift; x <= 956 + xShift; x += 8) {
            totPx++;
            Pixel q = getPx(rgba, w, x, y);
            if (isCapsuleBluePx(q)) bluePx++;
            else if (isCapsuleRedPx(q)) redPx++;
        }
    }
    if (bluePx < totPx * 56 / 100 && redPx < totPx * 56 / 100) return false;

    outInterval.active = true;
    outInterval.isOverspeedRed = (redPx > bluePx);

    auto isWhiteInk = [&](int x, int y) {
        Pixel p = getPx(rgba, w, x, y);
        return lumOf(p) >= 185 && std::min({p.r, p.g, p.b}) >= 145;
    };

    auto isCapsuleColorBg = [&](int x, int y) {
        Pixel q = getPx(rgba, w, x, y);
        if (q.b >= 165 && q.r <= 78 && q.g >= 62 && (int)q.b - (int)q.r >= 110) return true;
        if (q.r >= 175 && q.g <= 122 && q.b <= 122 &&
            (int)q.r - (int)q.g >= 100 && (int)q.r - (int)q.b >= 100) return true;
        return false;
    };
    // Require the white pixel to be INSIDE the capsule (bounded by capsule color on BOTH sides or vertically),
    // so bright daytime map background outside the rounded bottom corners (`x >= 942, y >= 332`) NEVER leaks into `unitY0..unitY1`!
    auto isCapsuleWhiteInk = [&](int x, int y) {
        if (!isWhiteInk(x, y)) return false;
        bool hBounded = isCapsuleColorBg(842 + xShift, y) || isCapsuleColorBg(958 + xShift, y);
        bool vBounded = isCapsuleColorBg(x, std::max(160, y - 24)) || isCapsuleColorBg(x, std::min(365, y + 24));
        if (y >= 322) {
            // Near the rounded bottom cap (`y = 322..358`), verify local capsule color directly above (`y - 16`)
            // and either left/right (`x ± 6`) so bright map background outside the bottom corners NEVER leaks into `unitY0..unitY1`!
            return (isCapsuleColorBg(std::max(842 + xShift, x - 6), y) ||
                    isCapsuleColorBg(std::min(958 + xShift, x + 6), y) ||
                    isCapsuleColorBg(x, std::max(160, y - 16))) &&
                   isCapsuleColorBg(x, std::max(160, y - 24));
        }
        return hBounded || vBounded;
    };

    struct YBand { int y0, y1; };
    std::vector<YBand> bands;
    int bst = -1, bgap = 0;
    for (int y = 162; y <= 358; ++y) {
        int wc = 0;
        for (int x = 856 + xShift; x <= 952 + xShift; ++x) if (isCapsuleWhiteInk(x, y)) wc++;
        if (wc >= 3) {
            if (bst < 0) bst = y;
            bgap = 0;
        } else if (bst >= 0) {
            bgap++;
            if (bgap >= 3 || y == 358) {
                int by1 = y - bgap;
                if (by1 - bst + 1 >= 8) bands.push_back({bst, by1});
                bst = -1;
                bgap = 0;
            }
        }
    }

    int avgY0 = 166, avgY1 = 222;
    int remY0 = 266, remY1 = 322;
    int unitY0 = 320, unitY1 = 354;
    for (const auto& b : bands) {
        int bh = b.y1 - b.y0 + 1;
        if (bh >= 28 && bh <= 48 && b.y0 <= 195) {
            avgY0 = std::max(162, b.y0 - 1);
            avgY1 = std::min(226, b.y1 + 1);
        } else if (bh >= 28 && bh <= 48 && b.y0 >= 258 && b.y0 <= 298) {
            remY0 = std::max(260, b.y0 - 1);
            remY1 = std::min(326, b.y1 + 1);
            unitY0 = remY1 + 8;
            unitY1 = std::min(358, remY1 + 34);
        }
    }

    auto splitAndCollectSpans = [&](int x0, int x1, int y0, int y1) {
        struct Span { int x0, x1, y0, y1; };
        std::vector<Span> outSpans;
        int bw = x1 - x0 + 1;
        std::vector<int> col(bw, 0);
        for (int x = x0; x <= x1; ++x) {
            int c = 0;
            for (int y = y0; y <= y1; ++y) if (isCapsuleWhiteInk(x, y)) c++;
            col[x - x0] = c;
        }
        int st = -1;
        for (int i = 0; i <= bw; ++i) {
            bool on = (i < bw && col[i] >= 2);
            if (on && st < 0) st = i;
            else if (!on && st >= 0) {
                int sx0 = x0 + st, sx1 = x0 + i - 1, sy0 = y1, sy1 = y0;
                for (int y = y0; y <= y1; ++y)
                    for (int x = sx0; x <= sx1; ++x)
                        if (isCapsuleWhiteInk(x, y)) { sy0 = std::min(sy0, y); sy1 = std::max(sy1, y); }
                if (sy1 >= sy0) {
                    int sw = sx1 - sx0 + 1, sh = sy1 - sy0 + 1;
                    // Split `'7.'` kerning pair (`7.8` or `4.1` if overhanging) OR touching bold digits (`sw >= sh * 1.12`)
                    if (sw >= 34 && sw <= 44 && sh >= 32 && sh <= 45) {
                        int upR = 0, loR = 0;
                        for (int y = sy0; y <= sy1 - 12; ++y)
                            for (int x = sx1 - 8; x <= sx1; ++x) if (isCapsuleWhiteInk(x, y)) upR++;
                        for (int y = sy1 - 10; y <= sy1; ++y)
                            for (int x = sx1 - 8; x <= sx1; ++x) if (isCapsuleWhiteInk(x, y)) loR++;
                        if (upR == 0 && loR >= 8) {
                            int spX = sx1 - 9;
                            while (spX > sx0 + 16) {
                                bool anyU = false;
                                for (int y = sy0; y <= sy1 - 11; ++y) if (isCapsuleWhiteInk(spX, y)) { anyU = true; break; }
                                if (anyU) break;
                                spX--;
                            }
                            outSpans.push_back({sx0, spX, sy0, sy1});
                            outSpans.push_back({spX + 1, sx1, sy1 - 9, sy1});
                            st = -1;
                            continue;
                        }
                    }
                    if (sw >= 36 && sw >= (int)(sh * 1.15f) && sh >= 28) {
                        int midI = st + sw / 2, bestSi = midI, bestCnt = 999;
                        for (int si = std::max(st + 10, midI - 6); si <= std::min(i - 11, midI + 6); ++si) {
                            if (col[si] < bestCnt) { bestCnt = col[si]; bestSi = si; }
                        }
                        int spX = x0 + bestSi;
                        outSpans.push_back({sx0, spX - 1, sy0, sy1});
                        outSpans.push_back({spX + 1, sx1, sy0, sy1});
                    } else {
                        outSpans.push_back({sx0, sx1, sy0, sy1});
                    }
                }
                st = -1;
            }
        }
        return outSpans;
    };

    // 1) Read upper Interval Average Speed (`avgY0..avgY1`, e.g. `117`, `83`, `78`, `76` km/h)
    {
        auto avgSpans = splitAndCollectSpans(845 + xShift, 954 + xShift, avgY0, avgY1);
        int avgVal = 0, avgDigs = 0;
        for (const auto& sp : avgSpans) {
            int sh = sp.y1 - sp.y0 + 1;
            if (sh >= 28 && sh <= 46) {
                int d = decodeBoldSansDigit(rgba, w, sp.x0, sp.y0, sp.x1, sp.y1, true);
                if (d >= 0) { avgVal = avgVal * 10 + d; avgDigs++; }
                else { avgDigs = -99; break; }
            }
        }
        if (avgDigs >= 1 && avgDigs <= 3 && avgVal >= 5 && avgVal <= 240) {
            outInterval.avgSpeedKmh = avgVal;
        }
    }

    // 2) Read lower Remaining Distance (`remY0..remY1` + unit `unitY0..unitY1`, e.g. `996 剩余米`)
    auto spans = splitAndCollectSpans(845 + xShift, 954 + xShift, remY0, remY1);
    int intVal = 0, fracVal = 0, fracDigits = 0, digitsRead = 0;
    bool seenDot = false;
    for (const auto& sp : spans) {
        int sw = sp.x1 - sp.x0 + 1, sh = sp.y1 - sp.y0 + 1;
        if (!seenDot && digitsRead >= 1 && sw >= 4 && sw <= 13 && sh >= 4 && sh <= 13 && sp.y0 >= remY1 - 16) {
            seenDot = true;
            continue;
        }
        if (sh < 28 || sh > 46) continue;
        int d = decodeBoldSansDigit(rgba, w, sp.x0, sp.y0, sp.x1, sp.y1, true);
        if (d < 0) { intVal = -1; break; }
        if (!seenDot) intVal = intVal * 10 + d;
        else { fracVal = fracVal * 10 + d; fracDigits++; }
        digitsRead++;
    }
    if (digitsRead >= 1 && intVal >= 0) {
        // Measure `"剩余公里"` (4 chars, `uWidth ~ 92..104px`) vs `"剩余米"` (3 chars, `uWidth ~ 60..76px`)
        // strictly inside the centered unit text row (`unitY0..std::min(342, unitY1)`), ignoring any stray corner pixels
        // separated by a wide gap from the centered unit text!
        const int uYMax = std::min(342, unitY1);
        const int uX0 = 846 + xShift;
        const int uX1 = 954 + xShift;
        int uMinX = 9999, uMaxX = 0;
        int runStart = -1, gap = 0;
        int bestS = -1, bestE = -1;
        for (int x = uX0; x <= uX1 + 1; ++x) {
            int uc = 0;
            if (x <= uX1) {
                for (int y = unitY0; y <= uYMax; ++y) {
                    if (isCapsuleWhiteInk(x, y)) uc++;
                }
            }
            if (uc >= 2) {
                if (runStart < 0) runStart = x;
                gap = 0;
            } else if (runStart >= 0) {
                gap++;
                if (gap >= 14 || x > uX1) {
                    int runEnd = x - gap;
                    int rCx = (runStart + runEnd) / 2;
                    int capCx = 898 + xShift;
                    if (std::abs(rCx - capCx) <= 22 && (runEnd - runStart) > (bestE - bestS)) {
                        bestS = runStart;
                        bestE = runEnd;
                    }
                    runStart = -1;
                    gap = 0;
                }
            }
        }
        if (bestS >= 0 && bestE >= bestS) {
            uMinX = bestS;
            uMaxX = bestE;
        }
        int uWidth = (uMaxX >= uMinX) ? (uMaxX - uMinX + 1) : 0;
        bool isKm = seenDot || (intVal < 100 && uWidth >= 86);
        if (isKm) {
            double km = (double)intVal;
            double sc = 1.0;
            for (int k = 0; k < fracDigits; ++k) sc *= 10.0;
            if (fracDigits > 0) km += (double)fracVal / sc;
            outInterval.remainingMeters = (int)std::round(km * 1000.0);
        } else {
            outInterval.remainingMeters = intVal;
        }
    }
    return true;
}

// Dedicated fixed-slot reader for Amap's Bottom-Center Road-Name + Speed-Limit Bar (`y >= 634`, e.g. `[(120) 高速路段]`, `[(80) 快速路]`):
int readFixedBottomRoadLimitTile(const uint8_t* rgba, int w, int h, SceneMode mode, bool isCompact123 = false) {
    if (mode != SceneMode::AmapNavigating || h < 700 || w < 1920) return 0;
    auto isRingRed = [](Pixel p) {
        return p.r >= 175 && p.g <= 92 && p.b <= 122 &&
               (int)p.r - (int)p.g >= 95 && (int)p.r - (int)p.b >= 68;
    };
    const int minX = isCompact123 ? 760 : 900;
    for (int y = 636; y <= h - 22; y += 3) {
        for (int x = minX; x <= 1480; x += 4) {
            if (!isRingRed(getPx(rgba, w, x, y))) continue;
            int leftInner = x;
            while (leftInner < x + 10 && leftInner < w - 55 && isRingRed(getPx(rgba, w, leftInner + 1, y))) leftInner++;
            int maxInnerWhite = lumOf(getPx(rgba, w, leftInner + 3, y));
            if (y >= 8) maxInnerWhite = std::max(maxInnerWhite, lumOf(getPx(rgba, w, leftInner + 3, y - 6)));
            if (y + 8 < h) maxInnerWhite = std::max(maxInnerWhite, lumOf(getPx(rgba, w, leftInner + 3, y + 6)));
            if (maxInnerWhite < 190) continue;

            int rightInner = -1;
            for (int dx = 28; dx <= 58; ++dx) {
                if (leftInner + dx < w && isRingRed(getPx(rgba, w, leftInner + dx, y))) {
                    rightInner = leftInner + dx;
                    break;
                }
            }
            if (rightInner < 0) continue;
            int cx = (leftInner + rightInner) / 2;
            int topOuter = -1, botOuter = -1;
            for (int dy = 12; dy <= 34; ++dy) {
                if (y - dy >= 624 && isRingRed(getPx(rgba, w, cx, y - dy))) topOuter = y - dy;
                else if (topOuter > 0) break;
            }
            for (int dy = 12; dy <= 34; ++dy) {
                if (y + dy < h && isRingRed(getPx(rgba, w, cx, y + dy))) botOuter = y + dy;
                else if (botOuter > 0) break;
            }
            if (topOuter < 0 || botOuter < 0) continue;
            int vDiam = botOuter - topOuter + 1;
            int hDiam = (rightInner - leftInner) + 9;
            if (std::abs(vDiam - hDiam) > 9) continue;
            int rad = (vDiam + hDiam) / 4;
            if (rad < 19 || rad > 32) continue;
            int cy = (topOuter + botOuter) / 2;
            for (int dcy : {0, 1, -1}) {
                int lim = readSpeedLimitInsideRing(rgba, w, cx, cy + dcy, rad);
                if (lim > 0) return lim;
            }
        }
    }
    return 0;
}

void detectSpeedLimitAlerts(const uint8_t* rgba, int w, int h, SceneMode mode, int turnCardBottomY,
                            SpeedLimitAlert& outAlert, IntervalSpeedStatus& outInterval, int& outRoadLimit,
                            bool isCompact123 = false, bool isSplitNav = false, int splitMapMaxX = 0,
                            bool navTopButtonsOpen = false) {
    outAlert = {};
    outInterval = {};
    outRoadLimit = 0;
    if (mode != SceneMode::AmapNavigating && mode != SceneMode::AmapCruise) return;

    // 1. Fixed Slot Tile A: Vertical Interval Average-Speed Capsule (`x = 836..974` on 10.25", `704..842` on 12.3")
    if (mode == SceneMode::AmapNavigating && !isSplitNav) {
        detectVerticalIntervalSpeedCapsule(rgba, w, h, navTopButtonsOpen, outInterval, isCompact123);
    }

    // 2. Fixed Slot Tile B: Bottom-Center Static Road Speed-Limit Badge (`y >= 634`)
    if (!isSplitNav) {
        outRoadLimit = readFixedBottomRoadLimitTile(rgba, w, h, mode, isCompact123);
    }

    // 3. Open 3D Map Zone ONLY: Floating Point Cameras & Enforcement Pills
    auto isRingRed = [](Pixel p) {
        return p.r >= 175 && p.g <= 92 && p.b <= 122 &&
               (int)p.r - (int)p.g >= 95 && (int)p.r - (int)p.b >= 68;
    };

    struct RingCand {
        int cx, cy, rad, limitKmh;
        int distMeters;
        bool isInterval;
        bool isRoadBadge;
    };
    std::vector<RingCand> cands;

    const int maxMapY = isSplitNav ? 608 : ((mode == SceneMode::AmapNavigating) ? (AmapFixedLayout::kBottomRoadBarMinY - 4) : (h - 30));
    const int maxMapX = isSplitNav ? std::min(AmapFixedLayout::kRightToolbarMinX - 2, (splitMapMaxX > 800 ? splitMapMaxX - 14 : 1172))
                                   : (AmapFixedLayout::kRightToolbarMinX - 2);
    for (int y = 42; y <= maxMapY; y += 4) {
        int xStart = isSplitNav ? 140 : ((mode == SceneMode::AmapNavigating && y <= turnCardBottomY + 8) ? (isCompact123 ? 690 : 820) : (isCompact123 ? 136 : 180));
        for (int x = xStart; x <= maxMapX; x += 4) {
            if (isInsideFixedAmapUiChrome(x, y, mode, turnCardBottomY, outInterval.active, isCompact123, isSplitNav, splitMapMaxX) &&
                !(!isSplitNav && mode == SceneMode::AmapNavigating && x >= (isCompact123 ? 832 : 964) && y <= AmapFixedLayout::kSpeedBallBoxY1)) continue;
            if (!isRingRed(getPx(rgba, w, x, y))) continue;

            int leftInner = x;
            while (leftInner < x + 10 && leftInner < w - 55 && isRingRed(getPx(rgba, w, leftInner + 1, y))) {
                leftInner++;
            }
            // Note: On 3-digit `(100)` / `(120)` speed rings (`s104112 f4584`), the leftmost black `'1'` stem sits just `3..5px`
            // inside `leftInner` on the middle scan row `y`, so check `y` OR `y ± 7` (above/below the `'1'` serif where pure white
            // ring interior `lum >= 195` is always exposed)!
            int maxInnerWhite = lumOf(getPx(rgba, w, leftInner + 3, y));
            if (y >= 8) maxInnerWhite = std::max(maxInnerWhite, lumOf(getPx(rgba, w, leftInner + 3, y - 7)));
            if (y + 8 < h) maxInnerWhite = std::max(maxInnerWhite, lumOf(getPx(rgba, w, leftInner + 3, y + 7)));
            if (maxInnerWhite < 195) continue;

            int rightInner = -1;
            for (int dx = 34; dx <= 64; ++dx) {
                if (leftInner + dx < w && isRingRed(getPx(rgba, w, leftInner + dx, y))) {
                    rightInner = leftInner + dx;
                    break;
                }
            }
            if (rightInner < 0) continue;

            int cx = (leftInner + rightInner) / 2;

            int topOuter = -1, botOuter = -1;
            for (int dy = 14; dy <= 40; ++dy) {
                if (y - dy >= 0 && isRingRed(getPx(rgba, w, cx, y - dy))) {
                    topOuter = y - dy;
                } else if (topOuter > 0) {
                    break;
                }
            }
            for (int dy = 14; dy <= 40; ++dy) {
                if (y + dy < h && isRingRed(getPx(rgba, w, cx, y + dy))) {
                    botOuter = y + dy;
                } else if (botOuter > 0) {
                    break;
                }
            }
            if (topOuter < 0 || botOuter < 0) continue;

            int vDiam = botOuter - topOuter + 1;
            int hDiam = (rightInner - leftInner) + 9;
            // True circular ring (`|vDiam - hDiam| <= 9`), rad in `21..37` (handles 68..70px large floating camera rings like `300米 (80)`!)
            if (std::abs(vDiam - hDiam) > 9) continue;
            int rad = (vDiam + hDiam) / 4;
            if (rad < 21 || rad > 37) continue;
            int cy = (topOuter + botOuter) / 2;

            // Check 5 upper/side arc directions allowing ±2px radial tolerance BEFORE deduplicating,
            // so a partial non-speed-limit red icon (`(R)` or `车道` sign) or off-center chord never shadows the real `(50)` ring!
            int arcHits = 0;
            static constexpr int kAx[5] = {-100, -71, 0, 71, 100};
            static constexpr int kAy[5] = {0, -71, -100, -71, 0};
            for (int k = 0; k < 5; ++k) {
                bool dirHit = false;
                for (int dr = -4; dr <= 1; ++dr) {
                    int rTest = rad + dr;
                    int ax = cx + (rTest * kAx[k]) / 100;
                    int ay = cy + (rTest * kAy[k]) / 100;
                    if (ax >= 0 && ax < w && ay >= 0 && ay < h && isRingRed(getPx(rgba, w, ax, ay))) {
                        dirHit = true;
                        break;
                    }
                }
                if (dirHit) arcHits++;
            }
            if (arcHits < 4) continue;

            bool dup = false;
            for (const auto& c : cands) {
                if (std::abs(cx - c.cx) <= 28 && std::abs(cy - c.cy) <= 28) { dup = true; break; }
            }
            if (dup) continue;

            int limitKmh = readSpeedLimitInsideRing(rgba, w, cx, cy, rad);
            if (limitKmh <= 0) {
                // Retry `cy ± 1` in case the scan row `y` landed 1px off the true ring center (`s082838 f804, f807, f808`)
                limitKmh = readSpeedLimitInsideRing(rgba, w, cx, cy + 1, rad);
                if (limitKmh > 0) cy += 1;
                else {
                    limitKmh = readSpeedLimitInsideRing(rgba, w, cx, cy - 1, rad);
                    if (limitKmh > 0) cy -= 1;
                }
            }
            if (limitKmh <= 0) continue;

            if (cy >= 575) {
                cands.push_back({cx, cy, rad, limitKmh, -1, false, true});
                continue;
            }

            int blueHeader = 0;
            for (int by = std::max(0, cy - 68); by <= std::max(0, cy - 30); by += 4) {
                for (int bx = std::max(0, cx - 95); bx <= std::min(w - 1, cx + 95); bx += 6) {
                    Pixel bp = getPx(rgba, w, bx, by);
                    if (bp.b >= 190 && bp.r <= 85 && bp.g >= 90) blueHeader++;
                }
            }
            if (blueHeader >= 18) {
                cands.push_back({cx, cy, rad, limitKmh, -1, true, false});
                continue;
            }

            auto findWhitePillSpan = [&](int dir, int baseCx) -> int {
                int dyTop = std::clamp((rad * 56) / 100, 14, 19);
                int dyBot = std::clamp((rad * 54) / 100, 14, 18);
                int span = 0, whiteCenterCols = 0, totalCols = 0;
                for (int step = rad + 4; step <= rad + 158; step += 3) {
                    int pxX = baseCx + dir * step;
                    if (pxX < 120 || pxX >= w - 10) break;
                    Pixel pTop = getPx(rgba, w, pxX, std::max(0, cy - dyTop));
                    Pixel pBot = getPx(rgba, w, pxX, std::min(h - 1, cy + dyBot));
                    Pixel pMid = getPx(rgba, w, pxX, cy);
                    if (pMid.b >= 150 && pMid.r <= 95 && (int)pMid.b - pMid.r >= 65) {
                        if (span == 0) return 0;
                        break;
                    }
                    // Allow Amap's pink-tinted screen-edge overspeed vignette (`s104112 f6055`, where white pill `(251,194,187)` has `lum ~ 205, R - B ~ 64, G >= 175`)!
                    auto isWhiteOrPinkPill = [](Pixel q) {
                        int l = lumOf(q);
                        return (l >= 206 && std::abs((int)q.r - q.b) <= 35) ||
                               (l >= 196 && q.r >= 230 && q.g >= 172 && q.b >= 165 && (int)q.r - q.b <= 80);
                    };
                    if (isWhiteOrPinkPill(pTop) && isWhiteOrPinkPill(pBot)) {
                        span = step;
                        totalCols++;
                        int lMid = lumOf(pMid);
                        if (lMid >= 202 || lMid < 135) whiteCenterCols++;
                    } else if (span > 0) {
                        break;
                    }
                }
                if (totalCols < 10 || whiteCenterCols * 100 / totalCols < 75) return 0;
                return span;
            };

            auto findSiblingRingCenter = [&](int dir) -> int {
                // Verify a genuine adjacent circular ring (`(压线)`, `(大灯)`, `(应急)`, `(ETC)`) whose interior is WHITE (`lum >= 185`),
                // NEVER a solid red `多人被拍` text pill (whose interior at `(sx, cy+3)` is red `R>=165, G<=85`)!
                // Scan inward-to-outward (`165%` up to `215%` of `rad`): adjacent rings sit at center-to-center `2 * rad - 4 .. 2 * rad + 4`
                // (`185%..205%` of `rad` — e.g. `S9#6270` `345米 (压线)(80)` at `1233 -> 1172 = 185%`, NEVER `228%` which overshoots onto `'米'`!).
                int bestSx = cx;
                for (int off = (int)(rad * 165 / 100); off <= (int)(rad * 214 / 100); off += 3) {
                    int sx = cx + dir * off;
                    if (sx - rad < 120 || sx + rad >= w - 10) continue;
                    bool topR = false, botR = false, farR = false;
                    for (int dr = -5; dr <= 5; dr += 2) {
                        if (isRingRed(getPx(rgba, w, sx, std::clamp(cy - rad + dr, 0, h - 1)))) topR = true;
                        if (isRingRed(getPx(rgba, w, sx, std::clamp(cy + rad + dr, 0, h - 1)))) botR = true;
                        if (isRingRed(getPx(rgba, w, sx + dir * (rad + dr), cy))) farR = true;
                    }
                    if (!topR || !botR || !farR) continue;
                    int dCorner = std::max(8, (rad * 45) / 100);
                    int whitePts = 0, redFillPts = 0;
                    for (int dy : {-dCorner, dCorner}) {
                        for (int dx : {-dCorner, dCorner}) {
                            Pixel ip = getPx(rgba, w, sx + dx, std::clamp(cy + dy, 0, h - 1));
                            if ((lumOf(ip) >= 190 && std::min({ip.r, ip.g, ip.b}) >= 160) ||
                                (lumOf(ip) >= 185 && ip.r >= 225 && ip.g >= 155 && ip.b >= 145)) whitePts++;
                            if (ip.r >= 170 && ip.g <= 80 && ip.b <= 80) redFillPts++;
                        }
                    }
                    if (whitePts >= 2 && redFillPts == 0) {
                        bestSx = sx;
                        if (off >= (int)(rad * 186 / 100)) break; // Exact `~1.92 * rad` dual-ring center reached!
                    }
                }
                return bestSx;
            };

            auto findRedPillSpan = [&](int dir, int baseCx) -> int {
                int dyTop = std::clamp((rad * 54) / 100, 14, 18);
                int dyBot = std::clamp((rad * 54) / 100, 14, 18);
                auto isRedPillOrTextPx = [](Pixel p) {
                    // Solid red pill background (`R>=155, R-G>=80`), white glyph stroke (`lum>=185`),
                    // OR pink anti-aliased white-on-red glyph edge (`R>=175 && R>=G+28 && R>=B+25`)!
                    if (lumOf(p) >= 185 && std::min({p.r, p.g, p.b}) >= 140) return true;
                    return p.r >= 155 && (int)p.r - (int)p.g >= 28 && (int)p.r - (int)p.b >= 25;
                };
                int span = 0, redCols = 0;
                for (int step = rad + 4; step <= rad + 185; step += 3) {
                    int pxX = baseCx + dir * step;
                    if (pxX < 120 || pxX >= w - 10) break;
                    Pixel pTop = getPx(rgba, w, pxX, std::max(0, cy - dyTop));
                    Pixel pMid = getPx(rgba, w, pxX, std::min(h - 1, cy + 3));
                    Pixel pBot = getPx(rgba, w, pxX, std::min(h - 1, cy + dyBot));
                    bool hasPureRed = (pTop.r >= 165 && pTop.g <= 82 && (int)pTop.r - (int)pTop.g >= 90) ||
                                      (pMid.r >= 165 && pMid.g <= 82 && (int)pMid.r - (int)pMid.g >= 90) ||
                                      (pBot.r >= 165 && pBot.g <= 82 && (int)pBot.r - (int)pBot.g >= 90);
                    if (isRedPillOrTextPx(pTop) && isRedPillOrTextPx(pBot) && (hasPureRed || redCols >= 2)) {
                        span = step;
                        if (hasPureRed) redCols++;
                    } else if (span > 0) {
                        break;
                    }
                }
                return (redCols >= 10) ? span : 0;
            };

            int leftAnchorCx  = findSiblingRingCenter(-1);
            int rightAnchorCx = findSiblingRingCenter(+1);

            int leftSpan  = findWhitePillSpan(-1, leftAnchorCx);
            int rightSpan = findWhitePillSpan(+1, rightAnchorCx);
            int leftRedSpan  = (leftSpan == 0)  ? findRedPillSpan(-1, leftAnchorCx)  : 0;
            int rightRedSpan = (rightSpan == 0) ? findRedPillSpan(+1, rightAnchorCx) : 0;

            // Evaluate BOTH sides when a white sky/building behind the speed ring could falsely trigger `leftSpan` (`f04775` `11m` vs right `325m`)!
            int bestPillDist = -1;
            if (leftSpan >= rad + 42) {
                int dL = readPillDistanceMeters(rgba, w, leftAnchorCx - leftSpan - 12, leftAnchorCx - rad - 3, cy);
                if (dL > 0) bestPillDist = dL;
            }
            if (rightSpan >= rad + 42) {
                int dR = readPillDistanceMeters(rgba, w, rightAnchorCx + rad + 3, rightAnchorCx + rightSpan + 12, cy);
                // Prefer the side backed by a genuine sibling ring (`rightAnchorCx != cx`), or normal `>= 15m` distance over tiny `11m` pole artifacts!
                if (dR > 0 && (bestPillDist <= 0 || (rightAnchorCx != cx && leftAnchorCx == cx) || (bestPillDist == 11 && dR >= 15))) {
                    bestPillDist = dR;
                }
            }
            if (bestPillDist > 0) {
                // Reject tiny `< 15m` false-positive background sky/pole artifacts (`11m` in `f04775, f05043, f05673` on upper map `cy < 360`)!
                if (!(bestPillDist < 15 && cy < 360)) {
                    cands.push_back({cx, cy, rad, limitKmh, bestPillDist, false, false});
                }
            } else {
                // Note: When bright daytime sky/road behind the ring triggered `leftSpan > 0` / `rightSpan > 0` (`f01826`),
                // `bestPillDist` is `-1` (no black-on-white distance text), so ALWAYS fall through to `findRedPillSpan` (`多人被拍 / 180米`)!
                if (leftRedSpan == 0)  leftRedSpan  = findRedPillSpan(-1, leftAnchorCx);
                if (rightRedSpan == 0) rightRedSpan = findRedPillSpan(+1, rightAnchorCx);
                if (leftRedSpan >= rad + 48) {
                    int dist = readRedPillDistanceMeters(rgba, w, h, leftAnchorCx - leftRedSpan - 10, leftAnchorCx - rad - 2, cy);
                    if (dist > 0) {
                        cands.push_back({cx, cy, rad, limitKmh, dist, false, false});
                    }
                } else if (rightRedSpan >= rad + 48) {
                    int dist = readRedPillDistanceMeters(rgba, w, h, rightAnchorCx + rad + 2, rightAnchorCx + rightRedSpan + 10, cy);
                    if (dist > 0) {
                        cands.push_back({cx, cy, rad, limitKmh, dist, false, false});
                    }
                } else if (mode == SceneMode::AmapNavigating && cx >= 830 && cx <= 985 && cy >= 155 && cy <= 265) {
                    cands.push_back({cx, cy, rad, limitKmh, -1, false, true});
                }
            }
        }
    }

    int bestScore = -999999;
    for (const auto& c : cands) {
        if (c.isRoadBadge) {
            if (outRoadLimit <= 0) outRoadLimit = c.limitKmh;
            continue;
        }
        int score = c.cy * 10 + (c.distMeters > 0 ? (3000 - c.distMeters) : 500) + (c.isInterval ? 800 : 0);
        if (score > bestScore) {
            bestScore = score;
            outAlert.active = true;
            outAlert.limitKmh = c.limitKmh;
            outAlert.distanceMeters = c.distMeters;
            outAlert.isIntervalZone = c.isInterval;
            outAlert.cx = c.cx;
            outAlert.cy = c.cy;
        }
    }

    if (outInterval.active && outInterval.limitKmh <= 0) {
        outInterval.limitKmh = outRoadLimit;
    }
}

void extractTurnCardLaneBar(const uint8_t* rgba, int w, int h, SceneMode mode, MapTheme theme,
                            int navLaneTopY, int navCardBottomY, LaneBarResult& outLaneBar,
                            int cardLeftX = 160, int cardRightX = 804, bool darkInk = false) {
    outLaneBar = {};
    const bool isCanonical1025Dark = (!darkInk && cardLeftX >= 152 && cardLeftX <= 190 && cardRightX >= 760 && cardRightX <= 812);
    if (mode != SceneMode::AmapNavigating || navLaneTopY <= 0 ||
        navCardBottomY <= navLaneTopY + (isCanonical1025Dark ? 40 : 34)) return;

    int y0 = navLaneTopY + (isCanonical1025Dark ? 10 : 6);
    int y1 = std::min(h - 2, std::min(navLaneTopY + 70, navCardBottomY - (isCanonical1025Dark ? 8 : 6)));
    if (y1 <= y0 + (isCanonical1025Dark ? 36 : 24)) return;

    int bgLum = 0;
    int x0 = 225, x1 = 745;
    std::vector<int> localColBg;
    auto refBgAt = [&](int x) -> int {
        if (!localColBg.empty() && x >= 0 && x < w) return localColBg[(size_t)x];
        return bgLum;
    };
    if (isCanonical1025Dark) {
        // Exact 10.25" path: zero change to 36,018-frame lane extraction!
        Pixel bgL = getPx(rgba, w, 200, y0 + 18);
        Pixel bgL2 = getPx(rgba, w, 200, std::min(h - 2, y0 + 42));
        Pixel bgR = getPx(rgba, w, 760, y0 + 18);
        Pixel bgR2 = getPx(rgba, w, 760, std::min(h - 2, y0 + 42));
        if (!isDarkNavyCard(bgL) || !isDarkNavyCard(bgR) || !isDarkNavyCard(bgL2) || !isDarkNavyCard(bgR2)) return;

        Pixel topCardRef = getPx(rgba, w, 200, std::max(28, navLaneTopY - 48));
        int topCardLum = lumOf(topCardRef);
        bgLum = std::min({lumOf(bgL), lumOf(bgL2), lumOf(bgR), lumOf(bgR2)});
        if (bgLum > topCardLum + ((bgLum <= 12) ? 8 : 2)) return;

        int uniformCols = 0;
        for (int sx = 215; sx <= 755; sx += 12) {
            Pixel q1 = getPx(rgba, w, sx, std::min(h - 2, y0 + 18));
            Pixel q2 = getPx(rgba, w, sx, std::min(h - 2, y0 + 42));
            bool ok1 = isDarkNavyCard(q1) && std::abs(lumOf(q1) - bgLum) <= 9 &&
                       std::abs((int)q1.r - (int)bgL.r) <= 8 && std::abs((int)q1.b - (int)bgL.b) <= 9;
            bool ok2 = isDarkNavyCard(q2) && std::abs(lumOf(q2) - bgLum) <= 9 &&
                       std::abs((int)q2.r - (int)bgL.r) <= 8 && std::abs((int)q2.b - (int)bgL.b) <= 9;
            if (ok1 || ok2) uniformCols++;
        }
        if (uniformCols < 26) return;
    } else {
        const bool isSplitCard = (cardLeftX >= 1000);
        int leftMarginX = std::clamp(cardLeftX + 18, 0, w - 1);
        int rightMarginX = std::clamp(cardRightX - 18, leftMarginX + 40, w - 1);
        x0 = std::clamp(cardLeftX + 44, 0, w - 2);
        x1 = std::clamp(cardRightX - 44, x0 + 40, w - 1);

        Pixel bgL = getPx(rgba, w, leftMarginX, std::min(h - 2, y0 + 14));
        Pixel bgL2 = getPx(rgba, w, leftMarginX, std::min(h - 2, y1 - 8));
        Pixel bgR = getPx(rgba, w, rightMarginX, std::min(h - 2, y0 + 14));
        Pixel bgR2 = getPx(rgba, w, rightMarginX, std::min(h - 2, y1 - 8));
        auto isValidBg = [&](Pixel p) -> bool {
            if (isSplitCard) {
                return darkInk ? isSplitLightCardBg(p) : isSplitDarkCardBg(p);
            }
            return darkInk ? isLightTurnCard(p) : isSplitDarkCardBg(p);
        };
        if (!isValidBg(bgL) || !isValidBg(bgR) || !isValidBg(bgL2) || !isValidBg(bgR2)) return;

        Pixel topCardRef = getPx(rgba, w, leftMarginX, std::max(28, navLaneTopY - 48));
        int topCardLum = lumOf(topCardRef);
        bgLum = darkInk
            ? std::max({lumOf(bgL), lumOf(bgL2), lumOf(bgR), lumOf(bgR2)})
            : std::min({lumOf(bgL), lumOf(bgL2), lumOf(bgR), lumOf(bgR2)});
        // Note: On Fullscreen 12.3" dark cards (`!isSplitCard`), the lane tray is darker than or equal to the header (`<= topCardLum + 18`),
        // whereas on Night CarPlay Split-Screen (`isSplitCard`, e.g. `session_20261224_094142`), CarPlay renders a lighter frosted-glass
        // sub-card (`tray lum ~ 71..89` vs `header lum ~ 56..58`) AND blurs the wallpaper horizontally across `x0..x1`!
        if (!darkInk && !isSplitCard && bgLum > topCardLum + ((bgLum <= 12) ? 14 : 18)) return;
        if (!darkInk && isSplitCard && bgLum > topCardLum + 42) return;

        if (isSplitCard && !darkInk) {
            localColBg.resize((size_t)w, bgLum);
            int topRefY = std::clamp(navLaneTopY + 6, 0, h - 2);
            int botRefY = std::clamp(navCardBottomY - 6, topRefY, h - 2);
            for (int sx = std::max(0, cardLeftX); sx <= std::min(w - 1, cardRightX); ++sx) {
                int lt = lumOf(getPx(rgba, w, sx, topRefY));
                int lb = lumOf(getPx(rgba, w, sx, botRefY));
                localColBg[(size_t)sx] = std::min(lt, lb);
            }
        }

        int uniformCols = 0, totalCols = 0;
        for (int sx = x0 - 10; sx <= x1 + 10; sx += 12) {
            totalCols++;
            Pixel q1 = getPx(rgba, w, sx, std::min(h - 2, y0 + 14));
            Pixel q2 = getPx(rgba, w, sx, std::min(h - 2, y1 - 8));
            int cBg = refBgAt(sx);
            bool ok1 = isValidBg(q1) && std::abs(lumOf(q1) - cBg) <= 18;
            bool ok2 = isValidBg(q2) && std::abs(lumOf(q2) - cBg) <= 18;
            if (ok1 || ok2) uniformCols++;
        }
        if (totalCols == 0 || uniformCols * 100 < totalCols * 52) return;
    }

    int spanW = x1 - x0 + 1;
    std::vector<int> colMaxDelta(spanW, 0);
    std::vector<int> colCountFg(spanW, 0);

    const int fgThresh = darkInk ? 32 : ((theme == MapTheme::Day) ? 20 : 18);
    for (int x = x0; x <= x1; ++x) {
        int maxD = 0, fg = 0;
        int cBg = refBgAt(x);
        for (int y = y0; y <= y1; ++y) {
            int lum = lumOf(getPx(rgba, w, x, y));
            int d = darkInk ? (cBg - lum) : (lum - cBg);
            if (d > maxD) maxD = d;
            if (d >= fgThresh) fg++;
        }
        colMaxDelta[x - x0] = maxD;
        colCountFg[x - x0] = fg;
    }

    struct Glyph { int x0, x1, maxDelta; };
    std::vector<Glyph> glyphs;
    int st = -1, curMax = 0;
    for (int i = 0; i <= spanW; ++i) {
        bool on = (i < spanW && colCountFg[i] >= 5);
        if (on) {
            if (st < 0) { st = i; curMax = 0; }
            if (colMaxDelta[i] > curMax) curMax = colMaxDelta[i];
        } else if (st >= 0) {
            int gw = i - st;
            int gx0 = x0 + st, gx1 = x0 + i - 1;
            // Filter out Amap's `|未划线|` unmarked-shoulder label (`s104112 f1556`):
            // `未划线` is a narrow (`gw <= 18`), dim (`curMax < 105`) vertical text stack flanked ~10..13px on BOTH left and right
            // by thin 2..4px dashed vertical border lines (`colCountFg >= 5`), whereas real lane arrows have NO flanking dashed bars!
            bool isUnmarkedShoulderText = false;
            if (gw <= 19 && curMax < 105) {
                bool leftDash = false, rightDash = false;
                for (int dx = 8; dx <= 16; ++dx) {
                    if (st - dx >= 0 && colCountFg[st - dx] >= 5 && (st - dx - 3 < 0 || colCountFg[st - dx - 3] < 3)) leftDash = true;
                    if (i - 1 + dx < spanW && colCountFg[i - 1 + dx] >= 5 && (i - 1 + dx + 3 >= spanW || colCountFg[i - 1 + dx + 3] < 3)) rightDash = true;
                }
                if (leftDash && rightDash) isUnmarkedShoulderText = true;
            }
            // Split merged adjacent lane arrows (`gw >= 60 && gw <= 110`, e.g. 7-lane Highway tray `S9#4060` where adjacent `↑↱` touch by 1px)
            if (!isUnmarkedShoulderText && gw >= 60 && gw <= 112) {
                int midI = st + gw / 2;
                int bestSi = midI, minFg = 999;
                for (int si = std::max(st + 16, midI - 12); si <= std::min(i - 17, midI + 12); ++si) {
                    if (colCountFg[si] < minFg) { minFg = colCountFg[si]; bestSi = si; }
                }
                if (minFg <= 3) {
                    int m1 = 0, m2 = 0;
                    for (int k = st; k < bestSi; ++k) m1 = std::max(m1, colMaxDelta[k]);
                    for (int k = bestSi + 1; k < i; ++k) m2 = std::max(m2, colMaxDelta[k]);
                    glyphs.push_back({gx0, x0 + bestSi - 1, m1});
                    glyphs.push_back({x0 + bestSi + 1, gx1, m2});
                    st = -1;
                    continue;
                }
            }
            if (!isUnmarkedShoulderText && gw >= 12 && gw <= 64) {
                glyphs.push_back({gx0, gx1, curMax});
            }
            st = -1;
        }
    }

    if (glyphs.size() < 2 || glyphs.size() > 10) return;

    outLaneBar.active = true;
    for (const auto& gl : glyphs) {
        LaneItem item;
        item.active = (gl.maxDelta >= (darkInk ? 92 : 110));

        int gw = gl.x1 - gl.x0 + 1;
        int stemX = (gl.x0 + gl.x1) / 2;
        int bestLowCnt = -1;
        int lowStartY = std::min(y1 - 4, y0 + std::max(14, (y1 - y0) * 42 / 100));
        int topEndY   = std::min(y1 - 2, y0 + std::max(18, (y1 - y0) * 58 / 100));
        for (int x = gl.x0; x <= gl.x1; ++x) {
            int lc = 0;
            int cBg = refBgAt(x);
            for (int y = lowStartY; y <= y1 - 4; ++y) {
                int lum = lumOf(getPx(rgba, w, x, y));
                int d = darkInk ? (cBg - lum) : (lum - cBg);
                if (d >= 24) lc++;
            }
            if (lc > bestLowCnt) { bestLowCnt = lc; stemX = x; }
        }
        int leftFlank = 0, rightFlank = 0;
        for (int y = y0 + 2; y <= topEndY; ++y) {
            for (int x = gl.x0; x <= gl.x1; ++x) {
                int lum = lumOf(getPx(rgba, w, x, y));
                int cBg = refBgAt(x);
                int d = darkInk ? (cBg - lum) : (lum - cBg);
                if (d >= 24) {
                    if (x < stemX - 4) leftFlank++;
                    else if (x > stemX + 4) rightFlank++;
                }
            }
        }
        if (gw >= 18 && leftFlank > rightFlank + 12) item.primary = ArrowDir::Left;
        else if (gw >= 18 && rightFlank > leftFlank + 12) item.primary = ArrowDir::Right;
        else item.primary = ArrowDir::Straight;

        outLaneBar.lanes.push_back(item);
    }

    int cropX0 = std::max(isCanonical1025Dark ? 180 : (cardLeftX + 12), glyphs.front().x0 - 10);
    int cropX1 = std::min(isCanonical1025Dark ? 785 : (cardRightX - 12), glyphs.back().x1 + 10);
    int cw = cropX1 - cropX0 + 1;
    int ch = y1 - y0 + 1;
    if (cw <= 0 || ch <= 0) {
        outLaneBar = {};
        return;
    }
    outLaneBar.cropW = cw;
    outLaneBar.cropH = ch;
    outLaneBar.hudRgba.resize((size_t)cw * ch * 4, 0);

    for (int y = 0; y < ch; ++y) {
        for (int x = 0; x < cw; ++x) {
            Pixel p = getPx(rgba, w, cropX0 + x, y0 + y);
            int lum = lumOf(p);
            int cBg = refBgAt(cropX0 + x);
            int d = darkInk ? (cBg - lum) : (lum - cBg);
            uint8_t* dst = &outLaneBar.hudRgba[((size_t)y * cw + x) * 4];
            if (d <= (darkInk ? 26 : 18)) {
                dst[0] = 0; dst[1] = 0; dst[2] = 0; dst[3] = 0;
            } else if (d >= (darkInk ? 90 : 102)) {
                uint8_t v = (uint8_t)std::min(255, 185 + d / 2);
                dst[0] = v; dst[1] = v; dst[2] = v; dst[3] = 255;
            } else {
                uint8_t v = (uint8_t)std::clamp(d * 2 + 28, 72, 138);
                dst[0] = v; dst[1] = v; dst[2] = (uint8_t)std::min(255, v + 10); dst[3] = 220;
            }
        }
    }
}

void extractJunctionDetailCard(const uint8_t* rgba, int w, int h, SceneMode mode, bool navTopButtonsOpen, JunctionDetailResult& outJunc,
                               bool isCompact123 = false, int cardLeftX = 160, int cardRightX = 804, int cardTopY = 0) {
    outJunc = {};
    if (mode != SceneMode::AmapNavigating || w < 1920 || h < 720) return;

    int ySeam = isCompact123
        ? (((cardTopY > 0) ? cardTopY : (navTopButtonsOpen ? 120 : 14)) + 142)
        : (186 + (navTopButtonsOpen ? 124 : 0));
    if (ySeam + 190 >= h) return;

    const int leftEdgeRef  = isCompact123 ? std::clamp(cardLeftX, 124, 150) : 160;
    const int rightEdgeRef = isCompact123 ? std::clamp(cardRightX, 640, 715) : 800;
    int seamContrast = 0, nonNavyBelow = 0, seamTot = 0;
    for (int x = leftEdgeRef + 46; x <= rightEdgeRef - 46; x += 36) {
        seamTot++;
        Pixel pAbove = getPx(rgba, w, x, ySeam - 12);
        Pixel pBelow = getPx(rgba, w, x, ySeam + 16);
        bool topOk = isDarkNavyCard(pAbove) || lumOf(pAbove) >= 120;
        bool botNavy = isDarkNavyCard(pBelow) && pBelow.r <= 44 && pBelow.b <= 82;
        int diff = std::abs((int)pAbove.r - pBelow.r) + std::abs((int)pAbove.g - pBelow.g) + std::abs((int)pAbove.b - pBelow.b);
        if (topOk && diff >= 42) seamContrast++;
        if (!botNavy) nonNavyBelow++;
    }
    int minSeamVotes = isCompact123 ? std::max(6, seamTot * 55 / 100) : 9;
    if (seamContrast < minSeamVotes || nonNavyBelow < minSeamVotes + 1) return;

    if (!navTopButtonsOpen) {
        int etaWhite = 0;
        int etaX0 = isCompact123 ? 150 : 185;
        int etaX1 = isCompact123 ? 340 : 390;
        for (int y = 590; y <= 665; y += 6) {
            for (int x = etaX0; x <= etaX1; x += 12) {
                Pixel q = getPx(rgba, w, x, y);
                if (lumOf(q) >= 200 && std::min({q.r, q.g, q.b}) >= 185) etaWhite++;
            }
        }
        if (etaWhite >= 10) return;
    }

    int cardEdgeVotes = 0;
    int lastCardY = ySeam + 40;
    for (int y = ySeam + 30; y <= std::min(h - 16, 650); y += 16) {
        int dLeft = 0, dRight = 0;
        for (int sx = leftEdgeRef - 8; sx <= leftEdgeRef + 5; ++sx) {
            Pixel a = getPx(rgba, w, sx, y), b = getPx(rgba, w, sx + 5, y);
            dLeft = std::max(dLeft, std::abs((int)a.r - b.r) + std::abs((int)a.g - b.g) + std::abs((int)a.b - b.b));
        }
        for (int sx = rightEdgeRef - 6; sx <= rightEdgeRef + 7; ++sx) {
            Pixel a = getPx(rgba, w, sx, y), b = getPx(rgba, w, sx + 5, y);
            dRight = std::max(dRight, std::abs((int)a.r - b.r) + std::abs((int)a.g - b.g) + std::abs((int)a.b - b.b));
        }
        if (dLeft >= 24 || dRight >= 24) {
            if (dLeft >= 24 && dRight >= 20) cardEdgeVotes++;
            lastCardY = y;
        }
    }
    int minJuncH = isCompact123 ? 175 : 210;
    if (cardEdgeVotes < (isCompact123 ? 5 : 6) || lastCardY - ySeam < minJuncH) return;

    for (int y = std::max(ySeam + minJuncH + 10, lastCardY - 40); y <= std::min(h - 6, lastCardY + 24); y += 4) {
        int stepSum = 0;
        for (int k = 1; k <= 5; ++k) {
            int x = leftEdgeRef + ((rightEdgeRef - leftEdgeRef) * k) / 6;
            Pixel a = getPx(rgba, w, x, y), b = getPx(rgba, w, x, y + 4);
            stepSum += std::abs((int)a.r - b.r) + std::abs((int)a.g - b.g) + std::abs((int)a.b - b.b);
        }
        if (stepSum >= 140) {
            lastCardY = y;
            break;
        }
    }

    int srcX0 = isCompact123 ? (leftEdgeRef + 6) : 166;
    int srcX1 = isCompact123 ? (rightEdgeRef - 6) : 794;
    int srcY0 = ySeam + 4;
    int srcY1 = std::clamp(lastCardY - 4, srcY0 + (isCompact123 ? 150 : 180), h - 8);
    int srcW = srcX1 - srcX0 + 1;
    int srcH = srcY1 - srcY0 + 1;

    // Verify presence of a vivid route guidance arrow (golden yellow `R>=180, G>=140, B<=75`, bright cyan-blue `B>=200`,
    // OR thick pure-white 3D maneuver arrow with blue/dark outline inside a road scene)
    // so frosted grey/blue CarPlay popups NEVER false-trigger as a junction map!
    int routeArrowPx = 0, roadBedPx = 0;
    for (int y = srcY0 + 16; y <= srcY1 - 16; y += 6) {
        for (int x = srcX0 + 24; x <= srcX1 - 24; x += 6) {
            Pixel p = getPx(rgba, w, x, y);
            int lum = lumOf(p);
            bool yellowArrow = (p.r >= 180 && p.g >= 140 && p.b <= 75 && (int)p.r + p.g >= (int)p.b * 5);
            bool cyanArrow   = (p.b >= 195 && p.g >= 120 && p.r <= 105 && (int)p.b - p.r >= 95);
            bool greenArrow  = (p.g >= 185 && p.r <= 80 && (int)p.g - p.r >= 110 && p.b >= 95);
            if (yellowArrow || cyanArrow || greenArrow) routeArrowPx++;
            if (lum >= 26 && lum <= 98 && (std::max({p.r, p.g, p.b}) - std::min({p.r, p.g, p.b})) <= 36) roadBedPx++;
        }
    }
    if (routeArrowPx < 14 || roadBedPx < 40) return;

    // Pre-convert into a clean, high-contrast HUD-native schematic (`212 x H`, ~3x area-averaged downsample):
    //   - Sage green turf / bright daytime sky (`y < srcY0 + srcH/2 && lum >= 165`) -> optically subtle dark HUD fill (zero windshield glare!)
    //   - Dark road asphalt & white lane curbs -> crisp dark HUD road bed + bright white lane markings!
    //   - Golden / cyan / emerald route arrow -> vivid luminous HUD amber-gold / cyan!
    int dstW = 212;
    int dstH = std::clamp((srcH * dstW) / std::max(1, srcW), 96, 138);
    outJunc.active = true;
    outJunc.cropW = dstW;
    outJunc.cropH = dstH;
    outJunc.hudRgba.resize((size_t)dstW * dstH * 4, 0);

    // Detect whether this is a 3D realistic card with a bright sky band along the top (`y = srcY0..srcY0+20`),
    // vs a 2D vector green-turf card (`95米 进入 支路`, where upper white pixels are horizontal road curbs & crosswalks, NOT sky!):
    int topSkyCols = 0, topTotCols = 0;
    for (int sx = srcX0 + 16; sx <= srcX1 - 16; sx += 12) {
        topTotCols++;
        Pixel tp = getPx(rgba, w, sx, srcY0 + 10);
        bool gTrf = (tp.g >= 108 && (int)tp.g - tp.r >= 28 && (int)tp.g - tp.b >= 10);
        if (!gTrf && lumOf(tp) >= 155 && (int)tp.b >= (int)tp.r - 12) topSkyCols++;
    }
    bool has3DSkyBand = (topTotCols > 0 && topSkyCols * 100 / topTotCols >= 45);

    for (int dy = 0; dy < dstH; ++dy) {
        int sy0 = srcY0 + (dy * srcH) / dstH;
        int sy1 = std::min(srcY1, sy0 + 2);
        for (int dx = 0; dx < dstW; ++dx) {
            int sx0 = srcX0 + (dx * srcW) / dstW;
            int sx1 = std::min(srcX1, sx0 + 2);
            // Sample 2x2 neighborhood and prioritize sharp arrow/lane features over background turf/sky
            Pixel bestP = getPx(rgba, w, (sx0 + sx1) / 2, (sy0 + sy1) / 2);
            int bestFeat = 0;
            for (int sy : {sy0, sy1}) {
                for (int sx : {sx0, sx1}) {
                    Pixel q = getPx(rgba, w, sx, sy);
                    int ql = lumOf(q);
                    bool yArr = (q.r >= 175 && q.g >= 130 && q.b <= 90 && (int)q.r - q.b >= 95);
                    bool cArr = (q.b >= 195 && q.g >= 120 && q.r <= 110 && (int)q.b - q.r >= 90) ||
                                (q.g >= 185 && q.r <= 80 && (int)q.g - q.r >= 110 && q.b >= 95);
                    bool gTrf = (q.g >= 108 && (int)q.g - q.r >= 28 && (int)q.g - q.b >= 10);
                    bool uSky = (has3DSkyBand && dy < dstH * 40 / 100 && ql >= 165 && (int)q.b >= (int)q.r - 10);
                    bool wLin = (!gTrf && !uSky && ql >= 152 && (std::max({q.r, q.g, q.b}) - std::min({q.r, q.g, q.b})) <= 42);
                    int feat = yArr ? 4 : (cArr ? 3 : (wLin ? 2 : (!gTrf && !uSky && ql <= 104 ? 1 : 0)));
                    if (feat > bestFeat) { bestFeat = feat; bestP = q; }
                }
            }
            Pixel p = bestP;
            uint8_t* dst = &outJunc.hudRgba[((size_t)dy * dstW + dx) * 4];
            int lum = lumOf(p);
            bool isYellowArrow = (p.r >= 175 && p.g >= 130 && p.b <= 90 && (int)p.r - p.b >= 95);
            bool isCyanArrow   = (p.b >= 195 && p.g >= 120 && p.r <= 110 && (int)p.b - p.r >= 90) ||
                                 (p.g >= 185 && p.r <= 80 && (int)p.g - p.r >= 110 && p.b >= 95);
            bool isGreenTurf   = (p.g >= 108 && (int)p.g - p.r >= 28 && (int)p.g - p.b >= 10);
            bool isUpperSky    = (has3DSkyBand && dy < dstH * 40 / 100 && lum >= 155 && (int)p.b >= (int)p.r - 12);
            bool isWhiteLine   = (!isGreenTurf && !isUpperSky && lum >= 152 &&
                                  (std::max({p.r, p.g, p.b}) - std::min({p.r, p.g, p.b})) <= 42);
            bool isRoadAsphalt = (!isGreenTurf && !isUpperSky && lum <= 108 &&
                                  (std::max({p.r, p.g, p.b}) - std::min({p.r, p.g, p.b})) <= 38);

            if (isYellowArrow) {
                dst[0] = 255; dst[1] = 214; dst[2] = 28; dst[3] = 255;
            } else if (isCyanArrow) {
                dst[0] = 52; dst[1] = 218; dst[2] = 255; dst[3] = 255;
            } else if (isWhiteLine) {
                uint8_t v = (uint8_t)std::clamp(lum + 38, 200, 255);
                dst[0] = v; dst[1] = v; dst[2] = v; dst[3] = 248;
            } else if (isRoadAsphalt) {
                dst[0] = 38; dst[1] = 48; dst[2] = 64; dst[3] = 236;
            } else if (isGreenTurf || isUpperSky) {
                // Matte bright green turf & daytime sky into dark HUD background (zero windshield glare!)
                dst[0] = 12; dst[1] = 18; dst[2] = 26; dst[3] = 150;
            } else {
                dst[0] = (uint8_t)std::min(75, p.r / 3);
                dst[1] = (uint8_t)std::min(82, p.g / 3);
                dst[2] = (uint8_t)std::min(95, p.b / 3);
                dst[3] = 175;
            }
        }
    }
}

// Ultra-fast (< 3 us) check of whether Amap's fixed `(894..904, 88..96)` speedometer ball has turned crimson-red on overspeed!
// Runs on EVERY `AmapNavigating` frame even when `skipVisualSpeed == true` (live BMW SOME/IP speed connected):
//   - Daytime CarPlay overspeed ball (`s20261221 f1650, f6035, f7004` centered at `(894, 88)`, `r=60`):
//     pure white interior + vivid red speed digits inside `(x=858..934, y=54..122)` (`redGlyphPx >= 26, blueGlyphPx <= 4`)
//     + vivid red progress arc (`dayRedArc >= 3` at `r = 55..61` around `(894, 88)`)!
//   - Nighttime overspeed ball (`f1119, f2664, f2756`): inner fill is dark crimson/maroon (`R = 45..125, G <= 35, B <= 35, R - B >= 22`)
//     surrounded by a vivid red progress arc at `r = 56..63` (`R >= 175, G <= 68, B <= 68`), with `innerEmerald < 2`!
bool detectAmapSpeedometerBallOverspeed(const uint8_t* rgba, int w, int h, SceneMode mode, bool isCompact123 = false, int overrideCx = 0) {
    if (mode != SceneMode::AmapNavigating || h < 170 || w < 400) return false;
    const int cx = (overrideCx > 0) ? overrideCx : (isCompact123 ? 768 : 898);
    const int cy = 92;
    int innerRed = 0, innerWhite = 0, innerEmerald = 0;
    for (int dy : {-22, 0, 22}) {
        for (int dx : {-38, 38}) {
            Pixel p = getPx(rgba, w, cx + dx, cy + dy);
            if ((p.r >= 38 && p.g <= 46 && p.b <= 48 && (int)p.r - (int)p.g >= 18 && (int)p.r - (int)p.b >= 12) ||
                (p.r >= 175 && p.g <= 90 && p.b <= 90 && (int)p.r - (int)p.g >= 90)) {
                innerRed++;
            }
            if ((p.r >= 215 && p.g >= 210 && p.b >= 205 && std::abs((int)p.r - (int)p.b) <= 32) ||
                (p.r >= 225 && p.g >= 160 && p.b >= 150 && (int)p.r - (int)p.b <= 95)) {
                innerWhite++;
            }
            if (p.g >= 115 && (int)p.g - (int)p.r >= 32) innerEmerald++;
        }
    }
    if (innerEmerald >= 2) return false;

    static constexpr int kCos[8] = {100, 71, 0, -71, -100, -71, 0, 71};
    static constexpr int kSin[8] = {0, 71, 100, 71, 0, -71, -100, -71};

    if (innerWhite >= 3) {
        int redGlyphPx = 0, blueGlyphPx = 0;
        for (int y = 56; y <= 122; y += 3) {
            for (int x = cx - 38; x <= cx + 34; x += 3) {
                Pixel p = getPx(rgba, w, x, y);
                if (p.r >= 185 && p.g <= 92 && p.b <= 92 && (int)p.r - (int)p.g >= 98 && (int)p.r - (int)p.b >= 95) redGlyphPx++;
                if (p.b >= 180 && p.r <= 105 && (int)p.b - (int)p.r >= 85) blueGlyphPx++;
            }
        }
        if (redGlyphPx >= 24 && blueGlyphPx <= 4) {
            int dayRedArc = 0;
            const int dcx = cx - 4, dcy = 88;
            for (int k = 0; k < 8; ++k) {
                for (int r : {55, 58, 61}) {
                    Pixel p = getPx(rgba, w, dcx + (r * kCos[k]) / 100, dcy + (r * kSin[k]) / 100);
                    if (p.r >= 180 && p.g <= 90 && p.b <= 90 && (int)p.r - (int)p.g >= 95) {
                        dayRedArc++;
                        break;
                    }
                }
            }
            if (dayRedArc >= 3 || redGlyphPx >= 36) return true;
        }
    }

    int outerRedArc = 0;
    const int ncx = cx + 6, ncy = 96;
    for (int k = 0; k < 8; ++k) {
        for (int r : {56, 59, 62}) {
            Pixel p = getPx(rgba, w, ncx + (r * kCos[k]) / 100, ncy + (r * kSin[k]) / 100);
            if ((p.r >= 175 && p.g <= 68 && p.b <= 68 && (int)p.r - (int)p.g >= 110) ||
                (p.r >= 205 && p.g <= 102 && p.b <= 96 && (int)p.r - (int)p.g >= 115 && (int)p.r - (int)p.b >= 115)) {
                outerRedArc++;
                break;
            }
        }
    }
    return (innerRed >= 4 && outerRedArc >= 3) || (innerRed >= 5 && outerRedArc >= 2) || (innerRed >= 3 && outerRedArc >= 6);
}

int readAmapNavSpeedometerBall(const uint8_t* rgba, int w, int h, SceneMode mode, bool /*navTopButtonsOpen*/, bool isCompact123 = false, int overrideCx = 0) {
    if (mode != SceneMode::AmapNavigating) return -1;
    const int xShift = (overrideCx > 0) ? (overrideCx - 904) : (isCompact123 ? -132 : 0);
    int cx = 904 + xShift;
    int cy = 96;
    if (cy + 52 >= h || cx + 56 >= w || cx - 64 < 0) return -1;

    static constexpr int kBgOffsets[8][2] = {
        {-38, -44}, {+30, -44},
        {-38, +18}, {+30, +18},
        {-32, +38}, {+22, +38},
        {-44,   0}, {+34,   0},
    };
    int whiteBg = 0, coloredBg = 0, pastelGreenBg = 0;
    for (const auto& off : kBgOffsets) {
        Pixel p = getPx(rgba, w, cx + off[0], cy + off[1]);
        int lum = lumOf(p);
        if ((lum >= 205 && std::abs((int)p.r - p.b) <= 34) ||
            (lum >= 175 && p.r >= 225 && p.g >= 140 && p.b >= 130 && (int)p.r - (int)p.b <= 125)) {
            whiteBg++;
        } else if (p.g >= 165 && p.r >= 90 && p.r <= 145 && p.b >= 135 && (int)p.g >= (int)p.r + 45) {
            pastelGreenBg++;
        } else if ((p.b >= 180 && p.r <= 95 && (int)p.b - p.r >= 95) ||
                   (p.g >= 140 && p.r <= 85 && (int)p.g - p.r >= 75) ||
                   (p.r >= 185 && p.g <= 90 && (int)p.r - p.g >= 95) ||
                   (p.r >= 38 && p.g <= 46 && p.b <= 48 && (int)p.r - p.g >= 14 && (int)p.r - p.b >= 10) ||
                   (p.g >= 115 && p.r <= 65 && (int)p.g - p.r >= 68 && (int)p.g - p.b >= 25) ||
                   (p.r >= 8 && p.r <= 85 && p.g <= 145 && p.b <= 105 && (lum <= 78 || (int)p.g - (int)p.r >= 38)) ||
                   (p.r <= 52 && p.g >= 8 && p.g <= 68 && p.b >= 22 && p.b <= 95 && (int)p.b >= (int)p.r + 9)) {
            coloredBg++;
        }
    }
    if (whiteBg < 4 && coloredBg < 4 && pastelGreenBg < 4) return -1;
    bool blueInkOnPastelGreen = (pastelGreenBg >= 4 && pastelGreenBg >= coloredBg);
    bool whiteInkOnColored = (!blueInkOnPastelGreen && coloredBg > whiteBg);

    int ballCx = 904 + xShift, ballCy = 96;
    if (!whiteInkOnColored && !blueInkOnPastelGreen) {
        Pixel left843 = getPx(rgba, w, 843 + xShift, 88);
        Pixel right964 = getPx(rgba, w, 964 + xShift, 96);
        bool leftIsBall = (lumOf(left843) >= 220 && std::abs((int)left843.r - left843.b) <= 34) ||
                          (lumOf(left843) >= 175 && left843.r >= 225 && left843.g >= 140 && left843.b >= 130 && (int)left843.r - left843.b <= 125);
        bool rightIsBall = (lumOf(right964) >= 222 && std::abs((int)right964.r - right964.b) <= 34) ||
                           (lumOf(right964) >= 175 && right964.r >= 225 && right964.g >= 140 && right964.b >= 130 && (int)right964.r - right964.b <= 125);
        if (leftIsBall && !rightIsBall) {
            ballCx = 894 + xShift;
            ballCy = 88;
        }
    }

    auto isSpeedFg = [&](int x, int y) -> bool {
        // Strict radial interior mask (`r <= 44`) around `(ballCx, ballCy)` so outer white/blue/red progress arcs (`r = 49..58`)
        // at `x = 852..864` NEVER leak into digit columns (`S3#356`, `S6#219`, `S2#230`) while 3-digit `109` (`x=862..926` around `894`) fits 100%!
        int dx = x - ballCx, dy = y - ballCy;
        if (dx * dx + dy * dy > 44 * 44) return false;
        Pixel p = getPx(rgba, w, x, y);
        if (blueInkOnPastelGreen) return (p.b >= 195 && (int)p.b - (int)p.g >= 24 && (int)p.b - (int)p.r >= 65);
        if (whiteInkOnColored) {
            // Includes pink-tinted white strokes (`(252,192,186)` `lum ~ 208` in `S9#5826` red overspeed vignette!)
            return lumOf(p) >= 188 && std::min({p.r, p.g, p.b}) >= 145;
        }
        return (p.b >= 175 && p.r <= 115 && (int)p.b - p.r >= 80) ||
               (p.r >= 175 && p.g <= 95 && (int)p.r - p.g >= 85);
    };

    int sx0 = ballCx - 42, sx1 = ballCx + 42, sy0 = ballCy - 38, sy1 = ballCy + 18;
    int bw = sx1 - sx0 + 1;
    std::vector<int> col(bw, 0);
    for (int x = sx0; x <= sx1; ++x) {
        int c = 0;
        for (int y = sy0; y <= sy1; ++y) if (isSpeedFg(x, y)) c++;
        col[x - sx0] = c;
    }

    struct Span { int x0, x1, y0, y1; };
    std::vector<Span> spans;
    int st = -1;
    for (int i = 0; i <= bw; ++i) {
        bool on = (i < bw && col[i] >= 3);
        if (on && st < 0) st = i;
        else if (!on && st >= 0) {
            int x0 = sx0 + st, x1 = sx0 + i - 1;
            int yMin = sy1, yMax = sy0;
            for (int y = sy0; y <= sy1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    if (isSpeedFg(x, y)) {
                        if (y < yMin) yMin = y;
                        if (y > yMax) yMax = y;
                    }
                }
            }
            if (yMax - yMin + 1 >= 28 && yMax - yMin + 1 <= 54) {
                spans.push_back({x0, x1, yMin, yMax});
            }
            st = -1;
        }
    }
    if (spans.empty() || spans.size() > 3) return -1;

    static constexpr uint8_t kTemplates[10][7][5] = {
        {{0,1,1,1,0},{1,1,0,1,1},{1,0,0,0,1},{1,0,0,0,1},{1,0,0,0,1},{1,1,0,1,1},{0,1,1,1,0}},
        {{0,0,1,1,0},{0,1,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0}},
        {{0,1,1,1,0},{1,0,0,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,0,0},{1,1,0,0,0},{1,1,1,1,1}},
        {{1,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,1,1},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}},
        {{0,0,0,1,1},{0,0,1,1,1},{0,1,0,1,1},{1,0,0,1,1},{1,1,1,1,1},{0,0,0,1,1},{0,0,0,1,1}},
        {{1,1,1,1,1},{1,1,0,0,0},{1,1,1,1,0},{0,0,0,1,1},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}},
        {{0,1,1,1,0},{1,1,0,0,0},{1,1,1,1,0},{1,1,0,1,1},{1,0,0,0,1},{1,1,0,1,1},{0,1,1,1,0}},
        {{1,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,0,1,0,0},{0,1,1,0,0},{0,1,1,0,0},{0,1,0,0,0}},
        {{0,1,1,1,0},{1,1,0,1,1},{1,1,0,1,1},{0,1,1,1,0},{1,1,0,1,1},{1,1,0,1,1},{0,1,1,1,0}},
        {{0,1,1,1,0},{1,1,0,1,1},{1,0,0,1,1},{0,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,0,0}},
    };
    static constexpr uint8_t kAlt3[7][5] = {
        {0,1,1,1,0},{1,0,0,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}
    };

    int val = 0;
    for (const auto& sp : spans) {
        int dw = sp.x1 - sp.x0 + 1, dh = sp.y1 - sp.y0 + 1;
        float aspect = (float)dw / dh;
        int dig = -1;
        if (aspect <= 0.48f) {
            int stem = 0, tot = 0;
            for (int y = sp.y0 + 3; y <= sp.y1 - 3; ++y)
                for (int x = sp.x0 + dw / 2; x <= sp.x1; ++x) { tot++; if (isSpeedFg(x, y)) stem++; }
            dig = (tot > 0 && stem * 100 / tot >= 52) ? 1 : -1;
        } else if (aspect <= 0.92f) {
            float g[7][5] = {};
            for (int gy = 0; gy < 7; ++gy) {
                int y0 = sp.y0 + (gy * dh) / 7, y1 = sp.y0 + ((gy + 1) * dh - 1) / 7;
                for (int gx = 0; gx < 5; ++gx) {
                    int x0 = sp.x0 + (gx * dw) / 5, x1 = sp.x0 + ((gx + 1) * dw - 1) / 5;
                    int hits = 0, cnt = 0;
                    for (int y = y0; y <= y1; ++y)
                        for (int x = x0; x <= x1; ++x) { cnt++; if (isSpeedFg(x, y)) hits++; }
                    g[gy][gx] = cnt > 0 ? (float)hits / cnt : 0.0f;
                }
            }
            float bestErr = 999.0f;
            for (int d = 0; d <= 9; ++d) {
                if (d == 1) continue;
                float err = 0.0f;
                for (int gy = 0; gy < 7; ++gy)
                    for (int gx = 0; gx < 5; ++gx) { float df = g[gy][gx] - kTemplates[d][gy][gx]; err += df * df; }
                if (d == 3) {
                    float e2 = 0.0f;
                    for (int gy = 0; gy < 7; ++gy)
                        for (int gx = 0; gx < 5; ++gx) { float df = g[gy][gx] - kAlt3[gy][gx]; e2 += df * df; }
                    err = std::min(err, e2);
                }
                if (err < bestErr) { bestErr = err; dig = d; }
            }
            if (bestErr > 11.0f) dig = -1;
            else {
                if (dig == 5 || dig == 6) {
                    if (std::max(g[4][0], g[4][1] * 0.85f) >= 0.42f) {
                        dig = (std::max(g[1][4], g[2][4]) >= 0.42f) ? 8 : 6;
                    } else {
                        dig = 5;
                    }
                }
                if (dig == 6 && g[1][4] >= 0.50f && g[4][0] >= 0.48f) dig = 8;
                if (dig == 8 && std::max(g[1][4], g[2][4]) < 0.25f && g[4][0] >= 0.45f) dig = 6;
                if (dig == 0 || dig == 8) dig = (g[3][2] >= 0.35f) ? 8 : 0;
            }
        }
        if (dig < 0) return -1;
        val = val * 10 + dig;
    }
    return (val >= 0 && val <= 240) ? val : -1;
}

// Read Amap's top-left turn-card maneuver distance (`299米`, `87米`, `18米`, `5米`, `0米`, `1.2公里`) in meters!
// Verified across day & night captures:
//   - Big maneuver arrow icon sits at `x ~ 200..285` (`h ~ 77px`),
//   - Bold sans-serif distance digits sit at `x ~ 305..520, y ~ 62..108 + yShift` (`dh = 36..44px`, `dw = 18..36px`),
//   - Decimal dot `.` in `1.2公里` has `dh = 8..15px, dw = 8..15px` near baseline (`y0 >= yBase - 14`),
//   - Unit character `米` (`1` char, `w ~ 45..52, h ~ 46..52`) vs `公里` (`2` chars, each `w ~ 44..52, h ~ 46..52`).
int readTurnCardDistanceMeters(const uint8_t* rgba, int w, int h, SceneMode mode, bool navTopButtonsOpen,
                               int cardTopY, int cardLeftX, int cardRightX, bool darkInk,
                               bool isCompact123, bool isSplitNav, bool splitHasLaneBar) {
    if (mode != SceneMode::AmapNavigating) return -1;
    const bool isCanonical1025Dark = (!darkInk && !isCompact123 && !isSplitNav &&
                                      cardLeftX >= 152 && cardLeftX <= 190 && cardRightX >= 760 && cardRightX <= 812);
    int baseTop = isCanonical1025Dark ? (navTopButtonsOpen ? 144 : 20)
                                      : ((cardTopY > 0) ? cardTopY : (navTopButtonsOpen ? 144 : 20));
    int yShift = baseTop - 20;
    int yScan0 = isCanonical1025Dark ? (42 + yShift) : (baseTop + (isSplitNav ? 18 : 20));
    int yScan1 = std::min(h - 2, isCanonical1025Dark ? (114 + yShift) : (baseTop + (isSplitNav ? 124 : 94)));
    if (yScan1 <= yScan0 + 28) return -1;

    int bgSampleX = isCanonical1025Dark ? 640 : std::clamp(cardRightX - 50, 0, w - 1);
    int bgLum = lumOf(getPx(rgba, w, bgSampleX, std::min(h - 2, baseTop + 18)));
    std::vector<int> splitColBg;
    if (isSplitNav) {
        splitColBg.resize((size_t)(w), bgLum);
        for (int sx = std::max(0, cardLeftX); sx <= std::min(w - 1, cardRightX); ++sx) {
            int l1 = lumOf(getPx(rgba, w, sx, std::min(h - 2, baseTop + 10)));
            int l2 = lumOf(getPx(rgba, w, sx, std::min(h - 2, baseTop + 18)));
            splitColBg[(size_t)sx] = darkInk ? std::max(l1, l2) : std::min(l1, l2);
        }
    }
    auto isFg = [&](int x, int y) -> bool {
        Pixel p = getPx(rgba, w, x, y);
        int refBg = (!splitColBg.empty() && x >= 0 && x < w) ? splitColBg[(size_t)x] : bgLum;
        if (darkInk) {
            return (refBg - lumOf(p) >= 82) && std::max({p.r, p.g, p.b}) <= 128;
        }
        return (lumOf(p) - refBg >= 100) && std::min({p.r, p.g, p.b}) >= 130;
    };

    // On single-compartment CarPlay Split-Screen turn cards (NO bottom lane tray, e.g. `12米 请行驶到出入口` or `567米 进入 创苑路`),
    // CarPlay vertically centers the maneuver arrow + distance + road name (`12米` sits at `y = 130..174`, road name at `y = 218..252`)!
    // Auto-select the exact upper distance band (`yScan0..yScan1`) without ever touching the lower road-name row!
    if (isSplitNav && !splitHasLaneBar) {
        int upperRows = 0, midCenteredRows = 0;
        int probeX0 = std::clamp(cardLeftX + 136, 0, w - 2);
        int probeX1 = std::clamp(cardRightX - 60, probeX0 + 20, w - 1);
        for (int y = baseTop + 24; y <= std::min(h - 2, baseTop + 88); y += 2) {
            int hits = 0;
            for (int x = probeX0; x <= probeX1; x += 2) if (isFg(x, y)) hits++;
            if (hits >= 4) upperRows++;
        }
        for (int y = baseTop + 108; y <= std::min(h - 2, baseTop + 162); y += 2) {
            int hits = 0;
            for (int x = probeX0; x <= probeX1; x += 2) if (isFg(x, y)) hits++;
            if (hits >= 4) midCenteredRows++;
        }
        if (upperRows <= 4 && midCenteredRows >= 8) {
            yScan0 = baseTop + 96;
            yScan1 = std::min(h - 2, baseTop + 166);
        }
    }

    int xOffset = isSplitNav ? 116 : (isCompact123 ? 104 : 136);
    int xStart = isCanonical1025Dark ? 296 : std::clamp(cardLeftX + xOffset, 0, w - 2);
    int xEnd   = isCanonical1025Dark ? 680 : ((cardRightX > xStart + 60) ? std::clamp(cardRightX - 40, xStart + 40, w - 1) : 680);
    // In CarPlay Split-Screen (`10.25"` `cardLeftX=1200`), when a card is horizontally centered (`f0105` `7米` where arrow sits at `x=1326..1394`,
    // digits at `x=1432..1524`), or normal left-aligned (`arrow x=1246..1320`, digits `x=1351..`), find the maneuver arrow's right edge cleanly!
    if (isSplitNav) {
        int scanLeft = std::clamp(cardLeftX + 18, 0, w - 2);
        int arrowStart = -1, arrowEnd = -1, gapCols = 0;
        for (int tx = scanLeft; tx <= std::min(w - 2, cardLeftX + 245); ++tx) {
            int colFg = 0;
            for (int y = yScan0 - 16; y <= std::min(h - 2, yScan1 + 24); ++y) {
                if (y >= 0 && isFg(tx, y)) colFg++;
            }
            if (colFg >= 2) {
                if (arrowStart < 0) arrowStart = tx;
                arrowEnd = tx;
                gapCols = 0;
            } else if (arrowStart >= 0) {
                if (++gapCols >= 12) break;
            }
        }
        if (arrowStart >= 0 && arrowEnd - arrowStart >= 36 && arrowEnd + 8 < xEnd) {
            xStart = arrowEnd + 8;
        }
    }
    int spanW = xEnd - xStart + 1;
    std::vector<int> colCnt(spanW, 0);
    for (int x = xStart; x <= xEnd; ++x) {
        int c = 0;
        for (int y = yScan0; y <= yScan1; ++y) {
            if (isFg(x, y)) c++;
        }
        colCnt[x - xStart] = c;
    }

    struct Blob { int x0, x1, y0, y1; };
    std::vector<Blob> blobs;
    int st = -1;
    for (int i = 0; i <= spanW; ++i) {
        bool on = (i < spanW && colCnt[i] >= 2);
        if (on && st < 0) st = i;
        else if (!on && st >= 0) {
            int bx0 = xStart + st, bx1 = xStart + i - 1;
            int by0 = yScan1, by1 = yScan0;
            for (int y = yScan0; y <= yScan1; ++y) {
                for (int x = bx0; x <= bx1; ++x) {
                    if (isFg(x, y)) {
                        if (y < by0) by0 = y;
                        if (y > by1) by1 = y;
                    }
                }
            }
            if (by1 >= by0) {
                int bw = bx1 - bx0 + 1, bh = by1 - by0 + 1;
                // Split `'7.'` kerning pair (`7.7公里`, `37.7公里`, `47.8公里` in `s104112`), where `'7'` (`w ~ 28..30px`) overhangs above
                // the baseline dot `.` (`w ~ 8..10px, y0 >= by1 - 12`) with zero upper-right strokes at `x >= bx1 - 9, y <= by1 - 14`!
                if (bw >= 36 && bw <= 43 && bh >= 34 && bh <= 43) {
                    int upperRightInk = 0, lowerRightDot = 0;
                    for (int y = by0; y <= by1 - 13; ++y)
                        for (int x = bx1 - 8; x <= bx1; ++x) if (isFg(x, y)) upperRightInk++;
                    for (int y = by1 - 11; y <= by1; ++y)
                        for (int x = bx1 - 9; x <= bx1; ++x) if (isFg(x, y)) lowerRightDot++;
                    if (upperRightInk == 0 && lowerRightDot >= 12) {
                        int splitX = bx1 - 10;
                        while (splitX > bx0 + 18) {
                            bool anyUpper = false;
                            for (int y = by0; y <= by1 - 12; ++y) if (isFg(splitX, y)) { anyUpper = true; break; }
                            if (anyUpper) break;
                            splitX--;
                        }
                        int dotX0 = splitX + 1;
                        while (dotX0 < bx1 && colCnt[dotX0 - xStart] == 0) dotX0++;
                        int dBy0 = by1, dBy1 = by0;
                        for (int y = by1 - 13; y <= by1; ++y)
                            for (int x = dotX0; x <= bx1; ++x)
                                if (isFg(x, y)) { dBy0 = std::min(dBy0, y); dBy1 = std::max(dBy1, y); }
                        blobs.push_back({bx0, splitX, by0, by1});
                        if (dBy1 >= dBy0) blobs.push_back({dotX0, bx1, dBy0, dBy1});
                        st = -1;
                        continue;
                    }
                }
                blobs.push_back({bx0, bx1, by0, by1});
            }
            st = -1;
        }
    }
    if (blobs.size() < 2) return -1;

    static constexpr uint8_t kTemplates[10][7][5] = {
        {{0,1,1,1,0},{1,1,0,1,1},{1,0,0,0,1},{1,0,0,0,1},{1,0,0,0,1},{1,1,0,1,1},{0,1,1,1,0}},
        {{0,0,1,1,0},{0,1,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0},{0,0,1,1,0}},
        {{0,1,1,1,0},{1,0,0,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,0,0},{1,1,0,0,0},{1,1,1,1,1}},
        {{1,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,1,1},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}},
        {{0,0,0,1,1},{0,0,1,1,1},{0,1,0,1,1},{1,0,0,1,1},{1,1,1,1,1},{0,0,0,1,1},{0,0,0,1,1}},
        {{1,1,1,1,1},{1,1,0,0,0},{1,1,1,1,0},{0,0,0,1,1},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}},
        {{0,1,1,1,0},{1,1,0,0,0},{1,1,1,1,0},{1,1,0,1,1},{1,0,0,0,1},{1,1,0,1,1},{0,1,1,1,0}},
        {{1,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,0,1,0,0},{0,1,1,0,0},{0,1,1,0,0},{0,1,0,0,0}},
        {{0,1,1,1,0},{1,1,0,1,1},{1,1,0,1,1},{0,1,1,1,0},{1,1,0,1,1},{1,1,0,1,1},{0,1,1,1,0}},
        {{0,1,1,1,0},{1,1,0,1,1},{1,0,0,1,1},{0,1,1,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,1,1,0,0}},
    };
    static constexpr uint8_t kAlt3[7][5] = {
        {0,1,1,1,0},{1,0,0,1,1},{0,0,0,1,1},{0,0,1,1,0},{0,0,0,1,1},{1,0,0,1,1},{0,1,1,1,0}
    };

    auto decodeSansDigit = [&](const Blob& b) -> int {
        int dw = b.x1 - b.x0 + 1, dh = b.y1 - b.y0 + 1;
        int minDh = (isCompact123 || isSplitNav) ? 26 : 33;
        int minDw = (isCompact123 || isSplitNav) ? 11 : 14;
        if (dh < minDh || dh > 45 || dw < minDw || dw > 43) return -1;
        float aspect = (float)dw / dh;
        if (aspect <= 0.60f) {
            int stem = 0, tot = 0;
            for (int y = b.y0 + 3; y <= b.y1 - 3; ++y)
                for (int x = b.x0 + dw / 2; x <= b.x1; ++x) { tot++; if (isFg(x, y)) stem++; }
            return (tot > 0 && stem * 100 / tot >= 50) ? 1 : -1;
        }
        if (aspect > 1.12f) return -1;
        float g[7][5] = {};
        for (int gy = 0; gy < 7; ++gy) {
            int y0 = b.y0 + (gy * dh) / 7, y1 = b.y0 + ((gy + 1) * dh - 1) / 7;
            for (int gx = 0; gx < 5; ++gx) {
                int x0 = b.x0 + (gx * dw) / 5, x1 = b.x0 + ((gx + 1) * dw - 1) / 5;
                int hits = 0, cnt = 0;
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) { cnt++; if (isFg(x, y)) hits++; }
                g[gy][gx] = cnt > 0 ? (float)hits / cnt : 0.0f;
            }
        }
        int bestDig = -1;
        float bestErr = 999.0f;
        for (int d = 0; d <= 9; ++d) {
            if (d == 1) continue;
            float err = 0.0f;
            for (int gy = 0; gy < 7; ++gy)
                for (int gx = 0; gx < 5; ++gx) { float df = g[gy][gx] - kTemplates[d][gy][gx]; err += df * df; }
            if (d == 3) {
                float e2 = 0.0f;
                for (int gy = 0; gy < 7; ++gy)
                    for (int gx = 0; gx < 5; ++gx) { float df = g[gy][gx] - kAlt3[gy][gx]; e2 += df * df; }
                err = std::min(err, e2);
            }
            if (err < bestErr) { bestErr = err; bestDig = d; }
        }
        if (bestErr > 11.5f) return -1;
        if (bestDig == 5 || bestDig == 6) bestDig = (std::max(g[4][0], g[4][1] * 0.85f) >= 0.42f) ? 6 : 5;
        if (bestDig == 0 || bestDig == 8) bestDig = (g[3][2] >= 0.35f) ? 8 : 0;
        // Disambiguate bold sans-serif `6`, `8`, `9` cleanly using upper-right (`g[2][4]`) and lower-left (`g[4][0]`) open gaps:
        //   - `6` has open upper-right (`g[2][4] < 0.28`, `g[4][0] >= 0.65`)
        //   - `9` has open lower-left (`g[4][0] < 0.35`, `g[2][4] >= 0.65`)
        //   - `8` has BOTH loops closed (`g[2][4] >= 0.38 && g[4][0] >= 0.55`) and indented waist (`g[3][0] < 0.55 && g[3][4] < 0.55`)
        if (bestDig == 6 || bestDig == 8 || bestDig == 9) {
            if (g[2][4] < 0.30f && g[4][0] >= 0.55f) bestDig = 6;
            else if (g[4][0] < 0.35f && g[2][4] >= 0.55f) bestDig = 9;
            else if (g[2][4] >= 0.38f && g[4][0] >= 0.55f) bestDig = 8;
        }
        return bestDig;
    };

    int intVal = 0;
    int fracVal = 0;
    int fracDigits = 0;
    bool seenDot = false;
    int digitsRead = 0;
    size_t unitStartIdx = blobs.size();

    for (size_t i = 0; i < blobs.size(); ++i) {
        const auto& b = blobs[i];
        int bw = b.x1 - b.x0 + 1;
        int bh = b.y1 - b.y0 + 1;
        // Skip stray left-arrow tip near `xStart` (`bh >= 40` OR truncated arrow head tip `b.x0 <= xStart + 4 && bw <= 14`)
        if (i == 0 && ((b.x0 < xStart + 12 && bh >= ((isCompact123 || isSplitNav) ? 40 : 46)) ||
                       (isSplitNav && b.x0 <= xStart + 4 && bw <= 14))) continue;

        // Decimal point `.` (`w = 5..17, h = 5..17`, near bottom baseline)
        int dotMinY = isCanonical1025Dark ? (86 + yShift) : (isSplitNav ? (b.y1 >= baseTop + 92 ? b.y1 - 18 : baseTop + 54) : (baseTop + (isCompact123 ? 54 : 66)));
        if (!seenDot && digitsRead >= 1 && bw >= 5 && bw <= 17 && bh >= 5 && bh <= 17 && b.y0 >= dotMinY) {
            seenDot = true;
            continue;
        }

        // Unit character `米` or `公` (`bh >= 44 && bw >= 42` on 10.25", `48x48` vs `33x40` digits on split-screen, `>= 36` on 12.3")
        int unitMinW = isSplitNav ? 42 : (isCompact123 ? 35 : 42);
        int unitMinH = isSplitNav ? 44 : (isCompact123 ? 36 : 44);
        if (digitsRead >= 1 && ((bh >= unitMinH && bw >= unitMinW) || bw >= unitMinW + 3 || bh >= unitMinH + 2)) {
            unitStartIdx = i;
            break;
        }

        int d = decodeSansDigit(b);
        if (d < 0) return -1;
        if (!seenDot) {
            intVal = intVal * 10 + d;
        } else {
            fracVal = fracVal * 10 + d;
            fracDigits++;
        }
        digitsRead++;
        if (digitsRead > 4) return -1;
    }

    if (digitsRead == 0 || unitStartIdx >= blobs.size()) return -1;

    // Count unit CJK characters immediately following digits (`米` = 1 char, `公里` = 2 chars)
    int unitChars = 0;
    int prevX1 = blobs[unitStartIdx].x0;
    for (size_t i = unitStartIdx; i < blobs.size(); ++i) {
        const auto& u = blobs[i];
        int uw = u.x1 - u.x0 + 1, uh = u.y1 - u.y0 + 1;
        if (u.x0 - prevX1 > 22) break;
        if (uh >= ((isCompact123 || isSplitNav) ? 34 : 42) && uw >= ((isCompact123 || isSplitNav) ? 26 : 32) && uw <= 58) {
            unitChars++;
            prevX1 = u.x1;
        }
    }
    if (unitChars <= 0) return -1;

    bool isKm = seenDot || (unitChars >= 2);
    if (isKm) {
        double km = (double)intVal;
        double scale = 1.0;
        for (int k = 0; k < fracDigits; ++k) scale *= 10.0;
        if (fracDigits > 0) km += (double)fracVal / scale;
        int meters = (int)std::round(km * 1000.0);
        return (meters >= 100 && meters <= 999000) ? meters : -1;
    }
    return (intVal >= 0 && intVal <= 2999) ? intVal : -1;
}

} // namespace

bool AmapVisionDetector::inferRawFrameDimensions(uint64_t byteSize, int& outWidth, int& outHeight, int& outBpp) {
    struct KnownMode {
        int w;
        int h;
    };
    // Ordered with canonical BMW iDrive 7 (`1920x720`) first, followed by all BMW CID / CarPlay screen variants:
    //   - `1920x720`  (8:3) : BMW iDrive 7 10.25" & 12.3" native HU_MGU (3/4/5/6/7/8 Series, X3/X4/X5/X6/X7, Z4)
    //   - `1440x540`  (8:3) : Pre-LCI G30 5 Series / G32 6GT 10.25" ID6 CID retrofitted to MGU (`mgu-render` PR #500)
    //   - `1280x480`  (8:3) : Entry/Live Cockpit Plus 8.8" CID (`6U2`, G20/F40)
    //   - `1600x600`  (8:3) : Intermediate 8:3 automotive CID
    //   - `2560x960`  (8:3) : High-DPI 8:3 CID
    //   - `2880x960`  (3:1) : BMW iDrive 8 14.9" curved CID (`MGU21`)
    //   - `1920x1080` (16:9): External FHD capture / CarPlay codec stream
    //   - `1280x720`  (16:9): External HD capture / CarPlay 720p stream
    //   - `800x480`   (5:3) : Compact WVGA stream
    static constexpr KnownMode kModes[] = {
        {1920, 720},
        {1440, 540},
        {1280, 480},
        {1600, 600},
        {2560, 960},
        {2880, 960},
        {1920, 1080},
        {1280, 720},
        {800,  480},
    };
    // Check 4-byte (`XRGB8888` / `BGRA`) framebuffers across ALL modes FIRST before 3-byte `RGB24`!
    // Why: `1920*1080*4 == 8,294,400 == 2880*960*3` and `1280*720*4 == 3,686,400`, while `winston-grabber`
    // on Weston DRM surfaces is natively 4-bpp (`XRGB8888`), so 4-bpp modes must never be shadowed by 3-bpp collisions!
    for (int targetBpp : {4, 3}) {
        for (const auto& m : kModes) {
            const uint64_t npx = (uint64_t)m.w * (uint64_t)m.h;
            if (byteSize == npx * (uint64_t)targetBpp) {
                outWidth = m.w;
                outHeight = m.h;
                outBpp = targetBpp;
                return true;
            }
        }
    }
    return false;
}

void AmapVisionDetector::normalizeRgbaTo1920x720(
    const uint8_t* srcRgba,
    int srcW,
    int srcH,
    std::vector<uint8_t>& outRgba1920
) {
    constexpr int kDstW = AmapFixedLayout::kCanvasW;
    constexpr int kDstH = AmapFixedLayout::kCanvasH;
    outRgba1920.resize((size_t)kDstW * kDstH * 4);
    if (!srcRgba || srcW <= 0 || srcH <= 0) {
        std::fill(outRgba1920.begin(), outRgba1920.end(), 0);
        return;
    }
    if (srcW == kDstW && srcH == kDstH) {
        std::memcpy(outRgba1920.data(), srcRgba, outRgba1920.size());
        return;
    }

    // Precompute horizontal source indices & 8-bit weights once per frame (`1920` entries)
    // using exact Q8 fixed-point pixel-center mapping `((2 * dx + 1) * srcW * 256) / (2 * dstW) - 128`!
    int x0Tbl[kDstW];
    int x1Tbl[kDstW];
    uint16_t wxTbl[kDstW];
    for (int dx = 0; dx < kDstW; ++dx) {
        int64_t fp = (((int64_t)(2 * dx + 1) * srcW) << 8) / (2 * kDstW) - 128; // Q8 (`256` == 1.0)
        if (fp <= 0) {
            x0Tbl[dx] = 0;
            x1Tbl[dx] = 0;
            wxTbl[dx] = 0;
        } else {
            int sx = (int)(fp >> 8);
            int frac = (int)(fp & 0xFF);
            if (sx >= srcW - 1) {
                x0Tbl[dx] = srcW - 1;
                x1Tbl[dx] = srcW - 1;
                wxTbl[dx] = 0;
            } else {
                x0Tbl[dx] = sx;
                x1Tbl[dx] = sx + 1;
                wxTbl[dx] = (uint16_t)frac;
            }
        }
    }

    for (int dy = 0; dy < kDstH; ++dy) {
        int64_t fpY = (((int64_t)(2 * dy + 1) * srcH) << 8) / (2 * kDstH) - 128; // Q8 (`256` == 1.0)
        int sy0 = 0, sy1 = 0;
        uint16_t wy = 0;
        if (fpY > 0) {
            int sy = (int)(fpY >> 8);
            int fracY = (int)(fpY & 0xFF);
            if (sy >= srcH - 1) {
                sy0 = sy1 = srcH - 1;
                wy = 0;
            } else {
                sy0 = sy;
                sy1 = sy + 1;
                wy = (uint16_t)fracY;
            }
        }
        const uint8_t* row0 = srcRgba + (size_t)sy0 * (size_t)srcW * 4;
        const uint8_t* row1 = srcRgba + (size_t)sy1 * (size_t)srcW * 4;
        uint8_t* dstRow = outRgba1920.data() + (size_t)dy * (size_t)kDstW * 4;
        const uint32_t wyInv = 256u - wy;

        for (int dx = 0; dx < kDstW; ++dx) {
            const uint8_t* p00 = row0 + (size_t)x0Tbl[dx] * 4;
            const uint8_t* p01 = row0 + (size_t)x1Tbl[dx] * 4;
            const uint8_t* p10 = row1 + (size_t)x0Tbl[dx] * 4;
            const uint8_t* p11 = row1 + (size_t)x1Tbl[dx] * 4;
            const uint32_t wx = wxTbl[dx];
            const uint32_t wxInv = 256u - wx;
            const uint32_t w00 = wxInv * wyInv;
            const uint32_t w01 = wx * wyInv;
            const uint32_t w10 = wxInv * wy;
            const uint32_t w11 = wx * wy;

            uint8_t* d = dstRow + (size_t)dx * 4;
            d[0] = (uint8_t)((p00[0] * w00 + p01[0] * w01 + p10[0] * w10 + p11[0] * w11 + 32768u) >> 16);
            d[1] = (uint8_t)((p00[1] * w00 + p01[1] * w01 + p10[1] * w10 + p11[1] * w11 + 32768u) >> 16);
            d[2] = (uint8_t)((p00[2] * w00 + p01[2] * w01 + p10[2] * w10 + p11[2] * w11 + 32768u) >> 16);
            d[3] = 255;
        }
    }
}

bool AmapVisionDetector::detectRightHandCarPlayDock(const uint8_t* rgba1920) {
    if (!rgba1920) return false;
    constexpr int w = AmapFixedLayout::kCanvasW;

    // 20-byte-read ultra-fast gate: in Left-Hand-Dock CarPlay, `x = 28..108, y = 48` is ALWAYS the frosted dock
    // (or CarPlay time pill `09:37`), NEVER a solid dark-navy Amap turn card (`r <= 42, b >= r + 6`) and NEVER has
    // an Amap watermark shifted left by `156px` / `120px`!
    int leftZoneNavyCard = 0;
    for (int x : {28, 68, 108, 140}) {
        Pixel lp = getPx(rgba1920, w, x, 48);
        if (isDarkNavyCard(lp) && lp.r <= 42) leftZoneNavyCard++;
    }
    bool lhdNavLogo    = hasAmapWatermarkLogo(rgba1920, w, 825, 656, 878, 696);
    bool lhdCruiseLogo = hasAmapWatermarkLogo(rgba1920, w, 160, 656, 215, 696);
    if (lhdNavLogo || lhdCruiseLogo) return false;

    bool rhdNavLogo    = hasAmapWatermarkLogo(rgba1920, w, 825 - 156, 656, 878 - 156, 696);
    bool rhdCruiseLogo = hasAmapWatermarkLogo(rgba1920, w, 4, 656, 215 - 156, 696);
    if (leftZoneNavyCard < 3 && !rhdNavLogo && !rhdCruiseLogo) return false;

    int bmwTopBlack = 0;
    for (int x = 320; x <= 1720; x += 50) {
        if (lumOf(getPx(rgba1920, w, x, 18)) <= 18) bmwTopBlack++;
    }
    if (bmwTopBlack >= 24) return false;

    // In canonical Left-Dock CarPlay, `x = 154..158` is the crisp vertical seam between the frosted dock (`0..155`)
    // and Amap's turn card (`160..804`). In Right-Hand-Dock CarPlay:
    //   1) The turn card / map starts directly at the LEFT screen edge (`x = 4..648`), so there is NO dock seam at `x = 156`,
    //      OR a dark navy turn card (`r <= 42, b >= r + 6`) already occupies `x = 24..148` (inside the left-dock zone!), AND
    //   2) The frosted CarPlay dock sits on `x = 1764..1919` WITH CarPlay app icons (saturated green Phone icon `G >= 165, G - R >= 70`
    //      or blue/red app tile at `x = 1805..1885, y = 180..540`) AND a vertical seam around `x = 1762..1768`!
    int frostedRightDock = 0;
    int rightDockAppIconPx = 0;
    for (int y = 80; y <= 656; y += 16) {
        Pixel p1 = getPx(rgba1920, w, 1792, y);
        Pixel p2 = getPx(rgba1920, w, 1904, y);
        int l1 = lumOf(p1), l2 = lumOf(p2);
        int wid1 = std::abs((int)p1.r - (int)p1.b);
        int wid2 = std::abs((int)p2.r - (int)p2.b);
        if (l1 >= 20 && l1 <= 250 && l2 >= 20 && l2 <= 250 &&
            std::abs(l1 - l2) <= 42 && wid1 <= 88 && wid2 <= 88) {
            frostedRightDock++;
        }
    }
    // Check CarPlay's signature green Phone icon / vivid app tiles inside `[1808..1880, 190..520]`
    for (int y = 190; y <= 520; y += 12) {
        for (int x = 1812; x <= 1876; x += 12) {
            Pixel ic = getPx(rgba1920, w, x, y);
            bool greenPhone = (ic.g >= 170 && ic.r <= 95 && ic.b <= 110 && (int)ic.g - (int)ic.r >= 85);
            bool redMusic   = (ic.r >= 195 && ic.g <= 85 && ic.b <= 95 && (int)ic.r - (int)ic.g >= 115);
            if (greenPhone || redMusic) rightDockAppIconPx++;
        }
    }
    if (frostedRightDock < 22 || rightDockAppIconPx < 3) return false;

    int rhdCardHits = 0;
    for (int cx : {260, 440, 580}) {
        Pixel cp = getPx(rgba1920, w, cx, 44);
        if (isDarkNavyCard(cp) && cp.r <= 42) rhdCardHits++;
    }
    return rhdNavLogo || rhdCruiseLogo || (leftZoneNavyCard >= 3 && rhdCardHits >= 2);
}

void AmapVisionDetector::remapRightDockToCanonical(const uint8_t* srcRgba1920, std::vector<uint8_t>& outRgba1920) {
    constexpr int kW = AmapFixedLayout::kCanvasW;
    constexpr int kH = AmapFixedLayout::kCanvasH;
    constexpr int kDockW = AmapFixedLayout::kLeftDockMaxX; // 156 px
    constexpr int kContentW = kW - kDockW;                  // 1764 px
    outRgba1920.resize((size_t)kW * kH * 4);
    for (int y = 0; y < kH; ++y) {
        const uint8_t* srcRow = srcRgba1920 + (size_t)y * kW * 4;
        uint8_t* dstRow = outRgba1920.data() + (size_t)y * kW * 4;
        // Move right-edge dock `[1764..1919]` -> canonical left-edge `[0..155]` (preserving non-mirrored glyph orientation!)
        std::memcpy(dstRow, srcRow + (size_t)kContentW * 4, (size_t)kDockW * 4);
        // Shift Amap content viewport `[0..1763]` -> canonical `[156..1919]`!
        std::memcpy(dstRow + (size_t)kDockW * 4, srcRow, (size_t)kContentW * 4);
    }
}

FramePerception AmapVisionDetector::analyzeRGBA(const uint8_t* rgba, int width, int height, bool skipVisualSpeed) const {
    auto t0 = std::chrono::steady_clock::now();
    FramePerception res;
    if (!rgba || width <= 0 || height <= 0) return res;
    res.inputWidth = width;
    res.inputHeight = height;

    // ZERO-COPY FAST PATH FOR NATIVE 1920x720 LEFT-DOCK FRAMES:
    //   - On stock 1920x720 CarPlay frames, `workRgba` points directly to `rgba` with ZERO allocations and ZERO pixel modifications!
    //   - On non-1920x720 CID screens (`1440x540`, `1280x480`, `1600x600`, `2880x960`, etc.), normalize once onto a 1920x720 canvas.
    std::vector<uint8_t> scaledBuf;
    std::vector<uint8_t> dockRemapBuf;
    const uint8_t* workRgba = rgba;
    if (width != AmapFixedLayout::kCanvasW || height != AmapFixedLayout::kCanvasH) {
        if (width < 480 || height < 240) return res;
        normalizeRgbaTo1920x720(rgba, width, height, scaledBuf);
        workRgba = scaledBuf.data();
        width = AmapFixedLayout::kCanvasW;
        height = AmapFixedLayout::kCanvasH;
    }

    // =========================================================================
    // DETERMINISTIC ROI-TILED + DAY/NIGHT DUAL-BRANCH PIPELINE FOR AMAP CARPLAY:
    //   Stage 1: Scene Gate + Day/Night Theme Classification (`detectScene` + `classifyMapTheme`)
    //   Stage 2: Fixed Top-Left Card Tile (`x=160..808`) -> Slide Gate, Compartment Split, Distance, Lanes / Junction
    //   Stage 3: Fixed Speedometer Ball (`904,96`), Vertical Interval Capsule (`848..960, 170..366`), Bottom Road Bar (`y>=634`)
    //   Stage 4: Masked Open 3D Map Zone -> Day/Night Traffic-Light Capsules + Floating Speed-Limit Cameras
    // =========================================================================
    DetectedSceneMeta smeta{};
    if (detectRightHandCarPlayDock(workRgba)) {
        remapRightDockToCanonical(workRgba, dockRemapBuf);
        workRgba = dockRemapBuf.data();
        res.rightHandDock = true;
    }
    rgba = workRgba;

    // =========================================================================
    // MULTI-PATH SCENE ROUTER (NEVER VETO FULLSCREEN WHEN SPLIT TILE IS ABSENT!):
    //   - Only enter Split-Screen Navigation when BOTH CarPlay's 3-tile split layout AND an active
    //     top-right navigation turn card are positively confirmed!
    //   - If `analyzeIsolatedSplitTurnCardTile` does not find a split turn card, ALWAYS fall through
    //     to `detectScene()` so Fullscreen Amap Navigation / Cruise is NEVER falsely blocked!
    // =========================================================================
    SplitDashboardTiles splitTiles{};
    if (detectCarPlaySplitDashboardLayout(rgba, splitTiles)) {
        res.isSplitScreenLayout = true;
        if (analyzeIsolatedSplitTurnCardTile(rgba, width, height, splitTiles, smeta)) {
            // Active Split-Screen Navigation confirmed!
            res.isCompact123Layout = splitTiles.isCompact123;
            res.splitMapMaxX = splitTiles.mapX1;
            res.mode = SceneMode::AmapNavigating;
            res.isSplitScreenNav = true;
            res.navCardDarkInk = smeta.turnCardDarkInk;
            res.theme = classifyMapTheme(rgba, width, height, splitTiles.mapX0 + 180, splitTiles.mapX1 - 80);

            // Tile B (Top-Right Turn Card): Reuse shared `extractTurnCardLaneBar` & `readTurnCardDistanceMeters`
            res.navCardTopY = smeta.turnCardTopY;
            res.navCardLeftX = smeta.turnCardLeftX;
            res.navCardRightX = smeta.turnCardRightX;
            res.navCardBottomY = smeta.turnCardBottomY;
            res.turnCardTransitioning = false;
            if (smeta.splitHasSubLane && smeta.splitLaneTopY > 0) {
                res.cardHasLaneCompartment = true;
                res.navLaneTopY = smeta.splitLaneTopY;
                res.navHeaderBottomY = smeta.splitLaneTopY - 2;
                extractTurnCardLaneBar(rgba, width, height, res.mode, res.theme,
                                       smeta.splitLaneTopY, smeta.splitLaneBotY, res.laneBar,
                                       res.navCardLeftX, res.navCardRightX, res.navCardDarkInk);
            } else {
                res.cardHasLaneCompartment = false;
                res.navLaneTopY = 0;
                res.navHeaderBottomY = smeta.turnCardBottomY;
            }
            res.turnDistanceMeters = readTurnCardDistanceMeters(rgba, width, height, res.mode, false,
                                                                res.navCardTopY, res.navCardLeftX, res.navCardRightX,
                                                                res.navCardDarkInk, res.isCompact123Layout, true,
                                                                res.cardHasLaneCompartment);

            // Tile A (Left Map): Reuse shared Speedometer Ball, Speed-Limit Camera, and Traffic-Light detectors strictly inside `[mapX0..mapX1]`!
            const int splitSpeedBallCx = res.isCompact123Layout ? 204 : 240;
            res.speedBallOverspeed = detectAmapSpeedometerBallOverspeed(rgba, width, height, res.mode, res.isCompact123Layout, splitSpeedBallCx);
            if (!skipVisualSpeed) {
                res.visualSpeedKmh = readAmapNavSpeedometerBall(rgba, width, height, res.mode, false, res.isCompact123Layout, splitSpeedBallCx);
            }
            detectSpeedLimitAlerts(rgba, width, height, res.mode, res.navCardBottomY,
                                   res.speedLimit, res.intervalSpeed, res.roadLimitKmh,
                                   res.isCompact123Layout, true, res.splitMapMaxX);
            detectTrafficLights(rgba, width, height, res.mode, res.theme, res.navCardBottomY,
                                false, res.lights, res.lightGroups,
                                res.isCompact123Layout, true, res.splitMapMaxX);

            auto t1 = std::chrono::steady_clock::now();
            res.elapsedMicros = std::chrono::duration<double, std::micro>(t1 - t0).count();
            return res;
        }
        smeta = {};
    }

    res.mode = detectScene(rgba, width, height, smeta);
    bool navTopButtonsOpen = smeta.navTopButtonsOpen;
    int turnCardBottomY = smeta.turnCardBottomY;
    res.isCompact123Layout = smeta.isCompact123;
    res.isSplitScreenNav = smeta.isSplitScreenNav;
    res.splitMapMaxX = smeta.splitMapMaxX;
    res.navCardDarkInk = smeta.turnCardDarkInk;
    if (res.mode != SceneMode::NotAmap) {
        res.theme = classifyMapTheme(rgba, width, height);
    }

    if (res.mode == SceneMode::AmapNavigating || res.mode == SceneMode::AmapCruise) {
        int effectiveCardMaskBottomY = turnCardBottomY;

        if (res.mode == SceneMode::AmapNavigating && !res.isCompact123Layout && !res.navCardDarkInk) {
            // Canonical 10.25" Dark Turn-Card Pipeline (zero-change fast path for 36,018 verified frames!)
            int yShift = navTopButtonsOpen ? 124 : 0;
            res.navCardTopY = AmapFixedLayout::kNavCardTopNormalY + yShift;

            int yPad1 = 32 + yShift;
            int yPad2 = 36 + yShift;
            int refCardR = 29, refCardG = 39, refCardB = 55;
            bool foundRef = false;
            for (int cx : {640, 460, 740}) {
                Pixel pr = getPx(rgba, width, cx, yPad1);
                if (isDarkNavyCard(pr) && pr.r <= 40) {
                    refCardR = pr.r; refCardG = pr.g; refCardB = pr.b;
                    foundRef = true;
                    break;
                }
            }
            int bestS = -1, bestE = -1;
            if (foundRef) {
                auto isPadOrTip = [&](Pixel q) {
                    if (isDarkNavyCard(q) &&
                        std::abs((int)q.r - refCardR) <= 13 &&
                        std::abs((int)q.g - refCardG) <= 13 &&
                        std::abs((int)q.b - refCardB) <= 15) {
                        return true;
                    }
                    int sat = std::max({q.r, q.g, q.b}) - std::min({q.r, q.g, q.b});
                    return lumOf(q) >= 180 && sat <= 18;
                };
                int curS = -1, curLast = -1, gap = 0;
                for (int x = 165; x <= 808; ++x) {
                    bool ok = (x <= 798) &&
                              isPadOrTip(getPx(rgba, width, x, yPad1)) &&
                              isPadOrTip(getPx(rgba, width, x, yPad2));
                    if (ok) {
                        if (curS < 0) curS = x;
                        curLast = x;
                        gap = 0;
                    } else if (curS >= 0) {
                        if (++gap >= 8 || x > 798) {
                            if (curLast - curS > bestE - bestS) { bestS = curS; bestE = curLast; }
                            curS = -1;
                            gap = 0;
                        }
                    }
                }
            }
            res.turnCardTransitioning = (!foundRef || bestS < 0 || bestS > 206 || bestE < 764 || (bestE - bestS) < 562);
            res.navCardLeftX = (!res.turnCardTransitioning && bestS > 0) ? bestS : 160;
            res.navCardRightX = (!res.turnCardTransitioning && bestE > 0) ? bestE : 804;

            int headerRefLum = lumOf(Pixel{(uint8_t)refCardR, (uint8_t)refCardG, (uint8_t)refCardB, 255});
            int exactBotY = std::max(182 + yShift, turnCardBottomY);
            if (!res.turnCardTransitioning) {
                int lastBothNavyY = 176 + yShift;
                int dividerY = 0;
                int trayRefLum = -1;
                auto pickLeftGutterPx = [&](int yy) -> Pixel {
                    Pixel a = getPx(rgba, width, 176, yy);
                    if (isDarkNavyCard(a) && a.r <= 44 && lumOf(a) <= headerRefLum + 4) return a;
                    Pixel b = getPx(rgba, width, 200, yy);
                    if (isDarkNavyCard(b) && b.r <= 44 && lumOf(b) <= headerRefLum + 4) return b;
                    Pixel c = getPx(rgba, width, 208, yy);
                    if (isDarkNavyCard(c) && c.r <= 44 && lumOf(c) <= headerRefLum + 4) return c;
                    return (yy >= 278 + yShift) ? b : a;
                };
                for (int y = 176 + yShift; y <= std::min(height - 4, 360 + yShift); y += 2) {
                    Pixel pL = pickLeftGutterPx(y);
                    Pixel pR = getPx(rgba, width, 752, y);
                    int lL = lumOf(pL), lR = lumOf(pR);
                    if (y >= 216 + yShift && y <= 284 + yShift) {
                        Pixel pLBelow = pickLeftGutterPx(std::min(height - 2, y + 12));
                        Pixel pRBelow = getPx(rgba, width, 752, std::min(height - 2, y + 12));
                        bool belowIsDarkerTray = isDarkNavyCard(pLBelow) && isDarkNavyCard(pRBelow) &&
                                                 std::abs(lumOf(pLBelow) - lumOf(pRBelow)) <= 3 &&
                                                 lumOf(pLBelow) <= headerRefLum + 2 && lumOf(pRBelow) <= headerRefLum + 2 &&
                                                 (lumOf(pLBelow) < headerRefLum || std::abs(lL - lumOf(pLBelow)) >= 1 ||
                                                  std::abs((int)pL.b - (int)pLBelow.b) >= 2);
                        Pixel pLm1 = pickLeftGutterPx(y - 1);
                        Pixel pRm1 = getPx(rgba, width, 752, y - 1);
                        int lLm1 = lumOf(pLm1), lRm1 = lumOf(pRm1);
                        bool isOddDivRow = (std::abs(lLm1 - lRm1) <= 6) && (lLm1 >= headerRefLum + 8 && lLm1 <= 115);
                        bool isDivRow = ((std::abs(lL - lR) <= 6) &&
                                         ((lL <= std::max(3, headerRefLum - 2)) || (lL >= headerRefLum + 4 && lL <= 95) ||
                                          (std::abs(lL - lumOf(pLBelow)) >= 1 && belowIsDarkerTray))) ||
                                        isOddDivRow;
                        if (isDivRow && belowIsDarkerTray && dividerY == 0) {
                            dividerY = isOddDivRow ? (y - 1) : y;
                            trayRefLum = (lumOf(pLBelow) + lumOf(pRBelow)) / 2;
                        }
                        if (isDivRow && belowIsDarkerTray) {
                            lastBothNavyY = y;
                            continue;
                        }
                    }
                    if (dividerY > 0 && y > dividerY + 84) break;
                    bool okL = isDarkNavyCard(pL) && pL.r <= 44 && lL <= headerRefLum + 4;
                    bool okR = isDarkNavyCard(pR) && pR.r <= 44 && lR <= headerRefLum + 4;
                    if (dividerY > 0 && y >= dividerY + 8 && trayRefLum >= 0) {
                        okL = okL && std::abs(lL - trayRefLum) <= 3;
                        okR = okR && std::abs(lR - trayRefLum) <= 3 && std::abs(lL - lR) <= 4;
                    }
                    if (okL && okR) {
                        lastBothNavyY = y;
                    } else if (y >= 180 + yShift) {
                        Pixel pL2 = pickLeftGutterPx(std::min(height - 2, y + 6));
                        Pixel pR2 = getPx(rgba, width, 752, std::min(height - 2, y + 6));
                        bool ok2 = isDarkNavyCard(pL2) && isDarkNavyCard(pR2) && lumOf(pL2) <= headerRefLum + 3 && lumOf(pR2) <= headerRefLum + 3;
                        if (dividerY > 0 && y >= dividerY + 8 && trayRefLum >= 0) {
                            ok2 = ok2 && std::abs(lumOf(pL2) - trayRefLum) <= 3 && std::abs(lumOf(pR2) - trayRefLum) <= 3;
                        }
                        if (!ok2) {
                            break;
                        }
                    }
                }
                exactBotY = lastBothNavyY;
                res.navCardBottomY = exactBotY;

                if (exactBotY >= 286 + yShift || (dividerY >= 200 + yShift && exactBotY - dividerY >= 52)) {
                    int candLaneTop = (dividerY >= 200 + yShift && exactBotY - dividerY >= 52 && exactBotY - dividerY <= 92)
                                      ? (dividerY + 2)
                                      : (exactBotY - 78);
                    Pixel trayL = getPx(rgba, width, 200, std::min(height - 2, candLaneTop + 26));
                    Pixel trayR = getPx(rgba, width, 760, std::min(height - 2, candLaneTop + 26));
                    if (isDarkNavyCard(trayL) && isDarkNavyCard(trayR) &&
                        lumOf(trayL) <= headerRefLum + 3 && lumOf(trayR) <= headerRefLum + 3) {
                        res.cardHasLaneCompartment = true;
                        res.navLaneTopY = candLaneTop;
                        res.navHeaderBottomY = candLaneTop - 4;
                    }
                }
                if (!res.cardHasLaneCompartment) {
                    res.navLaneTopY = 0;
                    res.navHeaderBottomY = exactBotY;
                }
            } else {
                res.navCardBottomY = turnCardBottomY;
                res.cardHasLaneCompartment = (turnCardBottomY >= 282 + yShift);
                res.navHeaderBottomY = res.cardHasLaneCompartment ? (turnCardBottomY - 82) : turnCardBottomY;
            }

            res.speedBallOverspeed = detectAmapSpeedometerBallOverspeed(rgba, width, height, res.mode, false);
            if (!skipVisualSpeed) {
                res.visualSpeedKmh = readAmapNavSpeedometerBall(rgba, width, height, res.mode, navTopButtonsOpen, false);
            }
            if (!res.turnCardTransitioning) {
                res.turnDistanceMeters = readTurnCardDistanceMeters(rgba, width, height, res.mode, navTopButtonsOpen);
                if (res.cardHasLaneCompartment && res.navLaneTopY > 0) {
                    extractTurnCardLaneBar(rgba, width, height, res.mode, res.theme, res.navLaneTopY, res.navCardBottomY, res.laneBar);
                }
                if (!res.laneBar.active) {
                    extractJunctionDetailCard(rgba, width, height, res.mode, navTopButtonsOpen, res.junctionDetail);
                    if (res.junctionDetail.active) {
                        // Find the exact bottom row of the dark navy header above the 2D/3D junction illustration:
                        //   - Compact 1-line junction header (`094106/f0038`): dark header `144..228`, green illustration `231..600`!
                        //   - Standard 2-line 3D highway junction header (`000500/f05538`): dark header `20..202`, blue sky `205..`!
                        int juncHdrBotY = res.navHeaderBottomY;
                        for (int jy = res.navCardTopY + 72; jy <= std::min(height - 4, res.navHeaderBottomY); jy += 2) {
                            Pixel pR = getPx(rgba, width, 752, jy);
                            bool darkRow = isDarkNavyCard(pR) && lumOf(pR) <= headerRefLum + 6;
                            if (!darkRow) {
                                juncHdrBotY = jy - 2;
                                break;
                            }
                        }
                        res.navHeaderBottomY = std::min(res.navHeaderBottomY, std::max(res.navCardTopY + 78, juncHdrBotY));
                    }
                }
            } else if (navTopButtonsOpen) {
                int dTest = readTurnCardDistanceMeters(rgba, width, height, res.mode, navTopButtonsOpen);
                if (dTest >= 0) {
                    res.turnDistanceMeters = dTest;
                    extractJunctionDetailCard(rgba, width, height, res.mode, navTopButtonsOpen, res.junctionDetail);
                }
            }
            effectiveCardMaskBottomY = res.junctionDetail.active ? std::max(res.navCardBottomY, 610) : res.navCardBottomY;
        } else if (res.mode == SceneMode::AmapNavigating) {
            // Adaptive 12.3" (`x ~ 132..674, yTop = 14 / 120`) + Daytime Pearl-White (`lightCard`) Fullscreen Turn Card Pipeline!
            int cardTopY = (smeta.turnCardTopY > 0) ? smeta.turnCardTopY : (navTopButtonsOpen ? (res.isCompact123Layout ? 120 : 144) : (res.isCompact123Layout ? 14 : 20));
            res.navCardTopY = cardTopY;

            int yPad1 = cardTopY + 12;
            int yPad2 = cardTopY + 16;
            int refCardR = 29, refCardG = 39, refCardB = 55;
            bool foundRef = false;
            const bool lightCard = smeta.turnCardDarkInk;
            for (int cx : {420, 560, 640, 300, 740}) {
                Pixel pr = getPx(rgba, width, cx, yPad1);
                bool okRef = lightCard ? isLightTurnCard(pr) : (isDarkNavyCard(pr) && pr.r <= 44);
                if (okRef) {
                    refCardR = pr.r; refCardG = pr.g; refCardB = pr.b;
                    foundRef = true;
                    break;
                }
            }
            int bestS = -1, bestE = -1;
            if (foundRef) {
                int refLum = lumOf(Pixel{(uint8_t)refCardR, (uint8_t)refCardG, (uint8_t)refCardB, 255});
                auto isPadOrTip = [&](Pixel q) {
                    if (lightCard) {
                        return isLightTurnCard(q) && std::abs(lumOf(q) - refLum) <= 22;
                    }
                    if (isDarkNavyCard(q) &&
                        std::abs((int)q.r - refCardR) <= 13 &&
                        std::abs((int)q.g - refCardG) <= 13 &&
                        std::abs((int)q.b - refCardB) <= 15) {
                        return true;
                    }
                    int sat = std::max({q.r, q.g, q.b}) - std::min({q.r, q.g, q.b});
                    return lumOf(q) >= 180 && sat <= 18;
                };
                int curS = -1, curLast = -1, gap = 0;
                for (int x = 118; x <= 812; ++x) {
                    bool ok = (x <= 804) &&
                              isPadOrTip(getPx(rgba, width, x, yPad1)) &&
                              isPadOrTip(getPx(rgba, width, x, yPad2));
                    if (ok) {
                        if (curS < 0) curS = x;
                        curLast = x;
                        gap = 0;
                    } else if (curS >= 0) {
                        if (++gap >= 8 || x > 804) {
                            if (curLast - curS > bestE - bestS) { bestS = curS; bestE = curLast; }
                            curS = -1;
                            gap = 0;
                        }
                    }
                }
                if (curS >= 0 && curLast - curS > bestE - bestS) { bestS = curS; bestE = curLast; }
            }
            res.turnCardTransitioning = (!foundRef || bestS < 0 || bestS > 215 || bestE < 610 || (bestE - bestS) < 460);
            if (!res.turnCardTransitioning) {
                res.navCardLeftX = bestS;
                res.navCardRightX = bestE;
                res.isCompact123Layout = res.isCompact123Layout || (bestE <= 715);
            } else {
                res.navCardLeftX = (smeta.turnCardLeftX > 0) ? smeta.turnCardLeftX : (res.isCompact123Layout ? 132 : 160);
                res.navCardRightX = (smeta.turnCardRightX > 0) ? smeta.turnCardRightX : (res.isCompact123Layout ? 674 : 804);
            }

            int headerRefLum = lumOf(Pixel{(uint8_t)refCardR, (uint8_t)refCardG, (uint8_t)refCardB, 255});
            int exactBotY = std::max(cardTopY + (res.isCompact123Layout ? 148 : 162), turnCardBottomY);
            if (!res.turnCardTransitioning) {
                int leftG1 = std::clamp(res.navCardLeftX + 14, 122, width - 1);
                int leftG2 = std::clamp(res.navCardLeftX + 34, 122, width - 1);
                int rightG = std::clamp(res.navCardRightX - 22, leftG2 + 100, width - 1);
                int scanStartY = cardTopY + (res.isCompact123Layout ? 140 : 156);
                int lastBothY = scanStartY;
                int dividerY = 0;
                int trayRefLum = -1;
                auto isCardBgPx = [&](Pixel a) -> bool {
                    if (lightCard) {
                        return isLightTurnCard(a) && std::abs(lumOf(a) - headerRefLum) <= 24;
                    }
                    return isDarkNavyCard(a) && a.r <= 44 && lumOf(a) <= headerRefLum + 4;
                };
                auto pickLeftGutterPx = [&](int yy) -> Pixel {
                    Pixel a = getPx(rgba, width, leftG1, yy);
                    if (isCardBgPx(a)) return a;
                    Pixel b = getPx(rgba, width, leftG2, yy);
                    if (isCardBgPx(b)) return b;
                    return b;
                };
                int divMinY = cardTopY + (res.isCompact123Layout ? 158 : 196);
                int divMaxY = cardTopY + (res.isCompact123Layout ? 236 : 264);
                for (int y = scanStartY; y <= std::min(height - 4, cardTopY + 340); y += 2) {
                    Pixel pL = pickLeftGutterPx(y);
                    Pixel pR = getPx(rgba, width, rightG, y);
                    int lL = lumOf(pL), lR = lumOf(pR);
                    if (!lightCard && y >= divMinY && y <= divMaxY) {
                        Pixel pLBelow = pickLeftGutterPx(std::min(height - 2, y + 12));
                        Pixel pRBelow = getPx(rgba, width, rightG, std::min(height - 2, y + 12));
                        bool belowIsDarkerTray = isDarkNavyCard(pLBelow) && isDarkNavyCard(pRBelow) &&
                                                 std::abs(lumOf(pLBelow) - lumOf(pRBelow)) <= 3 &&
                                                 lumOf(pLBelow) <= headerRefLum + 2 && lumOf(pRBelow) <= headerRefLum + 2 &&
                                                 (lumOf(pLBelow) < headerRefLum || std::abs(lL - lumOf(pLBelow)) >= 1 ||
                                                  std::abs((int)pL.b - (int)pLBelow.b) >= 2);
                        Pixel pLm1 = pickLeftGutterPx(y - 1);
                        Pixel pRm1 = getPx(rgba, width, rightG, y - 1);
                        int lLm1 = lumOf(pLm1), lRm1 = lumOf(pRm1);
                        bool isOddDivRow = (std::abs(lLm1 - lRm1) <= 6) && (lLm1 >= headerRefLum + 8 && lLm1 <= 115);
                        bool isDivRow = ((std::abs(lL - lR) <= 6) &&
                                         ((lL <= std::max(3, headerRefLum - 2)) || (lL >= headerRefLum + 4 && lL <= 95) ||
                                          (std::abs(lL - lumOf(pLBelow)) >= 1 && belowIsDarkerTray))) ||
                                        isOddDivRow;
                        if (isDivRow && belowIsDarkerTray && dividerY == 0) {
                            dividerY = isOddDivRow ? (y - 1) : y;
                            trayRefLum = (lumOf(pLBelow) + lumOf(pRBelow)) / 2;
                        }
                        if (isDivRow && belowIsDarkerTray) {
                            lastBothY = y;
                            continue;
                        }
                    }
                    if (dividerY > 0 && y > dividerY + 84) break;
                    bool okL = isCardBgPx(pL);
                    bool okR = isCardBgPx(pR);
                    if (!lightCard && dividerY > 0 && y >= dividerY + 8 && trayRefLum >= 0) {
                        okL = okL && std::abs(lL - trayRefLum) <= 3;
                        okR = okR && std::abs(lR - trayRefLum) <= 3 && std::abs(lL - lR) <= 4;
                    }
                    if (okL && okR) {
                        lastBothY = y;
                    } else if (y >= scanStartY + 4) {
                        Pixel pL2 = pickLeftGutterPx(std::min(height - 2, y + 6));
                        Pixel pR2 = getPx(rgba, width, rightG, std::min(height - 2, y + 6));
                        bool ok2 = isCardBgPx(pL2) && isCardBgPx(pR2);
                        if (!lightCard && dividerY > 0 && y >= dividerY + 8 && trayRefLum >= 0) {
                            ok2 = ok2 && std::abs(lumOf(pL2) - trayRefLum) <= 3 && std::abs(lumOf(pR2) - trayRefLum) <= 3;
                        }
                        if (!ok2) break;
                    }
                }
                exactBotY = lastBothY;
                res.navCardBottomY = exactBotY;

                int minLaneBotY = cardTopY + (res.isCompact123Layout ? 216 : 266);
                int defaultLaneH = res.isCompact123Layout ? 68 : 78;
                if (exactBotY >= minLaneBotY) {
                    int candLaneTop = (dividerY >= divMinY && exactBotY - dividerY >= 52 && exactBotY - dividerY <= 92)
                                      ? (dividerY + 2)
                                      : (exactBotY - defaultLaneH);
                    Pixel trayL = getPx(rgba, width, leftG2, std::min(height - 2, candLaneTop + 22));
                    Pixel trayR = getPx(rgba, width, rightG, std::min(height - 2, candLaneTop + 22));
                    if (isCardBgPx(trayL) && isCardBgPx(trayR)) {
                        res.cardHasLaneCompartment = true;
                        res.navLaneTopY = candLaneTop;
                        res.navHeaderBottomY = candLaneTop - 4;
                    }
                }
                if (!res.cardHasLaneCompartment) {
                    res.navLaneTopY = 0;
                    res.navHeaderBottomY = exactBotY;
                }
            } else {
                res.navCardBottomY = turnCardBottomY;
                res.cardHasLaneCompartment = (turnCardBottomY >= cardTopY + (res.isCompact123Layout ? 216 : 262));
                res.navHeaderBottomY = res.cardHasLaneCompartment ? (turnCardBottomY - (res.isCompact123Layout ? 70 : 82)) : turnCardBottomY;
            }

            res.speedBallOverspeed = detectAmapSpeedometerBallOverspeed(rgba, width, height, res.mode, res.isCompact123Layout);
            if (!skipVisualSpeed) {
                res.visualSpeedKmh = readAmapNavSpeedometerBall(rgba, width, height, res.mode, navTopButtonsOpen, res.isCompact123Layout);
            }
            if (!res.turnCardTransitioning) {
                res.turnDistanceMeters = readTurnCardDistanceMeters(rgba, width, height, res.mode, navTopButtonsOpen,
                                                                    res.navCardTopY, res.navCardLeftX, res.navCardRightX,
                                                                    res.navCardDarkInk, res.isCompact123Layout, false);
                if (res.cardHasLaneCompartment && res.navLaneTopY > 0) {
                    extractTurnCardLaneBar(rgba, width, height, res.mode, res.theme,
                                           res.navLaneTopY, res.navCardBottomY, res.laneBar,
                                           res.navCardLeftX, res.navCardRightX, res.navCardDarkInk);
                }
                if (!res.laneBar.active) {
                    extractJunctionDetailCard(rgba, width, height, res.mode, navTopButtonsOpen, res.junctionDetail,
                                              res.isCompact123Layout, res.navCardLeftX, res.navCardRightX, res.navCardTopY);
                }
            } else if (navTopButtonsOpen) {
                int dTest = readTurnCardDistanceMeters(rgba, width, height, res.mode, navTopButtonsOpen,
                                                       res.navCardTopY, res.navCardLeftX, res.navCardRightX,
                                                       res.navCardDarkInk, res.isCompact123Layout, false);
                if (dTest >= 0) {
                    res.turnDistanceMeters = dTest;
                    extractJunctionDetailCard(rgba, width, height, res.mode, navTopButtonsOpen, res.junctionDetail,
                                              res.isCompact123Layout, res.navCardLeftX, res.navCardRightX, res.navCardTopY);
                }
            }
            effectiveCardMaskBottomY = res.junctionDetail.active ? std::max(res.navCardBottomY, 610) : res.navCardBottomY;
        }

        // Stage 3 & 4: Fixed Interval/Road-Limit Slots + Masked Open 3D Map Detections (with Day/Night `res.theme`!)
        detectSpeedLimitAlerts(rgba, width, height, res.mode, effectiveCardMaskBottomY,
                               res.speedLimit, res.intervalSpeed, res.roadLimitKmh,
                               res.isCompact123Layout, res.isSplitScreenNav, res.splitMapMaxX,
                               navTopButtonsOpen);
        detectTrafficLights(rgba, width, height, res.mode, res.theme, effectiveCardMaskBottomY,
                            res.intervalSpeed.active, res.lights, res.lightGroups,
                            res.isCompact123Layout, res.isSplitScreenNav, res.splitMapMaxX);

        // Cleanly classify `"正在加载..."` route-recalc overlay ONLY when no settled turn card is present!
        // Note: when `skipVisualSpeed` is true (`extSpeed >= 0`), `res.visualSpeedKmh` was not evaluated (`-1`),
        // so check `readAmapNavSpeedometerBall` on demand before ever demoting an active `navTopButtonsOpen` frame!
        if (res.mode == SceneMode::AmapNavigating && !res.isSplitScreenNav && navTopButtonsOpen &&
            (res.turnCardTransitioning || !res.isCompact123Layout) &&
            res.turnDistanceMeters < 0 && res.lights.empty()) {
            int checkBallSpd = skipVisualSpeed
                ? readAmapNavSpeedometerBall(rgba, width, height, res.mode, navTopButtonsOpen, res.isCompact123Layout)
                : res.visualSpeedKmh;
            if (checkBallSpd < 0) {
                res.mode = SceneMode::AmapIdleOrOverview;
                return res;
            }
        }
    }

    auto t1 = std::chrono::steady_clock::now();
    res.elapsedMicros = std::chrono::duration<double, std::micro>(t1 - t0).count();
    return res;
}

} // namespace amap_hud
