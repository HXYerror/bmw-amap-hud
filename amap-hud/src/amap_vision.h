#pragma once
// Portable zero-dependency C++17 Amap CarPlay 1920x720 Vision Engine
// Designed for BMW MGU (Intel Atom A3960 x86_64) & macOS Apple Silicon development bench.
// Single-frame runtime target: < 0.3 ms on Apple Silicon (< 2.5 ms on Atom).

#include <cstdint>
#include <vector>

namespace amap_hud {

enum class SceneMode : uint8_t {
    NotAmap = 0,       // BMW menu, 360 camera, CarPlay home/music -> skip everything!
    AmapIdleOrOverview,// Amap idle home or route overview ("继续导航") -> hide floating HUD alerts
    AmapCruise,        // Amap active cruise mode ("退出巡航")
    AmapNavigating,    // Amap active route guidance (dark top-left turn card)
};

enum class MapTheme : uint8_t {
    Unknown = 0,
    Day = 1,   // Bright CarPlay frosted dock & light map sky/buttons (`dockMed >= 120 || mapP75 >= 135`)
    Night = 2, // Dark CarPlay frosted dock & dark navy map/capsules (`dockMed < 120 && mapP75 < 135`)
};

// Fixed physical ROI tiles on 1920x720 CarPlay Amap canvas (deterministic slot geometry):
struct AmapFixedLayout {
    static constexpr int kCanvasW = 1920;
    static constexpr int kCanvasH = 720;
    static constexpr int kLeftDockMaxX = 156;
    static constexpr int kRightToolbarMinX = 1790;
    static constexpr int kNavCardMinX = 160;
    static constexpr int kNavCardMaxX = 808;
    static constexpr int kNavCardTopNormalY = 20;
    static constexpr int kNavCardTopShiftedY = 144;
    static constexpr int kSpeedBallCx = 904;
    static constexpr int kSpeedBallCy = 96;
    static constexpr int kSpeedBallBoxX0 = 830;
    static constexpr int kSpeedBallBoxX1 = 998;
    static constexpr int kSpeedBallBoxY1 = 168;
    static constexpr int kIntervalBoxX0 = 836;
    static constexpr int kIntervalBoxX1 = 974;
    static constexpr int kIntervalBoxY0 = 165;
    static constexpr int kIntervalBoxY1 = 388;
    static constexpr int kBottomLeftOverlayMaxX = 622;
    static constexpr int kBottomLeftOverlayMinY = 458;
    static constexpr int kBottomRoadBarMinY = 634;
};

enum class LightColor : uint8_t {
    None = 0,
    Red = 1,
    Yellow = 2,
    Green = 3,
};

enum class ArrowDir : uint8_t {
    Straight = 0, // Up arrow (`↑`)
    Left = 1,     // Left arrow (`←`)
    Right = 2,    // Right arrow (`→`)
    UTurn = 3,    // U-Turn arrow (`↩`)
    Circle = 4,   // Full-phase round light / standalone circular countdown bubble (`🔴 23`, `(62)`, `(13)`)
};

struct TrafficLightPhase {
    LightColor color = LightColor::None;
    ArrowDir dir = ArrowDir::Straight;
    int seconds = -1; // 0..199 (-1 if bulb-only with no readable countdown)
    int cx = 0;       // Center X on 1920x720 frame
    int cy = 0;       // Center Y on 1920x720 frame
    bool hasArrowCapsule = false;
    bool coasting = false;    // True when occluded and coasting via 1Hz dead-reckoning
    float dirConfidence = 1.0f; // 0.0..1.0 arrow template confidence (1.0 = crisp unoccluded arrow)
};

struct SpeedLimitAlert {
    bool active = false;
    int limitKmh = 0;       // e.g. 40, 50, 60, 80, 100, 120
    int distanceMeters = -1;// e.g. 385, 175 (-1 if interval zone endpoint or road limit only)
    bool isIntervalZone = false;
    int cx = 0, cy = 0;
};

// Continuous vertical Interval Average-Speed Capsule (`区间车速` + `剩余公里/剩余米`) rendered directly below `(904, 96)` speedometer ball!
// Kept as an independent slot so it NEVER gets shadowed by a point camera (`(120)(压线) 385米`)!
struct IntervalSpeedStatus {
    bool active = false;
    bool isOverspeedRed = false; // True when Amap turns the vertical interval capsule solid crimson (`83 区间车速 / 981 剩余米`)
    int limitKmh = 0;            // Zone speed limit (`120`, `100`, `80` from road limit / gate)
    int avgSpeedKmh = -1;        // Real-time interval average speed (`117`, `83` km/h)
    int remainingMeters = -1;    // Remaining distance in meters (`7800` for `7.8公里`, `981` for `981米`)
};

struct LaneItem {
    ArrowDir primary = ArrowDir::Straight;
    bool active = false; // Highlighted white (recommended) vs dark gray
};

struct LaneBarResult {
    bool active = false;
    std::vector<LaneItem> lanes;
    // Pre-matted RGBA crop (pure #000000 transparent background for HUD slot 0x323)
    int cropW = 0;
    int cropH = 0;
    std::vector<uint8_t> hudRgba;
};

// Reserved slot for future enlarged intersection / junction detail view (高德路口放大详细图)
struct JunctionDetailResult {
    bool active = false;
    int cropW = 0;
    int cropH = 0;
    std::vector<uint8_t> hudRgba;
};

struct IntersectionLightGroup {
    int anchorX = 0;       // Road-surface pole X (or capsule center X if no pole line matched)
    int anchorY = 0;       // Road-surface pole Y (larger Y = closer to our car on 3D perspective road!)
    int avgCy = 0;         // Floating callout vertical center Y on 1920x720 frame
    int pillMidX = 0;      // Floating callout horizontal center X on 1920x720 frame
    int routeDistX = 0;    // Horizontal distance from active 3D green navigation route (`0` if Cruise/unknown)
    bool matchedPole = false;
    bool isArrowCapsule = false;
    std::vector<TrafficLightPhase> phases; // Left-to-right phases for this specific intersection
};

struct FramePerception {
    SceneMode mode = SceneMode::NotAmap;
    MapTheme theme = MapTheme::Unknown;              // Deterministic Day vs Night visual theme for dual-branch segmentation!
    int inputWidth = 1920;                           // Detected raw CID frame width before canonical normalization (`1920`, `1440`, `1280`, `2880`, ...)
    int inputHeight = 720;                           // Detected raw CID frame height before canonical normalization (`720`, `540`, `480`, `960`, ...)
    bool rightHandDock = false;                      // True when CarPlay dock is on the right edge (`x >= width - 156`) instead of left!
    std::vector<TrafficLightPhase> lights;           // Primary nearest intersection lights (backward-compatible)
    std::vector<IntersectionLightGroup> lightGroups; // ALL valid candidate intersections sorted nearest-first for spatial-temporal tracking!
    SpeedLimitAlert speedLimit;
    IntervalSpeedStatus intervalSpeed;     // Continuous vertical `区间测速` capsule (`117 km/h · 7.8 km`), coexists with point `speedLimit`!
    int roadLimitKmh = 0;                  // Bottom road-name pill static speed limit (e.g. "(80) 主干快速路"), 0 if none
    int visualSpeedKmh = -1;               // Amap speedometer ball reading (0..240 km/h) when visible, -1 if unavailable
    bool speedBallOverspeed = false;       // True when Amap's fixed `(904, 96)` speedometer ball turns crimson-red on road/camera overspeed!
    int turnDistanceMeters = -1;           // Top-left turn-card distance to next maneuver in meters (`0..29999`, `-1` if transitioning/unavailable)
    bool turnCardTransitioning = false;    // True when Amap turn card is mid-slide / mid-animation (freeze previous settled card + lanes!)
    bool cardHasLaneCompartment = false;   // True when turn card height includes bottom multi-lane row (`turnCardBottomY >= 268 + yShift`)
    int navCardTopY = 0;                   // Exact top Y of top-left turn card (`20` normal, `144` when top buttons open)
    int navHeaderBottomY = 0;              // Exact bottom Y of turn header BEFORE lane divider / junction seam (`~208` 1-line, `~260` 2-line)
    int navLaneTopY = 0;                   // Exact top Y of lane compartment (`0` when no lane compartment)
    int navCardBottomY = 0;                // Exact bottom Y of entire turn card (`~208..358` or `~440` when shifted)
    int navCardLeftX = 0;                  // Exact left X of active turn card (`160` on 10.25", `~132` on 12.3", `~1324`/`1202` on split-screen)
    int navCardRightX = 0;                 // Exact right X of active turn card (`804` on 10.25", `~674` on 12.3", `~1902` on split-screen)
    bool navCardDarkInk = false;           // True when turn card uses bright/light daytime background with dark glyphs
    bool isSplitScreenLayout = false;      // Stage 0 Router: True whenever CarPlay Split-Screen Dashboard layout (3-tile T-junction) is active!
    bool isSplitScreenNav = false;         // True when CarPlay split-screen dashboard has an active right-upper navigation turn card
    bool isCompact123Layout = false;       // True when 12.3" (6GT/5er/G08/X5) CarPlay DPI layout is detected (narrower left dock & card)
    int splitMapMaxX = 0;                  // In split-screen mode, right edge of left map pane (`~1308` on 12.3", `~1185` on 10.25")
    LaneBarResult laneBar;
    JunctionDetailResult junctionDetail;
    double elapsedMicros = 0.0;
};

class AmapVisionDetector {
public:
    // Match raw headerless `winston-grabber` byte size (`w * h * {3, 4}`) to known BMW CID resolutions
    // (`1920x720`, `1440x540`, `1280x480`, `1600x600`, `2560x960`, `2880x960`, `1920x1080`, `1280x720`, `800x480`).
    static bool inferRawFrameDimensions(uint64_t byteSize, int& outWidth, int& outHeight, int& outBpp);

    // Fast fixed-point bilinear normalization of any non-1920x720 RGBA frame onto canonical 1920x720 RGBA canvas.
    // Note: 1920x720 frames bypass this completely on the zero-copy fast path!
    static void normalizeRgbaTo1920x720(const uint8_t* srcRgba, int srcW, int srcH, std::vector<uint8_t>& outRgba1920);

    // Detect right-hand CarPlay dock (`x >= 1764` on canonical 1920x720) and translate Amap UI slots into canonical left-dock layout.
    static bool detectRightHandCarPlayDock(const uint8_t* rgba1920);
    static void remapRightDockToCanonical(const uint8_t* srcRgba1920, std::vector<uint8_t>& outRgba1920);

    // Stage 0 Router: Distinguish CarPlay Split-Screen Dashboard vs Fullscreen BEFORE any scene/card/map detection!
    // Populates exact 3-tile split coordinates (`mapX0..mapX1`, `topCardX0..topCardX1, y=18..354`, discarding bottom-right lyrics `y>=367`)
    // when true; returns false with ZERO side effects on Fullscreen frames!
    struct SplitDashboardTiles {
        bool isCompact123 = false;
        int mapX0 = 156;
        int mapX1 = 1185;
        int topCardX0 = 1200;
        int topCardX1 = 1902;
        int topCardY0 = 18;
        int topCardY1 = 354;
        int musicDiscardMinY = 362;
    };
    static bool detectCarPlaySplitDashboardLayout(const uint8_t* rgba1920, SplitDashboardTiles& outTiles);

    // Analyze a 4-byte-per-pixel RGBA frame of ANY supported resolution (stride = width * 4).
    // Native `1920x720` runs zero-copy with 0% change; other resolutions auto-normalize to `1920x720`.
    // Set `skipVisualSpeed` = true when live BMW SOME/IP speed is already connected to save CPU!
    FramePerception analyzeRGBA(const uint8_t* rgba, int width, int height, bool skipVisualSpeed = false) const;
};

} // namespace amap_hud
