#pragma once
// Multi-Intersection Spatial-Temporal State Machine, 1Hz countdown dead-reckoning,
// live SOME/IP speed fusion, +10% camera overspeed HUD flash, +20% ambient red alert, and anti-flicker HUD tracker.

#include "amap_vision.h"
#include <cstdint>
#include <vector>

namespace amap_hud {

struct HudDisplayState {
    bool visible = false;
    SceneMode mode = SceneMode::NotAmap;
    std::vector<TrafficLightPhase> lights;
    SpeedLimitAlert speedLimit;
    IntervalSpeedStatus intervalSpeed; // Continuous `区间测速` capsule (`avgSpeedKmh` + `remainingMeters`), coexists with point camera!
    int roadLimitKmh = 0;
    int currentSpeedKmh = -1;     // Live vehicle speed (BMW SOME/IP `statusCarSpeed2` primary, Amap ball fallback)
    int turnDistanceMeters = -1;  // Live maneuver distance in meters (`0..29999`, `-1` when unavailable)
    int engineRpm = -1;           // Live BMW SOME/IP engine speed in RPM (< 0 when unavailable)
    char gearText[8] = {};        // Live BMW SOME/IP transmission gear label ("P","R","N","D","D1".."D8","S1".."S8","M1".."M8")
    int throttlePct = -1;         // Live BMW SOME/IP accelerator pedal opening 0..100% (< 0 when unavailable)
    int brakePct = -1;            // Deprecated/unused brake effort column (replaced by crisp red `autoHoldActive` badge)
    bool autoHoldActive = false;  // True ONLY when BMW `StandStillFunction.statusAutoH` is actively holding the vehicle (`AUTOH_AKTIVIERT_UND_HAELT_FAHRZEUG`)!
    int oilTempC = -999;          // Live BMW SOME/IP engine oil temperature in °C (<-100 when unavailable)
    int coolantTempC = -999;      // Live BMW SOME/IP engine coolant temperature in °C (<-100 when unavailable)
    int latAccelMg = -9999;       // Live BMW SOME/IP lateral acceleration in milli-G (`+Right / -Left`, <= -9000 when unavailable)
    int lonAccelMg = -9999;       // Live BMW SOME/IP longitudinal acceleration in milli-G (`+Accel / -Brake`, <= -9000 when unavailable)
    bool speedBallOverspeed = false; // True when Amap's fixed `(904, 96)` speedometer ball turns red -> steady red cap above HUD speed!
    bool overspeedCamera = false;  // True ONLY when approaching a camera within `<= 400m` (or interval zone) AND overspeeding (> +10% buffer)!
    bool overspeedAmbient = false; // True ONLY when overspeeding by > +20% (`speed > limit * 1.20`) -> triggers red cabin ambient light strip!
    float flashPulse = 0.0f;      // 0.0 .. 1.0 smooth breathing red pulse (~2.6 Hz) when `overspeedCamera` is true
    LaneBarResult laneBar;
    JunctionDetailResult junctionDetail; // Reserved slot for future enlarged intersection view
};

class HudTemporalTracker {
public:
    // `timestampMs` is monotonic capture timestamp in milliseconds.
    // `externalCarSpeedKmh` is live BMW SOME/IP speed if fresh (< 0 if not yet received).
    HudDisplayState update(const FramePerception& raw, int64_t timestampMs, int externalCarSpeedKmh = -1, bool isNewFrame = true);
    void reset();

private:
    struct TrackedPhase {
        LightColor color = LightColor::None;
        ArrowDir dir = ArrowDir::Straight;
        float dirScores[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        ArrowDir pendingDir = ArrowDir::Straight;
        int pendingDirStreak = 0;
        int baseSeconds = -1;
        int64_t baseTimeMs = 0;
        int lastDisplayedSec = -1;
        int pendingJumpSec = -1;
        int pendingJumpStreak = 0;
        int driftStreak = 0;
        int64_t lastSeenMs = 0;
        int confirmCount = 0;
        int lastCx = 0;
        int lastCy = 0;
        bool hasArrowCapsule = true;
    };

    struct IntersectionTrack {
        int id = 0;
        int anchorX = 0;
        int anchorY = 0;
        int smoothedAnchorY = 0;
        int avgCy = 0;
        int pillMidX = 0;
        int routeDistX = 0;
        bool matchedPole = false;
        bool isArrowCapsule = false;
        int64_t firstSeenMs = 0;
        int64_t lastSeenMs = 0;
        int lastTurnDistM = -1;
        double occludedMovedM = 0.0;
        int confirmFrames = 0;
        std::vector<TrackedPhase> phases;
    };

    std::vector<IntersectionTrack> tracks_;
    int nextTrackId_ = 1;
    int primaryTrackId_ = -1;
    int lastPrimaryEndAnchorY_ = -1;
    int lastPrimaryEndAvgCy_ = -1;
    int lastPrimaryEndPillX_ = -1;
    int lastPrimaryEndTurnDistM_ = -1;
    LightColor lastPrimaryEndColor_ = LightColor::None;
    ArrowDir lastPrimaryEndDir_ = ArrowDir::Straight;
    int lastPrimaryEndBaseSec_ = -1;
    int64_t lastPrimaryEndBaseMs_ = 0;
    bool lastPrimaryWasCapsule_ = false;
    int64_t lastPrimaryExpiredMs_ = -99999;

    SpeedLimitAlert lastSpeed_{};
    int64_t lastSpeedSeenMs_ = 0;
    int speedConfirmCount_ = 0;
    int pendingSpeedLimitKmh_ = 0;
    int pendingSpeedLimitStreak_ = 0;
    int pendingSpeedDistM_ = -1;
    int pendingSpeedDistStreak_ = 0;

    IntervalSpeedStatus lastInterval_{};
    int64_t lastIntervalSeenMs_ = 0;
    int lastRoadLimitKmh_ = 0;
    int64_t lastRoadLimitMs_ = 0;
    bool lastBallOverspeed_ = false;
    int64_t lastBallOverspeedMs_ = 0;

    int lastVisualSpeedKmh_ = -1;
    int64_t lastVisualSpeedMs_ = 0;
    int lastTurnDistM_ = -1;
    int64_t lastTurnDistMs_ = 0;
    int turnDistLowStreak_ = 0;
    int64_t maneuverCrossedMs_ = -99999;
    int64_t lastUpdateMs_ = 0;
    bool overspeedLatched_ = false;
    bool ambientOverspeedLatched_ = false;

    LaneBarResult lastLanes_{};
    int64_t lastLaneSeenMs_ = 0;
    int laneEmptyStreak_ = 0;

    JunctionDetailResult lastJunction_{};
    int64_t lastJunctionSeenMs_ = 0;

    SceneMode lastActiveMode_ = SceneMode::NotAmap;
    int64_t lastActiveModeMs_ = 0;
    int nonAmapFrames_ = 0;
};

} // namespace amap_hud
