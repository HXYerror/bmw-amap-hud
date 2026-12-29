#include "hud_tracker.h"
#include <algorithm>
#include <cmath>

namespace amap_hud {

void HudTemporalTracker::reset() {
    tracks_.clear();
    primaryTrackId_ = -1;
    lastPrimaryEndAnchorY_ = -1;
    lastPrimaryEndAvgCy_ = -1;
    lastPrimaryEndPillX_ = -1;
    lastPrimaryEndTurnDistM_ = -1;
    lastPrimaryEndColor_ = LightColor::None;
    lastPrimaryEndDir_ = ArrowDir::Straight;
    lastPrimaryEndBaseSec_ = -1;
    lastPrimaryEndBaseMs_ = 0;
    lastPrimaryWasCapsule_ = false;
    lastPrimaryExpiredMs_ = -99999;
    lastSpeed_ = {};
    lastSpeedSeenMs_ = 0;
    speedConfirmCount_ = 0;
    pendingSpeedLimitKmh_ = 0;
    pendingSpeedLimitStreak_ = 0;
    pendingSpeedDistM_ = -1;
    pendingSpeedDistStreak_ = 0;
    lastInterval_ = {};
    lastIntervalSeenMs_ = 0;
    lastRoadLimitKmh_ = 0;
    lastRoadLimitMs_ = 0;
    lastBallOverspeed_ = false;
    lastBallOverspeedMs_ = 0;
    lastVisualSpeedKmh_ = -1;
    lastVisualSpeedMs_ = 0;
    lastTurnDistM_ = -1;
    lastTurnDistMs_ = 0;
    turnDistLowStreak_ = 0;
    maneuverCrossedMs_ = -99999;
    lastUpdateMs_ = 0;
    overspeedLatched_ = false;
    ambientOverspeedLatched_ = false;
    lastLanes_ = {};
    lastLaneSeenMs_ = 0;
    laneEmptyStreak_ = 0;
    lastJunction_ = {};
    lastJunctionSeenMs_ = 0;
    lastActiveMode_ = SceneMode::NotAmap;
    lastActiveModeMs_ = 0;
    nonAmapFrames_ = 0;
}

HudDisplayState HudTemporalTracker::update(const FramePerception& raw, int64_t timestampMs, int externalCarSpeedKmh, bool isNewFrame) {
    HudDisplayState out;
    out.mode = raw.mode;

    double dtSec = 0.0;
    if (lastUpdateMs_ > 0 && timestampMs > lastUpdateMs_ && (timestampMs - lastUpdateMs_) <= 3000) {
        dtSec = (double)(timestampMs - lastUpdateMs_) / 1000.0;
    }
    lastUpdateMs_ = timestampMs;

    // Resolve live vehicle speed upfront so intersection-passing & scene-drop checks can use it
    if (isNewFrame && raw.visualSpeedKmh >= 0) {
        lastVisualSpeedKmh_ = raw.visualSpeedKmh;
        lastVisualSpeedMs_ = timestampMs;
    }
    int resolvedSpeed = -1;
    if (externalCarSpeedKmh >= 0) {
        resolvedSpeed = externalCarSpeedKmh;
    } else if (lastVisualSpeedKmh_ >= 0 && (timestampMs - lastVisualSpeedMs_) <= 2500) {
        resolvedSpeed = lastVisualSpeedKmh_;
    }
    out.currentSpeedKmh = resolvedSpeed;

    // Track Amap top-left turn-card maneuver distance (`XX 米` / `X.X 公里`) for hard stop-line linkage:
    //   1) `maneuverJustCrossed`: When approaching the maneuver intersection (`lastTurnDistM_ <= 70m` confirmed or at `<= 25m`)
    //      and the turn card suddenly jumps upward (`raw.turnDistanceMeters >= lastTurnDistM_ + 45`), Amap has switched to the
    //      NEXT maneuver right as we crossed the stop-line!
    //   2) Also track `occludedMovedM` on every unseen track (`+= v * dt`) so occluded lights before the intersection can safely
    //      survive up to `15s` as long as physical distance moved has not reached the stop-line!
    if (isNewFrame && raw.mode == SceneMode::AmapNavigating && raw.turnDistanceMeters >= 0) {
        if (lastTurnDistM_ >= 0 && (timestampMs - lastTurnDistMs_) <= 6000) {
            bool wasApproachingManeuver = (lastTurnDistM_ <= 25) || (lastTurnDistM_ <= 75 && turnDistLowStreak_ >= 2);
            if (wasApproachingManeuver && raw.turnDistanceMeters >= lastTurnDistM_ + 45) {
                maneuverCrossedMs_ = timestampMs;
            }
        }
        if (raw.turnDistanceMeters <= 75) {
            turnDistLowStreak_ = std::min(20, turnDistLowStreak_ + 1);
        } else {
            turnDistLowStreak_ = 0;
        }
        lastTurnDistM_ = raw.turnDistanceMeters;
        lastTurnDistMs_ = timestampMs;
    }
    if (lastTurnDistM_ >= 0 && (timestampMs - lastTurnDistMs_) <= 3500) {
        out.turnDistanceMeters = lastTurnDistM_;
    }
    bool maneuverJustCrossed = (timestampMs >= maneuverCrossedMs_) && ((timestampMs - maneuverCrossedMs_) <= 1800);

    if (dtSec > 0.0 && resolvedSpeed > 0) {
        double stepM = ((double)resolvedSpeed / 3.6) * dtSec;
        for (auto& trk : tracks_) {
            if (timestampMs > trk.lastSeenMs) {
                trk.occludedMovedM += stepM;
            }
        }
    }

    // Scene-drop debounce (4fps intermediate-frame shield):
    // - If Amap explicitly transitioned to `AmapIdleOrOverview` (e.g. route overview `"继续导航"` or arrived home), hide immediately!
    // - At 4fps (`250ms/frame`), if `raw.mode == SceneMode::NotAmap` for 1..2 transient frames (`<= 750ms` after active `AmapNavigating`/`AmapCruise`,
    //    UNLESS BMW native top status bar is clearly visible — i.e., `raw.elapsedMicros >= 8.0` means `bmwTopBlack` did NOT immediately reject as BMW 360/menu!),
    //   hold the active HUD state steady instead of wiping `tracks_`!
    if (raw.mode != SceneMode::AmapNavigating && raw.mode != SceneMode::AmapCruise) {
        nonAmapFrames_++;
        bool transientDrop = (raw.mode == SceneMode::NotAmap &&
                              nonAmapFrames_ <= 2 &&
                              (lastActiveMode_ == SceneMode::AmapNavigating || lastActiveMode_ == SceneMode::AmapCruise) &&
                              lastActiveModeMs_ > 0 &&
                              (timestampMs - lastActiveModeMs_) >= 60 &&
                              (timestampMs - lastActiveModeMs_) <= 780);
        if (!transientDrop) {
            reset();
            return out;
        }
        out.mode = lastActiveMode_;
    } else {
        nonAmapFrames_ = 0;
        lastActiveMode_ = raw.mode;
        lastActiveModeMs_ = timestampMs;
    }

    out.visible = true;
    if (raw.roadLimitKmh > 0) {
        lastRoadLimitKmh_ = raw.roadLimitKmh;
        lastRoadLimitMs_ = timestampMs;
        out.roadLimitKmh = raw.roadLimitKmh;
    } else if (lastRoadLimitKmh_ > 0 && (timestampMs - lastRoadLimitMs_) <= 3000) {
        out.roadLimitKmh = lastRoadLimitKmh_;
    }

    auto calcExpectedSec = [&](const TrackedPhase& p) -> int {
        if (p.baseSeconds < 0) return -1;
        if (timestampMs <= p.baseTimeMs) return p.baseSeconds;
        int elapsedSec = (int)((timestampMs - p.baseTimeMs + 250) / 1000);
        return std::max(0, p.baseSeconds - elapsedSec);
    };

    auto maxTrackCoastWindowMs = [&](const IntersectionTrack& trk) -> int64_t {
        if (trk.phases.empty()) return 0;
        const auto& p0 = trk.phases[0];

        // 0) Hard Stop-Line Linkage via Amap Top-Left Turn-Card Distance (`XX 米`):
        //    - Case A (`maneuverJustCrossed`): We were approaching the maneuver intersection (`<= 75m`) and Amap's turn card
        //      just reset/jumped upward to the NEXT road (`0..25m -> 450m`)! Any unseen track from that intersection (`lastTurnDistM <= 115m`
        //      or foreground `avgCy >= 230`) has 100% crossed the stop-line -> expire immediately (`0ms` linger!).
        //    - Case B (`out.turnDistanceMeters <= 10m`): Turn card is down to `0..10 米` right at the intersection while moving
        //      (`resolvedSpeed >= 8` or unknown) and this track is no longer visible (`unseen >= 250ms`) -> expire immediately!
        if (timestampMs > trk.lastSeenMs) {
            if (maneuverJustCrossed &&
                ((trk.lastTurnDistM >= 0 && trk.lastTurnDistM <= 115) || trk.avgCy >= 230)) {
                return 0;
            }
            if (out.turnDistanceMeters >= 0 && out.turnDistanceMeters <= 10 &&
                trk.lastTurnDistM >= 0 && trk.lastTurnDistM <= 85 &&
                (resolvedSpeed >= 8 || resolvedSpeed < 0)) {
                return 250;
            }
        }

        // 1) Stationary / creeping at intersection (`0..3 km/h`, OR `resolvedSpeed < 0` when live `turnDistanceMeters` is frozen
        //    `|out.turnDistanceMeters - trk.lastTurnDistM| <= 2` at an intersection `<= 120m`!):
        bool stationaryByTurnDist = (resolvedSpeed < 0 && out.mode == SceneMode::AmapNavigating &&
                                     out.turnDistanceMeters >= 4 && out.turnDistanceMeters <= 120 &&
                                     trk.lastTurnDistM >= 4 &&
                                     std::abs(out.turnDistanceMeters - trk.lastTurnDistM) <= 2);
        if (trk.confirmFrames >= 3 && ((resolvedSpeed >= 0 && resolvedSpeed <= 3) || stationaryByTurnDist)) {
            if (p0.color == LightColor::Red) return 90000;
            if (p0.color == LightColor::Green && (resolvedSpeed <= 2 || stationaryByTurnDist)) return 8000;
        }
        if (trk.confirmFrames < 2) return 1400;

        // 2) Stop-line crossing expiry (ONLY checked AFTER incoming `obsGroups` have refreshed any still-visible foreground tracks!):
        //    When a foreground light is NO LONGER visible (`unseenMs > 0`) AND was last seen down near the car/stop-line
        //    (`avgCy >= 420` at `> 24 km/h`, or `avgCy >= 500` at `> 11 km/h`, or `avgCy >= 520` at `>= 6 km/h`, or Cruise `avgCy >= 460`),
        //    expire within `900ms` so a passed light NEVER lingers!
        if ((trk.avgCy >= 520 && resolvedSpeed >= 6) ||
            (trk.avgCy >= 500 && resolvedSpeed > 11) ||
            (trk.avgCy >= 420 && resolvedSpeed > 24) ||
            (trk.avgCy >= 460 && resolvedSpeed < 0 && !stationaryByTurnDist)) {
            return 900;
        }

        // 2b) Off-route turn-off expiry (`s094106 f193 -> f194..196` where our car turned right at `28 km/h` and the old straight-through
        //     intersection light at `routeDistX >= 185, avgCy >= 280` vanished immediately after the turn):
        //     Expire after `1400ms` (1 coast frame max) instead of lingering `3250ms` onto the new road!
        if (trk.avgCy >= 280 && trk.routeDistX >= 185 && resolvedSpeed > 20) {
            return 1400;
        }

        // 2c) Top-edge / post-maneuver vanishing expiry (`S2#470..482` where a top-clipped light at `avgCy <= 28` rolled completely
        //     off the top edge of the screen while driving at `>= 12 km/h`, OR `S8#1004..1008` where an unaligned side-road capsule
        //     at `routeDistX >= 175` vanished while stopped/creeping):
        //     Expire within `1400ms` instead of coasting for 15 seconds when the bulb already exited the screen!
        //     (Note: For confirmed `isArrowCapsule` tracks at an active intersection `12 <= turnDistanceMeters <= 150`, allow 1..2s coast `2200ms`
        //     so a 1-frame Amap zoom/occlusion like `094036#300` or `090804#618` never blinks off!)
        if (trk.avgCy <= 28 && resolvedSpeed >= 12) {
            return 1400;
        }
        if (trk.routeDistX >= 175 && !trk.matchedPole) {
            if (trk.confirmFrames >= 3 && trk.isArrowCapsule &&
                out.turnDistanceMeters >= 11 && out.turnDistanceMeters <= 150) {
                return 2200;
            }
            return 900;
        }

        // 3) Distance-Integrated Long-Occlusion Survival (`<= 15000ms`):
        //    When a confirmed intersection light (`confirmFrames >= 3`, `avgCy < 365`, arrow capsule or on-route) is occluded by
        //    Amap bridge labels, junction zoom, or callouts BEFORE the car has physically traveled to that intersection:
        //    - Estimate conservative physical distance budget from last seen 3D perspective `avgCy` (`<180 -> 80m`, `<275 -> 52m`, `<365 -> 30m`),
        //      and cap strictly by `(lastTurnDistM - 14m)` whenever approaching a maneuver (`lastTurnDistM <= 260m`).
        //    - As long as `trk.occludedMovedM < maxMoveM` AND live `turnDistanceMeters` hasn't entered the `<= 16m` stop-line zone,
        //      safely coast up to `15000ms` (15 seconds)!
        if (trk.confirmFrames >= 3 && trk.avgCy < 365 && resolvedSpeed >= 0 &&
            (trk.isArrowCapsule || trk.routeDistX <= 110)) {
            double maxMoveM = (trk.avgCy < 180) ? 80.0 : ((trk.avgCy < 275) ? 52.0 : 30.0);
            if (trk.lastTurnDistM >= 0 && trk.lastTurnDistM <= 260) {
                maxMoveM = std::min(maxMoveM, std::max(0.0, (double)trk.lastTurnDistM - 14.0));
            }
            bool turnDistSafe = (out.turnDistanceMeters < 0) || (out.turnDistanceMeters >= 18);
            if (!maneuverJustCrossed && turnDistSafe && trk.occludedMovedM < maxMoveM) {
                return 15000;
            }
        }

        // 4) Standard moving occlusion coast window = `3250ms` (~3 seconds across bridges/popups/zoom animations)
        return 3250;
    };

    auto pruneTracks = [&]() {
        tracks_.erase(
            std::remove_if(tracks_.begin(), tracks_.end(), [&](const IntersectionTrack& trk) {
                if (trk.phases.empty()) return true;
                int64_t unseenMs = timestampMs - trk.lastSeenMs;
                if (unseenMs > maxTrackCoastWindowMs(trk)) return true;
                if (unseenMs > 0) {
                    bool anyPositive = false;
                    bool hasReadableCountdown = false;
                    for (const auto& ph : trk.phases) {
                        if (ph.baseSeconds >= 0) {
                            hasReadableCountdown = true;
                            if (calcExpectedSec(ph) > 0) anyPositive = true;
                        }
                    }
                    if (hasReadableCountdown && !anyPositive) return true;
                }
                return false;
            }),
            tracks_.end()
        );
    };

    // Build normalized list of observed intersection groups (supporting both `raw.lightGroups` and legacy `raw.lights`-only callers)
    std::vector<IntersectionLightGroup> obsGroups = raw.lightGroups;
    if (obsGroups.empty() && !raw.lights.empty()) {
        IntersectionLightGroup g;
        int sumCy = 0, sumCx = 0;
        for (const auto& l : raw.lights) { sumCy += l.cy; sumCx += l.cx; }
        g.avgCy = sumCy / (int)raw.lights.size();
        g.pillMidX = sumCx / (int)raw.lights.size();
        g.anchorX = g.pillMidX;
        g.anchorY = g.avgCy;
        g.isArrowCapsule = raw.lights[0].hasArrowCapsule;
        g.phases = raw.lights;
        obsGroups.push_back(std::move(g));
    }

    // Prune ONLY tracks that have ALREADY exceeded `maxTrackCoastWindowMs` by MORE than 1 frame (`unseenMs > maxCoast + 1100`),
    // so a foreground track at `avgCy >= 460` that WAS seen 1000ms ago (`unseenMs == 1000`) is STILL in `tracks_` during data association
    // when its next live frame arrives (`s1 f868..880`, `s3 f524..526`) — and then run strict `pruneTracks()` RIGHT AFTER association!
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(), [&](const IntersectionTrack& trk) {
            return trk.phases.empty() || (timestampMs - trk.lastSeenMs) > (maxTrackCoastWindowMs(trk) + 1200);
        }),
        tracks_.end()
    );

    // =========================================================================
    // MULTI-INTERSECTION SPATIAL-TEMPORAL DATA ASSOCIATION
    //   Matches each observed `IntersectionLightGroup` (`obsGroups[gi]`) to its true physical `IntersectionTrack`
    //   so a Near intersection (`[红直 85s] @(1273,206)`) and a Far intersection (`(绿圆 20s) @(1293,85)`)
    //   live as TWO SEPARATE tracks in `tracks_` and NEVER overwrite or ping-pong each other!
    // =========================================================================
    std::vector<bool> trackUsed(tracks_.size(), false);

    auto initTrackedPhase = [&](const TrafficLightPhase& obs, int initConfirm) -> TrackedPhase {
        TrackedPhase tp{};
        tp.color = obs.color;
        // Neutral-Circle Pie-Sweep Guard:
        //   Whenever a brand-new arrow capsule's first frame has `dirConfidence < 0.80f` (mid-sweep animation),
        //   start as neutral `ArrowDir::Circle` until a crisp `>= 0.78f` frame or 2-frame agreement arrives!
        tp.dir = (obs.hasArrowCapsule && obs.dir != ArrowDir::Circle && obs.dirConfidence < 0.80f)
                 ? ArrowDir::Circle
                 : obs.dir;
        if ((int)tp.dir < 5 && tp.dir != ArrowDir::Circle) {
            tp.dirScores[(int)tp.dir] = std::clamp(obs.dirConfidence, 0.25f, 1.0f);
        }
        tp.baseSeconds = obs.seconds;
        tp.baseTimeMs = timestampMs;
        tp.lastDisplayedSec = obs.seconds;
        tp.lastSeenMs = timestampMs;
        tp.confirmCount = initConfirm;
        tp.lastCx = obs.cx;
        tp.lastCy = obs.cy;
        tp.hasArrowCapsule = obs.hasArrowCapsule;
        return tp;
    };

    auto updateSinglePhaseInPlace = [&](IntersectionTrack& trk, TrackedPhase& prev, const TrafficLightPhase& obs) {
        int expSec = calcExpectedSec(prev);
        if (obs.color == prev.color) {
            bool secConsistent = (obs.seconds < 0) || (expSec >= 0 && std::abs(obs.seconds - expSec) <= 2);
            // 2-Frame Monotonic Birth Gate:
            //   If this track was ONLY seen on 1 single frame (`prev.confirmCount <= 1`) and frame 2 is NOT countdown-consistent
            //   (e.g. frame 1 was an edge-truncated `10` -> `100` on `s7 f365`, `11` -> `115` on `s5 f244`, or `35` -> `39` on `s7 f726`),
            //   re-anchor cleanly to frame 2 and keep `confirmFrames = 1` so the 1-frame entry glitch is NEVER displayed on HUD!
            if (!secConsistent && prev.confirmCount <= 1) {
                prev = initTrackedPhase(obs, 1);
                trk.confirmFrames = 1;
                trk.firstSeenMs = timestampMs;
                return;
            }
            if (secConsistent) {
                float wVote = std::clamp(obs.dirConfidence, 0.20f, 1.0f);
                if (obs.dir != ArrowDir::Circle && (int)obs.dir < 5 && obs.dirConfidence >= 0.78f) {
                    prev.dirScores[(int)obs.dir] += wVote;
                }
                if (prev.dir == ArrowDir::Circle && obs.dir != ArrowDir::Circle && obs.dirConfidence >= 0.82f) {
                    prev.dir = obs.dir;
                    prev.pendingDirStreak = 0;
                } else if (prev.dir == ArrowDir::Circle && obs.dir != ArrowDir::Circle && obs.dirConfidence >= 0.76f) {
                    if (prev.pendingDir == obs.dir) prev.pendingDirStreak++;
                    else { prev.pendingDir = obs.dir; prev.pendingDirStreak = 1; }
                    if (prev.pendingDirStreak >= 2) {
                        prev.dir = obs.dir;
                        prev.pendingDirStreak = 0;
                    }
                } else if (obs.dir != prev.dir && obs.dir != ArrowDir::Circle && obs.dirConfidence >= 0.70f) {
                    int curIdx = (int)prev.dir;
                    int newIdx = (int)obs.dir;
                    if (prev.pendingDir == obs.dir) prev.pendingDirStreak++;
                    else { prev.pendingDir = obs.dir; prev.pendingDirStreak = 1; }
                    bool scoreBeats = (newIdx < 5 && curIdx < 5 &&
                                       prev.dirScores[newIdx] > prev.dirScores[curIdx] + 0.6f);
                    // Also allow immediate recovery when initial frame 1 was a low-confidence pie-sweep (`dirScores[cur] < 0.82`)
                    // followed by a crisp high-confidence (`>= 0.85`) arrow or 2 consistent frames (`s7 f685->686`, `s1 f760->761`)!
                    bool earlyLowConfFix = (prev.confirmCount <= 3 && curIdx < 5 && prev.dirScores[curIdx] < 0.82f &&
                                            (obs.dirConfidence >= 0.85f || prev.pendingDirStreak >= 2)) ||
                                           (prev.confirmCount <= 1 && curIdx < 5 &&
                                            obs.dirConfidence >= 0.92f && obs.dirConfidence >= prev.dirScores[curIdx]);
                    int reqStreak = (prev.confirmCount < 4 || prev.lastCy <= 35) ? 2 : ((obs.cy >= 24 && obs.cy <= 380) ? 3 : 99);
                    // Prevent Left <-> Right horizontal arrow flip during Amap's green pie-sweep animation (`012518#188..192` `[G-L 19..15]`):
                    // once `Left` or `Right` is confirmed (`prev.dirScores[curIdx] >= 0.85f`), NEVER flip to the opposite horizontal
                    // direction (`Left <-> Right`) unless `obs.dirConfidence >= 0.90f` across `>= 4` frames!
                    bool oppositeHorizFlip = ((prev.dir == ArrowDir::Left && obs.dir == ArrowDir::Right) ||
                                              (prev.dir == ArrowDir::Right && obs.dir == ArrowDir::Left));
                    if (oppositeHorizFlip && curIdx < 5 && prev.dirScores[curIdx] >= 0.85f && obs.dirConfidence < 0.90f) {
                        reqStreak = 99;
                        earlyLowConfFix = false;
                    }
                    if ((scoreBeats && (prev.pendingDirStreak >= reqStreak || prev.confirmCount <= 1)) || earlyLowConfFix) {
                        prev.dir = obs.dir;
                        if (newIdx < 5) prev.dirScores[newIdx] = std::max(prev.dirScores[newIdx], 1.2f);
                        prev.pendingDirStreak = 0;
                    }
                } else if (!obs.hasArrowCapsule && obs.dir == ArrowDir::Circle && prev.dir != ArrowDir::Circle) {
                    // If the observation is a verified standalone circular countdown bubble (`!obs.hasArrowCapsule`, digits inside the circle)
                    // for `>= 2` consecutive frames, revert any accidental 1-frame arrow glitch (`s094106 f912` `(8)` overlapped by `'终'`) back to `Circle`,
                    // while NEVER reverting a horizontal arrow capsule (`obs.hasArrowCapsule == true`) during a mid-sweep frame!
                    if (prev.pendingDir == ArrowDir::Circle) prev.pendingDirStreak++;
                    else { prev.pendingDir = ArrowDir::Circle; prev.pendingDirStreak = 1; }
                    if (prev.pendingDirStreak >= 2 || prev.confirmCount <= 2) {
                        prev.dir = ArrowDir::Circle;
                        for (float& s : prev.dirScores) s = 0.0f;
                        prev.pendingDirStreak = 0;
                    }
                } else if (obs.dir == prev.dir) {
                    prev.pendingDirStreak = 0;
                }

                if (obs.seconds >= 0) {
                    // Self-Ticking Monotonic Local Clock Master (`confirmCount >= 3` -> locked!):
                    //   - NEVER jump UPWARD (`obs.seconds > prev.lastDisplayedSec`) on the SAME physical phase due to 1..2s Amap phase jitter (`s2 f522`, `s7 f890`),
                    //     UNLESS Amap genuinely jumped by `>= 4s` across 3 consecutive frames!
                    //   - When initializing (`confirmCount < 3`), also clamp `obs.seconds <= prev.lastDisplayedSec` if `obs.seconds == prev.lastDisplayedSec + 1`!
                    if (prev.confirmCount < 3 || prev.baseSeconds < 0) {
                        if (prev.lastDisplayedSec >= 0 && obs.seconds == prev.lastDisplayedSec + 1) {
                            prev.baseSeconds = prev.lastDisplayedSec;
                            prev.baseTimeMs = timestampMs;
                        } else {
                            prev.baseSeconds = obs.seconds;
                            prev.baseTimeMs = timestampMs;
                        }
                        prev.driftStreak = 0;
                    } else {
                        int diff = obs.seconds - expSec;
                        // Only re-sync downward if Amap genuinely leads by >= 2s for 3 consecutive frames (`diff <= -2`),
                        // NEVER tick upward by +1..+2s on an established countdown!
                        if (diff <= -2) {
                            prev.driftStreak = (prev.driftStreak < 0) ? (prev.driftStreak - 1) : -1;
                            if (prev.driftStreak <= -3) {
                                prev.baseSeconds = obs.seconds;
                                prev.baseTimeMs = timestampMs;
                                prev.driftStreak = 0;
                            }
                        } else {
                            prev.driftStreak = 0;
                        }
                    }
                }
                prev.pendingJumpSec = -1;
                prev.pendingJumpStreak = 0;
                prev.lastSeenMs = timestampMs;
                prev.lastCx = obs.cx;
                prev.lastCy = obs.cy;
                prev.hasArrowCapsule = obs.hasArrowCapsule;
                prev.confirmCount = std::min(25, prev.confirmCount + 1);
            } else {
                // Same-spot digit outlier protection (`117 -> 11 -> 114`, `109 -> 177 -> 170 -> 107`, `49 -> 4 -> 48`, `15 -> 11 -> 10` on `s2 f285`, `24 -> 27 -> 6` on `s5 f366`!):
                //   - NEVER let a single-frame or 2-frame misread overwrite a locked track (`prev.confirmCount >= 4`) in the SAME color!
                //   - NEVER accept a sudden jump at the bottom of the screen (`obs.cy >= 340`) as the car crosses the stop-line (`s5 f366`, `s7 f781`)!
                bool sameSpotHalfDigitRoll = (obs.seconds >= 0 && obs.seconds < 10 && expSec >= 15 &&
                                              std::abs(obs.cx - prev.lastCx) <= 95 && std::abs(obs.cy - prev.lastCy) <= 135);
                // Block 3-digit -> 1/2-digit truncated misreads at the same intersection (`111 -> 10 -> 107` on `f=2418` or `114 -> 11`):
                bool sameSpotTruncated3Digit = (obs.seconds >= 0 && obs.seconds < 25 && expSec >= 95 &&
                                                std::abs(obs.cx - prev.lastCx) <= 105 && std::abs(obs.cy - prev.lastCy) <= 145);
                bool abnormal17xBleed = (obs.seconds >= 165 && expSec >= 60 && expSec <= 125 &&
                                         std::abs(obs.cx - prev.lastCx) <= 95 && std::abs(obs.cy - prev.lastCy) <= 135);
                bool bottomCrossingNoise = (obs.cy >= 340 && prev.confirmCount >= 3);
                bool sameSpotUpwardGlitch = (prev.confirmCount >= 4 && obs.seconds > expSec && obs.seconds <= expSec + 8);
                bool jumpConfirmed = (!sameSpotHalfDigitRoll && !sameSpotTruncated3Digit && !abnormal17xBleed && !bottomCrossingNoise && !sameSpotUpwardGlitch &&
                                      prev.pendingJumpStreak >= 2 &&
                                      obs.seconds <= prev.pendingJumpSec &&
                                      obs.seconds >= prev.pendingJumpSec - 2);
                bool genuineNewTrackJump = (!sameSpotHalfDigitRoll && !sameSpotTruncated3Digit && !abnormal17xBleed && !bottomCrossingNoise &&
                                            prev.confirmCount <= 2 &&
                                            prev.pendingJumpStreak >= 1 &&
                                            obs.seconds <= prev.pendingJumpSec &&
                                            obs.seconds >= prev.pendingJumpSec - 2 &&
                                            std::abs(obs.seconds - expSec) <= 35);
                bool twoDigitRecovery = (!bottomCrossingNoise && prev.confirmCount <= 3 &&
                                         prev.lastDisplayedSec >= 0 && prev.lastDisplayedSec < 10 &&
                                         obs.seconds >= 15 && prev.pendingJumpStreak >= 1 &&
                                         std::abs(obs.seconds - prev.pendingJumpSec) <= 3);
                // Immediate 1/2-digit -> 3-digit prefix recovery (`f=1674 11 -> 113` where first frame(s) read truncated `11` or `10`
                // and the very next frame reads full `113`/`108` at the same spot — NEVER trigger when `prev.confirmCount >= 3` was already
                // smoothly counting down `21 -> 20 -> 19` like `S10#1199` where zebra stripe on right could mimic a 3rd digit!):
                bool threeDigitRecovery = (!bottomCrossingNoise && prev.confirmCount <= 2 &&
                                           prev.lastDisplayedSec >= 1 && prev.lastDisplayedSec <= 19 &&
                                           obs.seconds >= 100 && obs.seconds <= 199 &&
                                           std::abs(obs.cx - prev.lastCx) <= 75 && std::abs(obs.cy - prev.lastCy) <= 85 &&
                                           ((obs.seconds / 10 >= prev.lastDisplayedSec - 1 && obs.seconds / 10 <= prev.lastDisplayedSec + 1) ||
                                            (std::abs((obs.seconds % 100) - expSec) <= 2)));
                if (jumpConfirmed || genuineNewTrackJump || twoDigitRecovery || threeDigitRecovery || prev.confirmCount <= 1) {
                    prev.dir = obs.dir;
                    for (float& s : prev.dirScores) s = 0.0f;
                    if ((int)obs.dir < 5 && obs.dir != ArrowDir::Circle) {
                        prev.dirScores[(int)obs.dir] = std::clamp(obs.dirConfidence, 0.25f, 1.0f);
                    }
                    prev.baseSeconds = obs.seconds;
                    prev.baseTimeMs = timestampMs;
                    prev.lastDisplayedSec = obs.seconds;
                    prev.pendingJumpSec = -1;
                    prev.pendingJumpStreak = 0;
                    prev.pendingDirStreak = 0;
                    prev.lastSeenMs = timestampMs;
                    prev.lastCx = obs.cx;
                    prev.lastCy = obs.cy;
                    prev.hasArrowCapsule = obs.hasArrowCapsule;
                    prev.confirmCount = 2;
                } else {
                    prev.lastSeenMs = timestampMs;
                    prev.lastCx = obs.cx;
                    prev.lastCy = obs.cy;
                    if (prev.pendingJumpSec >= 0 && std::abs(obs.seconds - prev.pendingJumpSec) <= 2) {
                        prev.pendingJumpStreak++;
                    } else {
                        prev.pendingJumpSec = obs.seconds;
                        prev.pendingJumpStreak = 1;
                    }
                    prev.pendingJumpSec = obs.seconds;
                }
            }
        } else {
            // Genuine phase color transition AT THE SAME INTERSECTION (e.g. Red `1` -> Green `36`, or Green `1` -> Yellow `3` -> Red `52`)!
            ArrowDir keepDir = prev.dir;
            prev = initTrackedPhase(obs, (obs.seconds >= 10) ? 3 : 2);
            if (prev.dir == ArrowDir::Circle && obs.hasArrowCapsule && keepDir != ArrowDir::Circle) {
                prev.dir = keepDir;
                if ((int)keepDir < 5) prev.dirScores[(int)keepDir] = 0.95f;
            }
        }
    };

    for (const auto& grp : obsGroups) {
        if (grp.phases.empty()) continue;

        int bestTi = -1;
        int bestMatchScore = -999999;

        for (size_t ti = 0; ti < tracks_.size(); ++ti) {
            if (trackUsed[ti]) continue;
            const auto& trk = tracks_[ti];
            if (trk.phases.empty()) continue;

            int dxPill = std::abs(grp.pillMidX - trk.pillMidX);
            int dyCy   = std::abs(grp.avgCy - trk.avgCy);

            // Check 1: Exact countdown continuity (`|obs.sec - expSec| <= 2` in same color)
            // Note: When Amap zooms the 3D camera at an intersection (`s094106 f161..172`, `f423..424`, `f735..737`, `f976..977`),
            // the SAME intersection's callout can shift up to `180px` horizontally or `145px` vertically in 1 second while its
            // countdown ticks monotonically `33 -> 32`!
            bool countdownMatch = false;
            if (grp.phases.size() == trk.phases.size()) {
                int matchCnt = 0;
                for (size_t pi = 0; pi < grp.phases.size(); ++pi) {
                    int expS = calcExpectedSec(trk.phases[pi]);
                    if (grp.phases[pi].color == trk.phases[pi].color &&
                        ((grp.phases[pi].seconds < 0 && expS >= 0) ||
                         (grp.phases[pi].seconds >= 0 && expS >= 0 && std::abs(grp.phases[pi].seconds - expS) <= 2))) {
                        matchCnt++;
                    }
                }
                if (matchCnt == (int)grp.phases.size()) countdownMatch = true;
                // Partial multi-phase match when 1 of 2 bulbs is bottom-clipped (`s1 f834`: `G-Up:1` matches `expS=1`, while `G-L` clipped to `9` at `dxPill <= 18`!):
                else if (grp.phases.size() >= 2 && matchCnt >= 1 && dxPill <= 28 && dyCy <= 45) countdownMatch = true;
            } else if (trk.phases.size() >= 2 && grp.phases.size() == 1 && (timestampMs - trk.lastSeenMs) <= 2200) {
                for (const auto& tp : trk.phases) {
                    int expS = calcExpectedSec(tp);
                    if (tp.color == grp.phases[0].color && tp.dir == grp.phases[0].dir &&
                        expS >= 0 && std::abs(grp.phases[0].seconds - expS) <= 2) {
                        countdownMatch = true;
                        break;
                    }
                }
            }

            // Allow large horizontal callout relocation (`dxPill <= 540`) during Amap's 3D intersection zoom-in (`082838#159` `1091 -> 1533`,
            // `012053#154` `1197 -> 1672`) when the track is ALREADY confirmed (`trk.confirmFrames >= 3`), arrow capsule, AND exact `1s` countdown matches!
            int maxCdDx = (trk.confirmFrames >= 3 && grp.isArrowCapsule && trk.isArrowCapsule) ? 540 : 240;
            int maxCdDy = (trk.confirmFrames >= 3 && grp.isArrowCapsule && trk.isArrowCapsule) ? 210 : 165;
            if (countdownMatch && dxPill <= maxCdDx && dyCy <= maxCdDy) {
                int score = 2000 - dxPill - dyCy * 2;
                if (score > bestMatchScore) {
                    bestMatchScore = score;
                    bestTi = (int)ti;
                }
                continue;
            }

            // Check 2: Same physical intersection spatial match:
            int signedDyCy = grp.avgCy - trk.avgCy;
            bool validPerspectiveMotion = (signedDyCy >= -45 && signedDyCy <= (trk.avgCy >= 260 ? 130 : 75));
            bool sameSpatialSpot = (dxPill <= 125 && validPerspectiveMotion && std::abs(grp.anchorY - trk.anchorY) <= (trk.avgCy >= 260 ? 130 : 85));
            // Also match immediate intersection phase transition (`Red 2..0s -> Green >= 12s` or `Green/Yellow 2..0s -> Red >= 15s`)
            // when approaching the SAME intersection (`dxPill <= 220 && |signedDyCy| <= 135`)!
            int exp0 = calcExpectedSec(trk.phases[0]);
            bool activeIntersectionFlip = (grp.phases[0].color != trk.phases[0].color) &&
                                          (exp0 <= 4) &&
                                          ((timestampMs - trk.lastSeenMs) <= 4500) &&
                                          (dxPill <= 220 && std::abs(signedDyCy) <= 135) &&
                                          (grp.phases[0].seconds >= 10 || grp.phases[0].color == LightColor::Yellow);
            if (sameSpatialSpot || activeIntersectionFlip) {
                bool capTypeChanged = (grp.isArrowCapsule != trk.isArrowCapsule);
                bool plausiblePhaseFlip = activeIntersectionFlip ||
                                          ((grp.phases[0].color != trk.phases[0].color) &&
                                           (exp0 <= 5 || (timestampMs - trk.lastSeenMs) >= 1200 || grp.phases[0].seconds >= 12));
                bool sameColorSameSpot  = (grp.phases[0].color == trk.phases[0].color) &&
                                          (!capTypeChanged || (exp0 >= 0 && grp.phases[0].seconds >= 0 && std::abs(grp.phases[0].seconds - exp0) <= 3) || dxPill <= 42) &&
                                          !(trk.confirmFrames >= 4 && exp0 >= 0 && grp.phases[0].seconds >= 0 &&
                                            std::abs(grp.phases[0].seconds - exp0) >= 6 &&
                                            (dxPill >= 48 || (std::abs(signedDyCy) >= 28 && grp.phases.size() == 1)));
                if (plausiblePhaseFlip || sameColorSameSpot) {
                    int score = 900 - dxPill * 2 - std::abs(signedDyCy) * 2;
                    if (score > bestMatchScore) {
                        bestMatchScore = score;
                        bestTi = (int)ti;
                    }
                }
            }
        }

        if (bestTi >= 0) {
            trackUsed[bestTi] = true;
            auto& trk = tracks_[bestTi];
            trk.anchorX = grp.anchorX;
            trk.anchorY = grp.anchorY;
            trk.smoothedAnchorY = (trk.smoothedAnchorY * 2 + grp.anchorY) / 3;
            trk.avgCy = grp.avgCy;
            trk.pillMidX = grp.pillMidX;
            trk.routeDistX = grp.routeDistX;
            trk.matchedPole = grp.matchedPole;
            trk.isArrowCapsule = grp.isArrowCapsule;
            trk.lastSeenMs = timestampMs;
            trk.occludedMovedM = 0.0;
            if (out.turnDistanceMeters >= 0) trk.lastTurnDistM = out.turnDistanceMeters;
            trk.confirmFrames = std::min(50, trk.confirmFrames + 1);

            if (grp.phases.size() == 1 && trk.phases.size() == 1) {
                updateSinglePhaseInPlace(trk, trk.phases[0], grp.phases[0]);
            } else if (trk.phases.size() >= 2 && grp.phases.size() == 1 && (timestampMs - trk.phases[0].lastSeenMs) <= 2200) {
                const auto& obs = grp.phases[0];
                int matchIdx = -1;
                for (size_t pi = 0; pi < trk.phases.size(); ++pi) {
                    int expS = calcExpectedSec(trk.phases[pi]);
                    if (trk.phases[pi].color == obs.color && trk.phases[pi].dir == obs.dir &&
                        expS >= 0 && std::abs(obs.seconds - expS) <= 2) {
                        matchIdx = (int)pi;
                        break;
                    }
                }
                if (matchIdx >= 0) {
                    for (size_t pi = 0; pi < trk.phases.size(); ++pi) {
                        trk.phases[pi].lastSeenMs = timestampMs;
                        if ((int)pi == matchIdx) {
                            if (trk.phases[pi].confirmCount < 3 || trk.phases[pi].baseSeconds < 0) {
                                trk.phases[pi].baseSeconds = obs.seconds;
                                trk.phases[pi].baseTimeMs = timestampMs;
                            }
                            trk.phases[pi].confirmCount = std::min(25, trk.phases[pi].confirmCount + 1);
                        }
                    }
                } else {
                    int maxExp = -1;
                    for (const auto& tp : trk.phases) maxExp = std::max(maxExp, calcExpectedSec(tp));
                    bool clippedBottomMisread = (obs.color == trk.phases[0].color && obs.seconds >= 0 && obs.seconds < 10 &&
                                                 maxExp >= 15 && grp.avgCy >= 470);
                    if (!clippedBottomMisread) {
                        trk.phases = {initTrackedPhase(obs, obs.seconds >= 10 ? 2 : 1)};
                    }
                }
            } else {
                std::vector<TrackedPhase> nextPhases;
                for (const auto& obs : grp.phases) {
                    TrackedPhase matched = initTrackedPhase(obs, (obs.seconds >= 10 || grp.phases.size() >= 2) ? 2 : 1);
                    for (const auto& prev : trk.phases) {
                        if (prev.color == obs.color && (timestampMs - prev.lastSeenMs) <= 3250) {
                            if (prev.dir == obs.dir ||
                                (grp.phases.size() == trk.phases.size() && prev.confirmCount >= 2 && std::abs(obs.cx - prev.lastCx) <= 24)) {
                                matched.dir = prev.dir;
                                matched.confirmCount = std::min(25, prev.confirmCount + 1);
                                // Multi-phase Self-Ticking Monotonic Clock Lock (`s1 f834` bottom-clip `G-L:2 -> 9` eliminated!):
                                //   Once `prev` has a valid `baseSeconds >= 0` (`confirmCount >= 2`), ALWAYS keep its monotonic clock!
                                if (prev.baseSeconds >= 0 && (obs.seconds < 0 || prev.confirmCount >= 2)) {
                                    matched.baseSeconds = prev.baseSeconds;
                                    matched.baseTimeMs = prev.baseTimeMs;
                                }
                                break;
                            }
                        }
                    }
                    nextPhases.push_back(matched);
                }
                trk.phases = std::move(nextPhases);
            }
        } else {
            // Spawn a brand-new `IntersectionTrack` in the table (capped at 6 simultaneous tracks)
            if (tracks_.size() >= 6) {
                auto worstIt = std::min_element(tracks_.begin(), tracks_.end(), [&](const IntersectionTrack& a, const IntersectionTrack& b) {
                    if (a.id == primaryTrackId_) return false;
                    if (b.id == primaryTrackId_) return true;
                    if (a.confirmFrames != b.confirmFrames) return a.confirmFrames < b.confirmFrames;
                    return a.lastSeenMs < b.lastSeenMs;
                });
                if (worstIt != tracks_.end() && worstIt->id != primaryTrackId_) {
                    tracks_.erase(worstIt);
                }
            }
            IntersectionTrack nt;
            nt.id = nextTrackId_++;
            nt.anchorX = grp.anchorX;
            nt.anchorY = grp.anchorY;
            nt.smoothedAnchorY = grp.anchorY;
            nt.avgCy = grp.avgCy;
            nt.pillMidX = grp.pillMidX;
            nt.routeDistX = grp.routeDistX;
            nt.matchedPole = grp.matchedPole;
            nt.isArrowCapsule = grp.isArrowCapsule;
            nt.firstSeenMs = timestampMs;
            nt.lastSeenMs = timestampMs;
            nt.lastTurnDistM = out.turnDistanceMeters;
            nt.occludedMovedM = 0.0;
            // Cold / Horizon-Bubble Confirmation Rule:
            //   - Standalone circular horizon bubbles (`!grp.isArrowCapsule`, e.g. distant `(36)`/`(20)`/`(4)`) ALWAYS start at `confirmFrames = 1`,
            //     requiring `>= 2` consecutive consistent frames before they can be displayed (`s4 f034` 1-frame `(4)` bubble eliminated!),
            //     UNLESS no tracks have been seen recently AND `seconds >= 12`!
            //   - Bottom-screen / single-digit suspects (`sec < 10 && cy >= 240`, or `cy >= 490` at speed) also start at `1`.
            bool coldSuspect = (grp.phases.size() == 1 &&
                                grp.phases[0].seconds >= 0 && grp.phases[0].seconds < 10 &&
                                ((!grp.isArrowCapsule) || grp.avgCy >= 460 || grp.avgCy <= 30)) ||
                               (grp.phases.size() == 1 && grp.phases[0].seconds >= 165 && grp.avgCy <= 75);
            if (grp.phases.size() == 1 && grp.avgCy >= 490 && (resolvedSpeed >= 22 || resolvedSpeed < 0)) {
                coldSuspect = true;
            }
            // 2-Frame Monotonic Birth Gate:
            //   - EVERY brand-new single-phase track starts at `confirmFrames = 1`! It MUST survive a 2nd consistent frame
            //     (`250ms` later at 4fps on the car) with `|obs_2 - (obs_1 - dt)| <= 2` before it is displayed on HUD or allowed to preempt!
            //   - Only dual/triple-phase Cruise panels (`grp.phases.size() >= 2` with matching phase countdowns) start at `2`.
            bool verifiedMultiPhase = (!coldSuspect && grp.phases.size() >= 2 &&
                                       grp.phases[0].seconds >= 0 && grp.phases[1].seconds >= 0);
            // Instant Re-Acquisition / Phase-Flip Inheritance for Recently Occluded Same-Intersection Primary (`<= 22s`):
            bool instantResume = false;
            int64_t sinceExpMs = timestampMs - lastPrimaryExpiredMs_;
            if (!coldSuspect && !maneuverJustCrossed && grp.phases.size() == 1 &&
                lastPrimaryExpiredMs_ > 0 && sinceExpMs >= 0 && sinceExpMs <= 22000 &&
                lastPrimaryEndBaseSec_ >= 0) {
                int expOldSec = std::max(0, lastPrimaryEndBaseSec_ - (int)((timestampMs - lastPrimaryEndBaseMs_ + 250) / 1000));
                bool sameManeuver = (lastPrimaryEndTurnDistM_ < 0 || out.turnDistanceMeters < 0 ||
                                     out.turnDistanceMeters <= lastPrimaryEndTurnDistM_ + 20);
                bool sameCountdown = (grp.phases[0].color == lastPrimaryEndColor_ &&
                                      expOldSec >= 2 && grp.phases[0].seconds >= 2 &&
                                      std::abs(grp.phases[0].seconds - expOldSec) <= 3 &&
                                      sameManeuver);
                bool immediateFlip = (grp.phases[0].color != lastPrimaryEndColor_ &&
                                      sinceExpMs <= 6500 && expOldSec <= 3 &&
                                      grp.phases[0].seconds >= 12 &&
                                      sameManeuver &&
                                      (std::abs(grp.pillMidX - lastPrimaryEndPillX_) <= 260 ||
                                       (out.turnDistanceMeters >= 0 && out.turnDistanceMeters <= 160)));
                if (sameCountdown || immediateFlip) {
                    instantResume = true;
                }
            }
            nt.confirmFrames = instantResume ? 3 : (verifiedMultiPhase ? 2 : 1);
            if (instantResume) {
                nt.firstSeenMs = timestampMs - 1000;
            }
            for (const auto& obs : grp.phases) {
                TrackedPhase tp = initTrackedPhase(obs, nt.confirmFrames);
                if (instantResume && tp.dir == ArrowDir::Circle && obs.hasArrowCapsule && lastPrimaryEndDir_ != ArrowDir::Circle) {
                    tp.dir = lastPrimaryEndDir_;
                    if ((int)tp.dir < 5) tp.dirScores[(int)tp.dir] = 0.90f;
                }
                nt.phases.push_back(tp);
            }
            tracks_.push_back(std::move(nt));
            trackUsed.push_back(true);
        }
    }

    // Remember `oldPrimary` BEFORE `pruneTracks()` in case `oldPrimary` expires this frame (`s094106 f397, f467`, `s094036 f442`),
    // so we NEVER fall back to a far/off-route secondary bubble right after a closer arrow-capsule only scrolled off the top edge (`avgCy < 240`)!
    int prevPrimaryEndAnchorY = -1;
    int prevPrimaryEndAvgCy = -1;
    int prevPrimaryEndPillX = -1;
    int prevPrimaryEndTurnDistM = -1;
    LightColor prevPrimaryEndCol = LightColor::None;
    ArrowDir prevPrimaryEndDir = ArrowDir::Straight;
    int prevPrimaryEndBaseSec = -1;
    int64_t prevPrimaryEndBaseMs = 0;
    bool prevPrimaryWasCap = false;
    for (const auto& t : tracks_) {
        if (t.id == primaryTrackId_) {
            prevPrimaryEndAnchorY = t.smoothedAnchorY;
            prevPrimaryEndAvgCy = t.avgCy;
            prevPrimaryEndPillX = t.pillMidX;
            prevPrimaryEndTurnDistM = t.lastTurnDistM;
            prevPrimaryWasCap = t.isArrowCapsule;
            if (!t.phases.empty()) {
                prevPrimaryEndCol = t.phases[0].color;
                prevPrimaryEndDir = t.phases[0].dir;
                prevPrimaryEndBaseSec = t.phases[0].baseSeconds;
                prevPrimaryEndBaseMs = t.phases[0].baseTimeMs;
            }
            break;
        }
    }

    // Now that all live observations on this frame have refreshed `lastSeenMs = timestampMs`,
    // strictly prune any unseen tracks whose `unseenMs > maxTrackCoastWindowMs(trk)` or whose coasted countdown hit `0`!
    pruneTracks();

    if (primaryTrackId_ >= 0) {
        bool stillAlive = false;
        for (const auto& t : tracks_) if (t.id == primaryTrackId_) { stillAlive = true; break; }
        if (!stillAlive && prevPrimaryEndAvgCy >= 0) {
            lastPrimaryEndAnchorY_ = prevPrimaryEndAnchorY;
            lastPrimaryEndAvgCy_ = prevPrimaryEndAvgCy;
            lastPrimaryEndPillX_ = prevPrimaryEndPillX;
            lastPrimaryEndTurnDistM_ = prevPrimaryEndTurnDistM;
            lastPrimaryEndColor_ = prevPrimaryEndCol;
            lastPrimaryEndDir_ = prevPrimaryEndDir;
            lastPrimaryEndBaseSec_ = prevPrimaryEndBaseSec;
            lastPrimaryEndBaseMs_ = prevPrimaryEndBaseMs;
            lastPrimaryWasCapsule_ = prevPrimaryWasCap;
            lastPrimaryExpiredMs_ = timestampMs;
        }
    }

    // =========================================================================
    // PRIMARY (FIRST-ARRIVAL) INTERSECTION ARBITRATION & ANTI-PING-PONG LOCK
    //   1. Score every confirmed track by true 3D road arrival priority (`smoothedAnchorY`, `isArrowCapsule`, route alignment).
    //   2. Once `primaryTrackId_` is locked onto the approaching intersection:
    //      - NEVER jump to a FARTHER horizon track (`cand.smoothedAnchorY < primary.smoothedAnchorY - 28` or `cand.avgCy < primary.avgCy - 45`)
    //        just because `primary` is occluded for 1..3s (`s094106 f447, f485, f586`, `s102747 f367`)!
    //      - Keep coasting `primary` smoothly while `far` updates silently in `tracks_`.
    //      - Switch IMMEDIATELY when `primary` expires/crosses the stop-line OR when a newly-detected CONFIRMED (`confirmFrames >= 2`)
    //        foreground intersection appears SIGNIFICANTLY CLOSER (`cand.smoothedAnchorY >= primary.smoothedAnchorY + 35` or
    //        `cand.isArrowCapsule && !primary.isArrowCapsule && cand.smoothedAnchorY >= primary.smoothedAnchorY - 10`)!
    // =========================================================================
    auto findTrackById = [&](int id) -> IntersectionTrack* {
        for (auto& t : tracks_) if (t.id == id) return &t;
        return nullptr;
    };

    auto trackPriorityScore = [&](const IntersectionTrack& t) -> int {
        int capBonus = t.isArrowCapsule ? 750 : 0;
        int routePen = (!t.isArrowCapsule && t.routeDistX > 0) ? std::min(140, t.routeDistX / 4) : 0;
        int confBonus = std::min(120, t.confirmFrames * 15);
        return capBonus + t.smoothedAnchorY * 3 + confBonus - routePen;
    };

    IntersectionTrack* curPrimary = findTrackById(primaryTrackId_);

    // Check if `curPrimary` was just crossed at speed OR dropped behind the ego car (`liveObsCy >= 518` suppressed by `detectTrafficLights`)
    // while a live next-intersection track (`>= 10s` or arrow capsule — NEVER a tiny single-digit distant bubble like `(4)` in `s4 f034`!)
    // is already visible ahead (`s094106 f434->435`, `f595->596`, `s102747 f383->384`, `S3#525`, `S5#597`, `S7#495`, `S8#232`, `S9#5490`)!
    if (curPrimary && (timestampMs > curPrimary->lastSeenMs)) {
        bool justCrossedStopLine = ((curPrimary->avgCy >= 425 || (curPrimary->avgCy >= 390 && resolvedSpeed >= 35)) &&
                                    (resolvedSpeed > 15 || resolvedSpeed < 0));
        if (justCrossedStopLine) {
            for (const auto& t : tracks_) {
                if (t.id != curPrimary->id && t.lastSeenMs == timestampMs && t.confirmFrames >= 2 &&
                    (t.isArrowCapsule || (!t.phases.empty() && t.phases[0].baseSeconds >= 10) ||
                     (!t.phases.empty() && t.phases[0].color == LightColor::Yellow && t.matchedPole && t.routeDistX <= 30))) {
                    curPrimary = nullptr;
                    primaryTrackId_ = -1;
                    break;
                }
            }
        }
    }

    if (!curPrimary) {
        int bestId = -1;
        int bestSc = -999999;
        for (const auto& t : tracks_) {
            // Require `confirmFrames >= 2` to become primary! Also never promote a stale UNSEEN (`t.lastSeenMs < timestampMs`)
            // background track when `primary` just cleared (e.g. post-turn `s5 f369` or `s6 f385, f440..442`): a newly promoted
            // primary intersection MUST be visible on the current frame (`t.lastSeenMs == timestampMs`)!
            if (t.confirmFrames < 2 || t.lastSeenMs != timestampMs) continue;
            // Real-Car 4fps Persistence Gate (`dt >= 450ms`):
            //   - At 4fps (`250ms/frame`) on the real car, a transient 0.3s road marking passing a lane line can span 2 consecutive
            //     4fps frames (`dt = 250ms`). Requiring single-phase tracks to span `>= 450ms` (`>= 3` frames at 4fps = `500ms`,
            //     while 1fps offline evaluation `dt = 1000ms` still confirms immediately on frame 2!) blocks 250ms road glitches!
            if (t.phases.size() < 2 && (timestampMs - t.firstSeenMs) < 450) continue;
            // Reject 2-frame top-clipped (`avgCy <= 22`) standalone circular bubble blips (`!t.isArrowCapsule`, `baseSeconds < 10`, e.g. `090804#608..609` `@(1134,14)`):
            if (!t.isArrowCapsule && t.avgCy <= 22 && t.confirmFrames < 3 &&
                t.phases.size() == 1 && t.phases[0].baseSeconds >= 0 && t.phases[0].baseSeconds < 10) {
                continue;
            }
            // Expressway Cold-Single-Digit Guard:
            //   - When navigating on an expressway/highway with next maneuver `>= 1500m` away (`out.turnDistanceMeters >= 1500`),
            //     a brand-new unmatched-pole (`!t.matchedPole`) single-digit (`<= 5s`) read with no prior countdown history is NEVER a real light!
            if (out.mode == SceneMode::AmapNavigating && out.turnDistanceMeters >= 1500 &&
                !t.matchedPole && t.phases.size() == 1 &&
                t.phases[0].baseSeconds >= 0 && t.phases[0].baseSeconds <= 5 &&
                t.confirmFrames <= 3) {
                continue;
            }
            // Anti-Far-Bubble-Fallback Guard (`s5 f397..405`, `s5 f467`, `s3 f442`):
            //   1) If `lastPrimary` expired `<= 12000ms` ago WITHOUT crossing the bottom stop-line (`lastPrimaryEndAvgCy_ < 240`, e.g. top-edge zoom clip
            //      in `s5 f397` `[6 ↑]` or `s3 f442` `[69 ↑]`), NEVER promote a standalone off-route bubble (`!t.isArrowCapsule && t.routeDistX >= 100`)!
            //   2) Even if `lastPrimary` finished its countdown in the mid-foreground (`lastPrimaryEndAvgCy_ < 420` within `2500ms`, e.g. `s5 f467` during
            //      2s non-numeric yellow `注意 ↑` before red `101 ↑` appears!), NEVER jump up to a far horizon bubble (`!t.isArrowCapsule && t.avgCy <= 95`)!
            if (!t.isArrowCapsule) {
                int64_t sinceExp = timestampMs - lastPrimaryExpiredMs_;
                if (lastPrimaryWasCapsule_ && sinceExp >= 0 && sinceExp <= 12000 &&
                    lastPrimaryEndAvgCy_ >= 0 && lastPrimaryEndAvgCy_ < 240 && t.routeDistX >= 95) {
                    continue;
                }
                if (lastPrimaryWasCapsule_ && sinceExp >= 0 && sinceExp <= 2500 &&
                    lastPrimaryEndAvgCy_ >= 0 && lastPrimaryEndAvgCy_ < 420 && t.avgCy <= 95) {
                    continue;
                }
            }
            int sc = trackPriorityScore(t);
            if (sc > bestSc) {
                bestSc = sc;
                bestId = t.id;
            }
        }
        primaryTrackId_ = bestId;
        curPrimary = findTrackById(primaryTrackId_);
    } else {
        // `curPrimary` is still alive in `tracks_` (either seen this frame OR coasting within `maxTrackCoastWindowMs`):
        // Can another track preempt `curPrimary`?
        //   - NEVER allow a FARTHER intersection (`t.smoothedAnchorY < curPrimary->smoothedAnchorY - 15` or `t.avgCy < curPrimary->avgCy - 35`)
        //     to preempt `curPrimary` (`s1 f868..880`, `s3 f525`, `s5 f447, f485, f586`)!
        //   - ONLY preempt if `t` is seen LIVE on this frame, confirmed across `>= 2` real frames (`t.firstSeenMs < timestampMs` and `t.phases[0].pendingJumpStreak == 0`),
        //     AND is GENUINELY CLOSER to our car than `curPrimary` (or `curPrimary` was an unconfirmed bubble unseen for `>= 1500ms` at `t.smoothedAnchorY >= curPrimary->smoothedAnchorY - 25`)!
        bool primaryCoastingLong = (timestampMs - curPrimary->lastSeenMs) >= 1500 &&
                                   (resolvedSpeed < 0 || resolvedSpeed > 8);
        int bestPreemptId = -1;
        int bestPreemptSc = trackPriorityScore(*curPrimary);

        for (const auto& t : tracks_) {
            if (t.id == curPrimary->id || t.lastSeenMs != timestampMs) continue;
            if (!t.phases.empty() && t.phases[0].pendingJumpStreak > 0) continue;
            bool multiFrameConfirmed = ((timestampMs - t.firstSeenMs) >= 450 && t.confirmFrames >= 2) ||
                                       (t.phases.size() >= 2) ||
                                       (t.isArrowCapsule && !curPrimary->isArrowCapsule && t.confirmFrames >= 2 &&
                                        (timestampMs - t.firstSeenMs) >= 450 &&
                                        !t.phases.empty() && t.phases[0].baseSeconds >= 10);
            if (!multiFrameConfirmed && !primaryCoastingLong) continue;

            // NEVER preempt an active on-route primary (`curPrimary->routeDistX <= 115`) with an off-route (`t.routeDistX >= 185`)
            // OR higher-horizon (`curPrimary->avgCy >= t.avgCy + 20`) secondary bubble (`!t.isArrowCapsule`),
            // EXCEPT when `t` is a multi-frame confirmed ArrowCapsule (`t.isArrowCapsule && !curPrimary->isArrowCapsule && t.routeDistX <= 110`)
            // whose true road pole (`t.smoothedAnchorY >= curPrimary->smoothedAnchorY - 8`, e.g. `s7 f203` where the nearer `[🟢↑ 36]`
            // capsule sits on the active green route while `(18)` was the post-turn bubble)!
            if (t.routeDistX >= 185 && curPrimary->routeDistX <= 115 && (timestampMs - curPrimary->lastSeenMs) <= 2500) {
                continue;
            }
            bool confirmedOnRouteArrowUpgrade = (t.isArrowCapsule && !curPrimary->isArrowCapsule &&
                                                 t.firstSeenMs < timestampMs && t.confirmFrames >= 2 &&
                                                 t.routeDistX <= 110 &&
                                                 t.smoothedAnchorY >= curPrimary->smoothedAnchorY - 8);
            if (!confirmedOnRouteArrowUpgrade &&
                (timestampMs - curPrimary->lastSeenMs) <= 3300 && curPrimary->avgCy >= t.avgCy + 20) {
                continue;
            }

            bool closerForegroundCapsule = (t.isArrowCapsule && !curPrimary->isArrowCapsule &&
                                            t.firstSeenMs < timestampMs && t.confirmFrames >= 2 &&
                                            t.smoothedAnchorY >= curPrimary->smoothedAnchorY - 12 &&
                                            (t.avgCy >= curPrimary->avgCy - 15 || confirmedOnRouteArrowUpgrade));
            bool significantlyCloserRoad = (t.smoothedAnchorY >= curPrimary->smoothedAnchorY + 35 &&
                                            t.avgCy >= curPrimary->avgCy + 25);
            bool newRoadAfterTurn = (primaryCoastingLong && !curPrimary->isArrowCapsule &&
                                     t.phases[0].baseSeconds >= 15);

            if (closerForegroundCapsule || significantlyCloserRoad || newRoadAfterTurn) {
                int sc = trackPriorityScore(t);
                if (sc > bestPreemptSc + 60 || newRoadAfterTurn || closerForegroundCapsule) {
                    bestPreemptSc = sc;
                    bestPreemptId = t.id;
                }
            }
        }
        if (bestPreemptId >= 0) {
            primaryTrackId_ = bestPreemptId;
            curPrimary = findTrackById(primaryTrackId_);
        }
    }

    if (curPrimary) {
        for (auto& p : curPrimary->phases) {
            // Zero-countdown protection (防盲猜变灯):
            //   - Never invent or guess the next light color when a countdown reaches `0` during occlusion/coasting!
            //   - Once `calcExpectedSec(p) <= 0` while `timestampMs > p.lastSeenMs` (or if Amap switched to a non-numeric yellow/transition
            //     and `p.baseSeconds` has finished), immediately omit/expire that phase rather than freezing `0` on HUD!
            int expSec = (p.baseSeconds >= 0) ? calcExpectedSec(p) : -1;
            if (p.baseSeconds >= 0 && expSec <= 0 &&
                (timestampMs > p.lastSeenMs || (timestampMs - p.baseTimeMs) >= (int64_t)p.baseSeconds * 1000 + 850)) {
                continue;
            }
            TrafficLightPhase disp;
            disp.color = p.color;
            disp.dir = p.dir;
            disp.cx = p.lastCx;
            disp.cy = p.lastCy;
            disp.hasArrowCapsule = p.hasArrowCapsule;
            disp.coasting = ((timestampMs > p.lastSeenMs) && p.pendingJumpStreak == 0);
            if (p.baseSeconds >= 0) {
                disp.seconds = expSec;
                p.lastDisplayedSec = disp.seconds;
            } else {
                disp.seconds = -1;
            }
            out.lights.push_back(disp);
        }
    }

    // 2. Speed-limit camera alert smoothing + single-frame OCR glitch suppression:
    //    When tracking the SAME approaching camera (`|cx - lastCx| <= 65, |cy - lastCy| <= 65`),
    //    require 2 consecutive frames before switching `limitKmh` (blocks 1-frame `80 -> 60 -> 80` jitter)
    //    and reject physically impossible 1-frame distance jumps (`265m -> 6m` or `100m -> 1100m`)!
    if (raw.speedLimit.active) {
        SpeedLimitAlert cur = raw.speedLimit;
        bool sameCam = lastSpeed_.active &&
                       (timestampMs - lastSpeedSeenMs_) <= 2200 &&
                       std::abs(cur.cx - lastSpeed_.cx) <= 65 &&
                       std::abs(cur.cy - lastSpeed_.cy) <= 65 &&
                       (cur.isIntervalZone == lastSpeed_.isIntervalZone);
        // Prevent 1-frame occlusion ping-pong to a far background camera (`S10#1715`: near camera `140m -> 70m` occluded for 1 frame
        // while a second camera at `395m` sat farther up the highway): hold the active close camera (`<= 240m`) for up to `1200ms`!
        bool farCamDuringBriefNearOcclusion = (!sameCam && lastSpeed_.active && !lastSpeed_.isIntervalZone && !cur.isIntervalZone &&
                                               (timestampMs - lastSpeedSeenMs_) <= 1200 &&
                                               lastSpeed_.distanceMeters >= 25 && lastSpeed_.distanceMeters <= 240 &&
                                               cur.distanceMeters >= lastSpeed_.distanceMeters + 140);
        if (farCamDuringBriefNearOcclusion) {
            out.speedLimit = lastSpeed_;
        } else {
            if (sameCam) {
            if (cur.limitKmh != lastSpeed_.limitKmh && lastSpeed_.limitKmh > 0) {
                if (isNewFrame) {
                    if (cur.limitKmh == pendingSpeedLimitKmh_) pendingSpeedLimitStreak_++;
                    else { pendingSpeedLimitKmh_ = cur.limitKmh; pendingSpeedLimitStreak_ = 1; }
                }
                if (pendingSpeedLimitStreak_ < 2) {
                    cur.limitKmh = lastSpeed_.limitKmh;
                } else {
                    pendingSpeedLimitStreak_ = 0;
                }
            } else {
                pendingSpeedLimitKmh_ = 0;
                pendingSpeedLimitStreak_ = 0;
            }

            if (lastSpeed_.distanceMeters > 0) {
                if (cur.distanceMeters <= 0) {
                    cur.distanceMeters = lastSpeed_.distanceMeters;
                } else {
                    int diff = cur.distanceMeters - lastSpeed_.distanceMeters;
                    // Approaching camera: distance decreases by `~speed * dt` (`<= 80m/s`), never jumps `+45m` upward or `-160m` instantaneously!
                    bool implausibleJump = (diff > 40) || (diff < -150 && lastSpeed_.distanceMeters >= 170);
                    if (implausibleJump) {
                        if (isNewFrame) {
                            if (std::abs(cur.distanceMeters - pendingSpeedDistM_) <= 35) pendingSpeedDistStreak_++;
                            else { pendingSpeedDistM_ = cur.distanceMeters; pendingSpeedDistStreak_ = 1; }
                        }
                        if (pendingSpeedDistStreak_ < 2) {
                            cur.distanceMeters = lastSpeed_.distanceMeters;
                        } else {
                            pendingSpeedDistStreak_ = 0;
                        }
                    } else {
                        pendingSpeedDistM_ = -1;
                        pendingSpeedDistStreak_ = 0;
                    }
                }
            }
            speedConfirmCount_ = std::min(10, speedConfirmCount_ + 1);
        } else {
            speedConfirmCount_ = 1;
            pendingSpeedLimitKmh_ = 0;
            pendingSpeedLimitStreak_ = 0;
                pendingSpeedDistM_ = -1;
                pendingSpeedDistStreak_ = 0;
            }
            lastSpeed_ = cur;
            lastSpeedSeenMs_ = timestampMs;
            out.speedLimit = cur;
        }
    } else if (lastSpeed_.active && (timestampMs - lastSpeedSeenMs_) <= 1500) {
        out.speedLimit = lastSpeed_;
    } else {
        lastSpeed_ = {};
        speedConfirmCount_ = 0;
        pendingSpeedLimitKmh_ = 0;
        pendingSpeedLimitStreak_ = 0;
        pendingSpeedDistM_ = -1;
        pendingSpeedDistStreak_ = 0;
    }

    // 2b. Continuous Vertical `区间测速` Capsule smoothing (`<= 1800ms` anti-flicker, coexists with point camera `out.speedLimit`!)
    if (raw.intervalSpeed.active) {
        IntervalSpeedStatus merged = raw.intervalSpeed;
        if (merged.limitKmh <= 0) {
            if (out.roadLimitKmh > 0) merged.limitKmh = out.roadLimitKmh;
            else if (lastInterval_.active && lastInterval_.limitKmh > 0) merged.limitKmh = lastInterval_.limitKmh;
            else if (out.speedLimit.active && out.speedLimit.isIntervalZone && out.speedLimit.limitKmh > 0) merged.limitKmh = out.speedLimit.limitKmh;
        }
        if (merged.avgSpeedKmh < 0 && lastInterval_.active) merged.avgSpeedKmh = lastInterval_.avgSpeedKmh;
        if (merged.remainingMeters < 0 && lastInterval_.active) {
            merged.remainingMeters = lastInterval_.remainingMeters;
        } else if (merged.remainingMeters > 0 && lastInterval_.active && lastInterval_.remainingMeters > 0 &&
                   (timestampMs - lastIntervalSeenMs_) <= 2500) {
            // Monotonicity guard inside the same active interval zone:
            //   - A 1-frame unit glitch (`88m -> 88000m`) or upward jump (`> 250m`) while still far from the end (`> 120m`)
            //     is rejected, whereas transitioning cleanly out of a finished zone (`lastRem <= 120m`) into a brand-new
            //     consecutive interval zone (`merged.remainingMeters >= 1000m && <= 35000m`) is allowed!
            int ivDiff = merged.remainingMeters - lastInterval_.remainingMeters;
            bool newConsecutiveZone = (lastInterval_.remainingMeters <= 120 &&
                                       merged.remainingMeters >= 1000 &&
                                       merged.remainingMeters <= 35000 &&
                                       (merged.remainingMeters % 100) == 0);
            if (!newConsecutiveZone && ivDiff > 250 && lastInterval_.remainingMeters <= 15000) {
                merged.remainingMeters = lastInterval_.remainingMeters;
            }
        }
        lastInterval_ = merged;
        lastIntervalSeenMs_ = timestampMs;
        out.intervalSpeed = merged;
    } else if (lastInterval_.active && (timestampMs - lastIntervalSeenMs_) <= 2800) {
        out.intervalSpeed = lastInterval_;
    } else {
        lastInterval_ = {};
    }

    // 2c. Fixed Amap `(904, 96)` Speedometer Ball Red Overspeed Indicator (`<= 1200ms` debounce).
    //     Strictly driven by Amap's actual fixed `(904, 96)` circular speedometer ball turning crimson
    //     (`raw.speedBallOverspeed`), NEVER guessed from `roadLimitKmh * 1.05` (since Chinese highways use `+10%`
    //     tolerance and Amap's ball stays dark navy at `130..134 km/h` on a `120 km/h` expressway!).
    if (isNewFrame) {
        if (raw.speedBallOverspeed) {
            lastBallOverspeed_ = true;
            lastBallOverspeedMs_ = timestampMs;
        } else if ((timestampMs - lastBallOverspeedMs_) > 1200) {
            lastBallOverspeed_ = false;
        }
    }
    out.speedBallOverspeed = (out.mode == SceneMode::AmapNavigating) && lastBallOverspeed_;

    // 3. Tiered Overspeed Alerts:
    //    - Tier 1 (HUD Camera Overspeed Flash): STRICTLY `< 400m` (`distanceMeters > 0 && distanceMeters <= 400`)
    //      AND exceeding limit by `> +10%` (`speed > (limit * 110) / 100`, e.g., limit 80 -> `> 88 km/h`, limit 60 -> `> 66 km/h`, limit 100 -> `> 110 km/h`).
    //      Also applies inside an active interval zone within final `<= 400m` when `avgSpeedKmh > (limit * 110) / 100` (or live speed `> +10%` if limit known).
    //    - Tier 2 (Cabin Ambient Light Strip Red Alert): STRICTLY exceeding limit by `> +20%` (`speed > (limit * 120) / 100`,
    //      e.g., limit 80 -> `> 96 km/h`, limit 60 -> `> 72 km/h`, limit 100 -> `> 120 km/h`).
    bool pointCamWithin400m = (out.speedLimit.active && out.speedLimit.limitKmh > 0 &&
                               out.speedLimit.distanceMeters > 0 && out.speedLimit.distanceMeters <= 400);
    bool intervalWithin400m = (out.intervalSpeed.active && out.intervalSpeed.limitKmh > 0 &&
                               out.intervalSpeed.remainingMeters > 0 && out.intervalSpeed.remainingMeters <= 400);

    bool triggerHud10 = false;
    bool clearHud10 = true;
    if (pointCamWithin400m && out.currentSpeedKmh >= 0) {
        int allow10 = (out.speedLimit.limitKmh * 110) / 100;
        if (out.currentSpeedKmh > allow10) { triggerHud10 = true; clearHud10 = false; }
        else if (out.currentSpeedKmh > allow10 - 1) { clearHud10 = false; }
    }
    if (intervalWithin400m) {
        int allowIv10 = (out.intervalSpeed.limitKmh * 110) / 100;
        int refIvSpd = (out.intervalSpeed.avgSpeedKmh >= 0) ? out.intervalSpeed.avgSpeedKmh : out.currentSpeedKmh;
        if (refIvSpd > allowIv10) { triggerHud10 = true; clearHud10 = false; }
        else if (refIvSpd > allowIv10 - 1) { clearHud10 = false; }
    }
    if (!overspeedLatched_) {
        if (triggerHud10) overspeedLatched_ = true;
    } else {
        if (clearHud10) overspeedLatched_ = false;
    }
    out.overspeedCamera = overspeedLatched_;
    if (out.overspeedCamera) {
        constexpr double kPeriodMs = 380.0;
        double phase = std::fmod((double)timestampMs, kPeriodMs) / kPeriodMs;
        out.flashPulse = (float)(0.5 - 0.5 * std::cos(phase * 6.28318530718));
    }

    // Ambient Light Strip (`+20%` threshold): triggers when approaching camera (`<= 400m`) or inside interval (`<= 400m`) or active road/camera limit at `> +20%`!
    // Check both `<= 400m` point camera / interval zone AND active road speed limit (`out.roadLimitKmh > 0`) so exceeding `+20%` reliably alerts via ambient strip:
    bool triggerAmb20 = false;
    bool clearAmb20 = true;
    if (pointCamWithin400m && out.currentSpeedKmh >= 0) {
        int allow20 = (out.speedLimit.limitKmh * 120) / 100;
        if (out.currentSpeedKmh > allow20) { triggerAmb20 = true; clearAmb20 = false; }
        else if (out.currentSpeedKmh > allow20 - 1) { clearAmb20 = false; }
    }
    if (intervalWithin400m) {
        int allowIv20 = (out.intervalSpeed.limitKmh * 120) / 100;
        int refIvSpd = (out.intervalSpeed.avgSpeedKmh >= 0) ? out.intervalSpeed.avgSpeedKmh : out.currentSpeedKmh;
        if (refIvSpd > allowIv20) { triggerAmb20 = true; clearAmb20 = false; }
        else if (refIvSpd > allowIv20 - 1) { clearAmb20 = false; }
    }
    if (out.mode == SceneMode::AmapNavigating && out.roadLimitKmh > 0 && out.currentSpeedKmh >= 0) {
        int allowRoad20 = (out.roadLimitKmh * 120) / 100;
        if (out.currentSpeedKmh > allowRoad20) { triggerAmb20 = true; clearAmb20 = false; }
        else if (out.currentSpeedKmh > allowRoad20 - 1) { clearAmb20 = false; }
    }
    if (!ambientOverspeedLatched_) {
        if (triggerAmb20) ambientOverspeedLatched_ = true;
    } else {
        if (clearAmb20) ambientOverspeedLatched_ = false;
    }
    out.overspeedAmbient = ambientOverspeedLatched_;

    // 4. Lane bar hold & 1-frame collapse debounce (`s1 f288, f542`, `s2 f268`, `s4 f635` where Amap briefly collapsed the lane tray
    //    for 1 single frame before re-expanding the exact same lanes on the very next frame!):
    if (out.mode == SceneMode::AmapNavigating && raw.turnCardTransitioning) {
        if (lastLanes_.active && (timestampMs - lastLaneSeenMs_) <= 2800) {
            out.laneBar = lastLanes_;
        }
    } else if (raw.laneBar.active) {
        lastLanes_ = raw.laneBar;
        lastLaneSeenMs_ = timestampMs;
        laneEmptyStreak_ = 0;
        out.laneBar = raw.laneBar;
    } else if (out.mode == SceneMode::AmapNavigating && lastLanes_.active &&
               ((raw.cardHasLaneCompartment && (timestampMs - lastLaneSeenMs_) <= 1800) ||
                (!maneuverJustCrossed && laneEmptyStreak_ < 2 && (timestampMs - lastLaneSeenMs_) <= 2200))) {
        laneEmptyStreak_++;
        out.laneBar = lastLanes_;
    } else if (raw.mode == SceneMode::NotAmap && nonAmapFrames_ <= 2 && lastLanes_.active) {
        out.laneBar = lastLanes_;
    } else {
        laneEmptyStreak_++;
        lastLanes_ = {};
    }

    // 5. Enlarged Junction Detail Card hold (`<= 1500ms` anti-flicker, mutually exclusive with `out.laneBar.active`)
    if (out.laneBar.active || maneuverJustCrossed || out.mode != SceneMode::AmapNavigating) {
        lastJunction_ = {};
    } else if (raw.junctionDetail.active) {
        lastJunction_ = raw.junctionDetail;
        lastJunctionSeenMs_ = timestampMs;
        out.junctionDetail = raw.junctionDetail;
    } else if (lastJunction_.active && (timestampMs - lastJunctionSeenMs_) <= 1500) {
        out.junctionDetail = lastJunction_;
    } else {
        lastJunction_ = {};
    }

    return out;
}

} // namespace amap_hud
