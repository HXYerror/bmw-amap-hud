#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>

#include "../src/amap_vision.h"
#include "../src/hud_tracker.h"
#include "../src/hud_renderer.h"
#include "../src/cluster_render_ipc.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

using namespace amap_hud;

struct ImageBuf {
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    bool load(const char* path) {
        CFStringRef cfPath = CFStringCreateWithCString(nullptr, path, kCFStringEncodingUTF8);
        if (!cfPath) return false;
        CFURLRef url = CFURLCreateWithFileSystemPath(nullptr, cfPath, kCFURLPOSIXPathStyle, false);
        CFRelease(cfPath);
        if (!url) return false;
        CGImageSourceRef src = CGImageSourceCreateWithURL(url, nullptr);
        CFRelease(url);
        if (!src) return false;
        CGImageRef img = CGImageSourceCreateImageAtIndex(src, 0, nullptr);
        CFRelease(src);
        if (!img) return false;
        w = (int)CGImageGetWidth(img);
        h = (int)CGImageGetHeight(img);
        rgba.resize((size_t)w * h * 4);
        CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
        CGContextRef ctx = CGBitmapContextCreate(rgba.data(), w, h, 8, w * 4, cs,
                                                 kCGImageAlphaPremultipliedLast | kCGBitmapByteOrder32Big);
        CGColorSpaceRelease(cs);
        CGContextDrawImage(ctx, CGRectMake(0, 0, w, h), img);
        CGContextRelease(ctx);
        CGImageRelease(img);
        return true;
    }
};

// High-quality CoreGraphics hardware-like resize to simulate a genuine `1440x540` / `1280x480` / `1600x600` / `2880x960` CID framebuffer!
static void resizeCoreGraphics(const ImageBuf& src, int dstW, int dstH, std::vector<uint8_t>& outRgba) {
    outRgba.resize((size_t)dstW * dstH * 4);
    CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
    CGContextRef srcCtx = CGBitmapContextCreate((void*)src.rgba.data(), src.w, src.h, 8, src.w * 4, cs,
                                                kCGImageAlphaPremultipliedLast | kCGBitmapByteOrder32Big);
    CGImageRef cgImg = CGBitmapContextCreateImage(srcCtx);
    CGContextRelease(srcCtx);

    CGContextRef dstCtx = CGBitmapContextCreate(outRgba.data(), dstW, dstH, 8, dstW * 4, cs,
                                                kCGImageAlphaPremultipliedLast | kCGBitmapByteOrder32Big);
    CGContextSetInterpolationQuality(dstCtx, kCGInterpolationHigh);
    CGContextDrawImage(dstCtx, CGRectMake(0, 0, dstW, dstH), cgImg);
    CGContextRelease(dstCtx);
    CGImageRelease(cgImg);
    CGColorSpaceRelease(cs);
}

// Simulate a right-hand CarPlay dock (`dock` on right `x = 1764..1919`, Amap viewport shifted left to `0..1763`)!
static void makeRightHandDockFrame(const ImageBuf& src, std::vector<uint8_t>& outRgba) {
    constexpr int kW = 1920, kH = 720, kDockW = 156, kContentW = 1764;
    outRgba.resize((size_t)kW * kH * 4);
    for (int y = 0; y < kH; ++y) {
        const uint8_t* sRow = src.rgba.data() + (size_t)y * kW * 4;
        uint8_t* dRow = outRgba.data() + (size_t)y * kW * 4;
        // Content `[156..1919]` -> `[0..1763]`
        std::memcpy(dRow, sRow + (size_t)kDockW * 4, (size_t)kContentW * 4);
        // Dock `[0..155]` -> `[1764..1919]`
        std::memcpy(dRow + (size_t)kContentW * 4, sRow, (size_t)kDockW * 4);
    }
}

int main(int argc, char** argv) {
    printf("=== 1. Testing inferRawFrameDimensions (winston-grabber byte-size matrix) ===\n");
    struct ExpectedDim { uint64_t bytes; int w; int h; int bpp; bool ok; };
    const ExpectedDim cases[] = {
        {1920ull * 720 * 4,  1920, 720,  4, true},
        {1920ull * 720 * 3,  1920, 720,  3, true},
        {1440ull * 540 * 4,  1440, 540,  4, true}, // Pre-LCI 6GT / 5 Series 10.25" CID on MGU
        {1440ull * 540 * 3,  1440, 540,  3, true},
        {1280ull * 480 * 4,  1280, 480,  4, true}, // 8.8" 6U2 CID on MGU
        {1280ull * 480 * 3,  1280, 480,  3, true},
        {1600ull * 600 * 4,  1600, 600,  4, true},
        {2560ull * 960 * 4,  2560, 960,  4, true},
        {2880ull * 960 * 4,  2880, 960,  4, true}, // iDrive 8 14.9" MGU21 CID
        {1920ull * 1080 * 4, 1920, 1080, 4, true},
        {12345ull,           0,    0,    0, false},
        {0ull,               0,    0,    0, false},
    };
    for (const auto& c : cases) {
        int w = 0, h = 0, bpp = 0;
        bool ok = AmapVisionDetector::inferRawFrameDimensions(c.bytes, w, h, bpp);
        if (ok != c.ok || (ok && (w != c.w || h != c.h || bpp != c.bpp))) {
            fprintf(stderr, "FAIL inferRawFrameDimensions(%llu): got ok=%d %dx%d@%d\n",
                    (unsigned long long)c.bytes, ok, w, h, bpp);
            return 1;
        }
    }
    printf("  PASS (12/12 byte-size signatures verified)\n");

    const char* dsEnv = std::getenv("AMAP_DATASET_DIR");
    const char* datasetRoot = (argc > 1) ? argv[1] : (dsEnv ? dsEnv : "../dataset");
    struct FrameCase {
        const char* relPath;
        const char* label;
        bool isAmapNav;
    };
    const FrameCase sampleFrames[] = {
        {"session_20261217_104112/frame_000180_20261217_104419_229.jpg", "Night nav + green arrow light + 3 lanes", true},
        {"session_20261217_104112/frame_001200_20261217_110120_380.jpg", "Highway 120 camera + interval speed + lanes", true},
        {"session_20261221_000500/frame_005538_20261221_013741_384.jpg", "Daytime 3D highway exit 27 junction zoom", true},
        {"session_20261222_012518/frame_000423_20261222_013223_327.jpg", "Daytime 7-lane intersection + turn card", true},
        {"session_20261214_094036/frame_001440_20261214_100446_082.jpg", "Non-Amap BMW native screen (must reject!)", false},
    };

    struct ResSpec { int w; int h; const char* tag; };
    const ResSpec resolutions[] = {
        {1920, 720, "1920x720 (stock ID7 10.25/12.3)"},
        {1440, 540, "1440x540 (6GT/5er 10.25 CID)"},
        {1280, 480, "1280x480 (3er 8.8 6U2 CID)"},
        {1600, 600, "1600x600 (8:3 variant)"},
        {2560, 960, "2560x960 (HiDPI 8:3)"},
        {2880, 960, "2880x960 (ID8 14.9 curved)"},
    };

    AmapVisionDetector det;
    int checked = 0;
    (void)checked;
    for (const auto& fc : sampleFrames) {
        std::string full = std::string(datasetRoot) + "/" + fc.relPath;
        ImageBuf orig;
        if (!orig.load(full.c_str())) {
            printf("  [skip missing local dataset file: %s]\n", full.c_str());
            continue;
        }
        checked++;
        FramePerception baseFp = det.analyzeRGBA(orig.rgba.data(), orig.w, orig.h, false);
        TurnGuidanceData baseTd = (baseFp.mode == SceneMode::AmapNavigating)
            ? HudCanvasRenderer::extractTurnCardFromAmap(orig.rgba.data(), orig.w, orig.h, baseFp.mode, &baseFp)
            : TurnGuidanceData{};

        printf("=== Frame: %s ===\n", fc.label);
        printf("  [1920x720 base] mode=%d dist=%dm lanes=%zu lights=%zu cam=%d(%dm) iv=%d(%d) card=%dx%d (%.0fus)\n",
               (int)baseFp.mode, baseFp.turnDistanceMeters, baseFp.laneBar.lanes.size(),
               baseFp.lights.size(), baseFp.speedLimit.limitKmh, baseFp.speedLimit.distanceMeters,
               baseFp.intervalSpeed.active ? 1 : 0, baseFp.intervalSpeed.avgSpeedKmh,
               baseTd.cardW, baseTd.cardH, baseFp.elapsedMicros);

        if (fc.isAmapNav && baseFp.mode != SceneMode::AmapNavigating) {
            fprintf(stderr, "FAIL: baseline expected AmapNavigating!\n");
            return 1;
        }
        if (!fc.isAmapNav && baseFp.mode != SceneMode::NotAmap) {
            fprintf(stderr, "FAIL: baseline expected NotAmap!\n");
            return 1;
        }

        for (const auto& rs : resolutions) {
            std::vector<uint8_t> simRgba;
            resizeCoreGraphics(orig, rs.w, rs.h, simRgba);
            FramePerception fp = det.analyzeRGBA(simRgba.data(), rs.w, rs.h, false);
            TurnGuidanceData td = (fp.mode == SceneMode::AmapNavigating)
                ? HudCanvasRenderer::extractTurnCardFromAmap(simRgba.data(), rs.w, rs.h, fp.mode, &fp)
                : TurnGuidanceData{};

            printf("  [%-28s] mode=%d dist=%dm lanes=%zu lights=%zu cam=%d(%dm) iv=%d(%d) card=%dx%d (%.0fus)\n",
                   rs.tag, (int)fp.mode, fp.turnDistanceMeters, fp.laneBar.lanes.size(),
                   fp.lights.size(), fp.speedLimit.limitKmh, fp.speedLimit.distanceMeters,
                   fp.intervalSpeed.active ? 1 : 0, fp.intervalSpeed.avgSpeedKmh,
                   td.cardW, td.cardH, fp.elapsedMicros);

            if (fp.inputWidth != rs.w || fp.inputHeight != rs.h) {
                fprintf(stderr, "FAIL: inputWidth/Height mismatch on %s\n", rs.tag);
                return 1;
            }
            if (fp.mode != baseFp.mode) {
                fprintf(stderr, "FAIL: SceneMode mismatch on %s (got %d vs %d)\n", rs.tag, (int)fp.mode, (int)baseFp.mode);
                return 1;
            }
            if (fc.isAmapNav) {
                if (fp.turnDistanceMeters != baseFp.turnDistanceMeters) {
                    fprintf(stderr, "FAIL: turnDistanceMeters mismatch on %s (got %d vs %d)\n",
                            rs.tag, fp.turnDistanceMeters, baseFp.turnDistanceMeters);
                    return 1;
                }
                if (fp.laneBar.lanes.size() != baseFp.laneBar.lanes.size()) {
                    fprintf(stderr, "FAIL: lane count mismatch on %s (got %zu vs %zu)\n",
                            rs.tag, fp.laneBar.lanes.size(), baseFp.laneBar.lanes.size());
                    return 1;
                }
                if (fp.lights.size() != baseFp.lights.size()) {
                    fprintf(stderr, "FAIL: traffic light count mismatch on %s (got %zu vs %zu)\n",
                            rs.tag, fp.lights.size(), baseFp.lights.size());
                    return 1;
                }
                for (size_t li = 0; li < fp.lights.size(); ++li) {
                    if (fp.lights[li].color != baseFp.lights[li].color ||
                        fp.lights[li].dir != baseFp.lights[li].dir ||
                        std::abs(fp.lights[li].seconds - baseFp.lights[li].seconds) > 0) {
                        fprintf(stderr, "FAIL: light[%zu] mismatch on %s (got c=%d d=%d s=%d vs c=%d d=%d s=%d)\n",
                                li, rs.tag,
                                (int)fp.lights[li].color, (int)fp.lights[li].dir, fp.lights[li].seconds,
                                (int)baseFp.lights[li].color, (int)baseFp.lights[li].dir, baseFp.lights[li].seconds);
                        return 1;
                    }
                }
                if (td.active != baseTd.active || std::abs(td.cardW - baseTd.cardW) > 8) {
                    fprintf(stderr, "FAIL: turn card extraction mismatch on %s (active=%d w=%d vs active=%d w=%d)\n",
                            rs.tag, td.active, td.cardW, baseTd.active, baseTd.cardW);
                    return 1;
                }
            }
        }

        // Also verify Right-Hand CarPlay Dock auto-remapping!
        if (fc.isAmapNav) {
            std::vector<uint8_t> rhdRgba;
            makeRightHandDockFrame(orig, rhdRgba);
            FramePerception rhdFp = det.analyzeRGBA(rhdRgba.data(), 1920, 720, false);
            TurnGuidanceData rhdTd = HudCanvasRenderer::extractTurnCardFromAmap(rhdRgba.data(), 1920, 720, rhdFp.mode, &rhdFp);
            printf("  [1920x720 Right-Hand Dock    ] rightDock=%d mode=%d dist=%dm lanes=%zu lights=%zu card=%dx%d\n",
                   rhdFp.rightHandDock ? 1 : 0, (int)rhdFp.mode, rhdFp.turnDistanceMeters,
                   rhdFp.laneBar.lanes.size(), rhdFp.lights.size(), rhdTd.cardW, rhdTd.cardH);
            if (!rhdFp.rightHandDock || rhdFp.mode != baseFp.mode ||
                rhdFp.turnDistanceMeters != baseFp.turnDistanceMeters ||
                rhdFp.laneBar.lanes.size() != baseFp.laneBar.lanes.size() ||
                !rhdTd.active) {
                fprintf(stderr, "FAIL: Right-Hand CarPlay Dock auto-remap failed on %s!\n", fc.label);
                return 1;
            }
        }
    }

    printf("\n=== 2. Testing 12.3\" Compact CarPlay Layout (6GT/5er/X5), Split-Screen Dashboard, & Daytime Light Card ===\n");
    {
        // (A) Real-car 10.25" Split-Screen Idle Quick-Destination ("在家附近 / 公司" + Music Album Art) MUST reject!
        const char* splitIdleCases[] = {
            "session_20261217_011532/frame_000022_20261217_011556_911.jpg",
            "session_20261214_094036/frame_000060_20261214_094140_278.jpg",
        };
        for (const char* rel : splitIdleCases) {
            std::string p = std::string(datasetRoot) + "/" + rel;
            ImageBuf idleImg;
            if (!idleImg.load(p.c_str())) continue;
            FramePerception ifp = det.analyzeRGBA(idleImg.rgba.data(), idleImg.w, idleImg.h, false);
            printf("  [Split Idle Quick-Dest %s] mode=%d lights=%zu\n", rel, (int)ifp.mode, ifp.lights.size());
            if (ifp.mode != SceneMode::NotAmap || !ifp.lights.empty()) {
                fprintf(stderr, "FAIL: Split-screen idle quick-dest card was NOT rejected (%s: mode=%d lights=%zu)!\n",
                        rel, (int)ifp.mode, ifp.lights.size());
                return 1;
            }
        }

        // (A2) Real-car Split-Screen Active Navigation frames across 3 real sessions (`690米 + 3 lanes`, `238米 + 7 lanes`, `503米 + 5 lanes` + pink/blue/white album covers)!
        struct RealSplitNavCase { const char* rel; int expDist; int expLanes; int minLights; };
        const RealSplitNavCase realSplitNav[] = {
            {"session_20261213_082838/frame_000249_20261213_083250_340.jpg", 690, 3, 1},
            {"session_20261216_011456/frame_000455_20261216_012234_690.jpg", 238, 7, 0},
            {"session_20261221_000500/frame_009928_20261221_025106_675.jpg", 503, 5, 1},
            {"session_20261224_012126/frame_000010_20261224_012136_661.jpg", 12,   0, 0},
            {"session_20261224_012126/frame_000080_20261224_012249_668.jpg", 12,   0, 1},
            {"session_20261224_012126/frame_000105_20261224_012314_649.jpg", 7,    0, 1},
            {"session_20261224_012126/frame_000250_20261224_012539_655.jpg", 432,  4, 1},
            {"session_20261224_012126/frame_000380_20261224_012749_652.jpg", 205,  7, 1},
            {"session_20261224_012126/frame_000500_20261224_012950_077.jpg", 1200, 4, 0},
            {"session_20261224_012126/frame_000755_20261224_013405_058.jpg", 567,  0, 0},
            {"session_20261224_012126/frame_000801_20261224_013451_048.jpg", 0,    5, 0},
            {"session_20261224_094142/frame_000240_20261224_094545_581.jpg", 300,  4, 1},
            {"session_20261224_094142/frame_000840_20261224_095548_413.jpg", 245,  5, 1},
        };
        for (const auto& rc : realSplitNav) {
            std::string p = std::string(datasetRoot) + "/" + rc.rel;
            ImageBuf rsImg;
            if (!rsImg.load(p.c_str())) continue;
            FramePerception rfp = det.analyzeRGBA(rsImg.rgba.data(), rsImg.w, rsImg.h, false);
            TurnGuidanceData rtd = HudCanvasRenderer::extractTurnCardFromAmap(rsImg.rgba.data(), rsImg.w, rsImg.h, rfp.mode, &rfp);
            printf("  [Real Split Nav %s] mode=%d splitLayout=%d splitNav=%d darkInk=%d dist=%dm spd=%d lanes=%zu lights=%zu card=%dx%d\n",
                   rc.rel, (int)rfp.mode, rfp.isSplitScreenLayout ? 1 : 0, rfp.isSplitScreenNav ? 1 : 0, rfp.navCardDarkInk ? 1 : 0,
                   rfp.turnDistanceMeters, rfp.visualSpeedKmh, rfp.laneBar.lanes.size(), rfp.lights.size(), rtd.cardW, rtd.cardH);
            if (rfp.mode != SceneMode::AmapNavigating || !rfp.isSplitScreenLayout || !rfp.isSplitScreenNav ||
                rfp.turnDistanceMeters != rc.expDist || (int)rfp.laneBar.lanes.size() != rc.expLanes ||
                (int)rfp.lights.size() < rc.minLights || !rtd.active || rtd.cardH < 154 || rtd.cardH > 198 || rtd.cardW > 380) {
                fprintf(stderr, "FAIL: Real split-screen active nav frame failed (%s)!\n", rc.rel);
                return 1;
            }
        }

        // Load a real 10.25" navigation frame as glyph donor to synthesize realistic 12.3" & Split-Screen active turn cards!
        std::string donorPath = std::string(datasetRoot) + "/session_20261217_104112/frame_001200_20261217_110120_380.jpg";
        ImageBuf donor;
        if (donor.load(donorPath.c_str())) {
            auto setPx = [](std::vector<uint8_t>& buf, int x, int y, uint8_t r, uint8_t g, uint8_t b) {
                if (x < 0 || x >= 1920 || y < 0 || y >= 720) return;
                size_t idx = ((size_t)y * 1920 + x) * 4;
                buf[idx] = r; buf[idx + 1] = g; buf[idx + 2] = b; buf[idx + 3] = 255;
            };
            auto fillRect = [&](std::vector<uint8_t>& buf, int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b) {
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) setPx(buf, x, y, r, g, b);
            };

            // (B) Simulate 12.3" 6GT Fullscreen Navigation (`dock 0..120`, `card 132..672, y=14..242` with 0.84x scaled card + shifted `-132px` speed ball & interval capsule!)
            std::vector<uint8_t> sim123 = donor.rgba;
            // Shift entire map + speed ball + interval capsule + watermark left by 132px, and scale left dock `0..156 -> 0..120` + turn card `160..804, 20..294 -> 132..672, 14..244`!
            fillRect(sim123, 0, 0, 1919, 719, 28, 34, 46);
            for (int y = 0; y < 720; ++y) {
                for (int x = 0; x <= 120; ++x) {
                    int sx = std::clamp(x * 155 / 120, 0, 155);
                    std::memcpy(&sim123[((size_t)y * 1920 + x) * 4], &donor.rgba[((size_t)y * 1920 + sx) * 4], 4);
                }
                for (int x = 121; x < 1788; ++x) {
                    int sx = std::clamp(x + 132, 156, 1919);
                    std::memcpy(&sim123[((size_t)y * 1920 + x) * 4], &donor.rgba[((size_t)y * 1920 + sx) * 4], 4);
                }
            }
            // Clear old shifted card region (`121..690, 0..270`) with dark map sky `(34,40,44)` (`b < r + 4`) and blit 0.84x scaled turn card into `132..672, 14..244`
            fillRect(sim123, 121, 0, 690, 270, 34, 40, 44);
            for (int dy = 14; dy <= 244; ++dy) {
                int sy = std::clamp(20 + (dy - 14) * (294 - 20) / (244 - 14), 20, 294);
                for (int dx = 132; dx <= 672; ++dx) {
                    int sx = std::clamp(160 + (dx - 132) * (804 - 160) / (672 - 132), 160, 804);
                    std::memcpy(&sim123[((size_t)dy * 1920 + dx) * 4], &donor.rgba[((size_t)sy * 1920 + sx) * 4], 4);
                }
            }
            FramePerception fp123 = det.analyzeRGBA(sim123.data(), 1920, 720, false);
            TurnGuidanceData td123 = HudCanvasRenderer::extractTurnCardFromAmap(sim123.data(), 1920, 720, fp123.mode, &fp123);
            printf("  [12.3\" 6GT Fullscreen Sim    ] mode=%d compact123=%d leftX=%d..%d speed=%d cam=%d lanes=%zu card=%dx%d\n",
                   (int)fp123.mode, fp123.isCompact123Layout ? 1 : 0, fp123.navCardLeftX, fp123.navCardRightX,
                   fp123.visualSpeedKmh, fp123.speedLimit.limitKmh,
                   fp123.laneBar.lanes.size(), td123.cardW, td123.cardH);
            if (fp123.mode != SceneMode::AmapNavigating || !fp123.isCompact123Layout ||
                !td123.active || td123.cardH != 144 || fp123.visualSpeedKmh <= 0) {
                fprintf(stderr, "FAIL: 12.3\" 6GT fullscreen simulation failed!\n");
                return 1;
            }

            // (C) Simulate 12.3" & 10.25" Split-Screen Active Turn Cards (both Dark Night Card and Daytime Pearl-White `darkInk` Card + red/green Music Album Art at bottom-right!)
            for (int variant = 0; variant < 3; ++variant) {
                const bool is123 = (variant != 1);
                const bool lightBg = (variant == 2);
                const int tileX0 = is123 ? 1324 : 1202;
                const int mapMaxX = is123 ? 1308 : 1186;
                std::vector<uint8_t> splitSim(1920 * 720 * 4, 255);
                // Left dock (`0..118` or `0..154`)
                for (int y = 0; y < 720; ++y) {
                    int dockMax = is123 ? 118 : 154;
                    for (int x = 0; x <= dockMax; ++x) {
                        int sx = std::clamp(x * 154 / dockMax, 0, 154);
                        std::memcpy(&splitSim[((size_t)y * 1920 + x) * 4], &donor.rgba[((size_t)y * 1920 + sx) * 4], 4);
                    }
                }
                // Left map (`dockMax+4 .. mapMaxX`) + dark wallpaper gutter (`mapMaxX+1 .. tileX0-1`)
                fillRect(splitSim, is123 ? 122 : 158, 16, mapMaxX, 704, lightBg ? 214 : 34, lightBg ? 218 : 42, lightBg ? 224 : 56);
                fillRect(splitSim, mapMaxX + 1, 0, tileX0 - 1, 719, 14, 16, 22);
                // Copy Amap blue plane watermark into split-screen bottom-left (`(156,574)` on 12.3" or `(188,656)` on 10.25")
                int wmDstX = is123 ? 150 : 182, wmDstY = is123 ? 568 : 652;
                for (int wy = 0; wy < 36; ++wy) {
                    for (int wx = 0; wx < 46; ++wx) {
                        std::memcpy(&splitSim[((size_t)(wmDstY + wy) * 1920 + (wmDstX + wx)) * 4],
                                    &donor.rgba[((size_t)(658 + wy) * 1920 + (830 + wx)) * 4], 4);
                    }
                }
                // Top-right active turn card (`tileX0..1902, y=20..346`)
                fillRect(splitSim, tileX0, 20, 1902, 346, lightBg ? 242 : 24, lightBg ? 244 : 32, lightBg ? 248 : 46);
                // Copy maneuver arrow + distance + road name from `donor` (`188..740, 36..202`) into `tileX0 + 18 .., 28..194`
                for (int sy = 36; sy <= 202; ++sy) {
                    for (int sx = 188; sx <= 720; ++sx) {
                        int dx = tileX0 + 18 + (sx - 188);
                        int dy = 28 + (sy - 36);
                        if (dx >= 1894) continue;
                        const uint8_t* sp = &donor.rgba[((size_t)sy * 1920 + sx) * 4];
                        int slum = (sp[0] * 77 + sp[1] * 150 + sp[2] * 29) >> 8;
                        bool isGreen = (sp[1] >= 95 && (int)sp[1] - (int)sp[0] >= 40);
                        if (isGreen) {
                            setPx(splitSim, dx, dy, sp[0], sp[1], sp[2]);
                        } else if (slum >= 95) {
                            if (lightBg) {
                                uint8_t inkV = (uint8_t)std::clamp(255 - slum, 18, 90);
                                setPx(splitSim, dx, dy, inkV, inkV, (uint8_t)std::min(255, inkV + 8));
                            } else {
                                setPx(splitSim, dx, dy, sp[0], sp[1], sp[2]);
                            }
                        }
                    }
                }
                // Horizontal dark seam `y = 347..363` + bottom-right Music Card `y = 364..700` WITH decoys (bright red/green circles like traffic lights!)
                fillRect(splitSim, tileX0, 347, 1902, 363, 12, 14, 18);
                fillRect(splitSim, tileX0, 364, 1902, 700, 28, 32, 40);
                for (int y = 410; y <= 466; ++y) {
                    for (int x = tileX0 + 60; x <= tileX0 + 116; ++x) {
                        int ddx = x - (tileX0 + 88), ddy = y - 438;
                        if (ddx * ddx + ddy * ddy <= 24 * 24) setPx(splitSim, x, y, 235, 32, 36); // Red album circle decoy!
                    }
                    for (int x = tileX0 + 150; x <= tileX0 + 206; ++x) {
                        int ddx = x - (tileX0 + 178), ddy = y - 438;
                        if (ddx * ddx + ddy * ddy <= 24 * 24) setPx(splitSim, x, y, 22, 215, 95); // Green album circle decoy!
                    }
                }

                FramePerception sfp = det.analyzeRGBA(splitSim.data(), 1920, 720, false);
                TurnGuidanceData stdTd = HudCanvasRenderer::extractTurnCardFromAmap(splitSim.data(), 1920, 720, sfp.mode, &sfp);
                printf("  [Split Active Nav v%d (%s/%s)] mode=%d split=%d compact123=%d darkInk=%d dist=%dm lights=%zu card=%dx%d\n",
                       variant, is123 ? "12.3" : "10.25", lightBg ? "LightCard" : "DarkCard",
                       (int)sfp.mode, sfp.isSplitScreenNav ? 1 : 0, sfp.isCompact123Layout ? 1 : 0,
                       sfp.navCardDarkInk ? 1 : 0, sfp.turnDistanceMeters, sfp.lights.size(),
                       stdTd.cardW, stdTd.cardH);
                if (sfp.mode != SceneMode::AmapNavigating || !sfp.isSplitScreenNav ||
                    sfp.isCompact123Layout != is123 || sfp.navCardDarkInk != lightBg ||
                    !sfp.lights.empty() || !stdTd.active || (stdTd.cardH != 162 && stdTd.cardH != 206)) {
                    fprintf(stderr, "FAIL: Split-screen active nav variant %d failed!\n", variant);
                    return 1;
                }
            }
        }
    }

    // 7. Test `ClusterRenderClient::parseHudTargetSize` & adaptive HUD rendering across `800x480` (G-series ID7),
    //    `480x240` (F40/F44 combiner HUD), and `353x203` (iDrive 8 HUD)!
    printf("\n=== 7. Testing Adaptive HUD Hardware Targets (800x480 ID7, 480x240 F40/F44, 353x203 ID8) ===\n");
    {
        struct TargetParseCase { const char* targets; bool ok; int w; int h; };
        const TargetParseCase tcases[] = {
            {"map:1088x480,panel:1920x720,hud:800x480", true, 800, 480},
            {"map:1088x480,panel:1920x720,hud:480x240", true, 480, 240},
            {"map:874x749,hud:353x203,guide:702x213,widget:2240x896,popup:2240x896", true, 353, 203},
            {"hud:640x320", true, 640, 320},
            {"map:1088x480,panel:1920x720", false, 0, 0},
            {"", false, 0, 0},
        };
        for (const auto& tc : tcases) {
            int tw = 0, th = 0;
            bool ok = ClusterRenderClient::parseHudTargetSize(tc.targets, tw, th);
            if (ok != tc.ok || (ok && (tw != tc.w || th != tc.h))) {
                fprintf(stderr, "FAIL parseHudTargetSize('%s'): got ok=%d %dx%d\n", tc.targets, ok ? 1 : 0, tw, th);
                return 1;
            }
        }
        printf("  PASS (6/6 cluster-render hello target strings parsed accurately)\n");

        std::string donorPath = std::string(datasetRoot) + "/session_20261217_104112/frame_000180_20261217_104419_229.jpg";
        ImageBuf donor;
        HudDisplayState st{};
        TurnGuidanceData td{};
        st.visible = true;
        st.mode = SceneMode::AmapNavigating;
        TrafficLightPhase p1{};
        p1.color = LightColor::Red;
        p1.dir = ArrowDir::Left;
        p1.seconds = 38;
        p1.hasArrowCapsule = true;
        st.lights = {p1};
        st.speedLimit.active = true;
        st.speedLimit.limitKmh = 80;
        st.speedLimit.distanceMeters = 260;
        st.currentSpeedKmh = 76;
        st.engineRpm = 2150;
        std::snprintf(st.gearText, sizeof(st.gearText), "D6");
        st.throttlePct = 34;
        st.oilTempC = 95;
        st.coolantTempC = 90;
        st.latAccelMg = 220;
        st.lonAccelMg = 150;
        if (donor.load(donorPath.c_str())) {
            FramePerception dfp = det.analyzeRGBA(donor.rgba.data(), donor.w, donor.h, false);
            td = HudCanvasRenderer::extractTurnCardFromAmap(donor.rgba.data(), donor.w, donor.h, dfp.mode, &dfp);
            st.laneBar = dfp.laneBar;
        }

        struct HudHwSpec { int w; int h; bool id8; const char* name; };
        const HudHwSpec hwSpecs[] = {
            {800, 480, false, "800x480 (G20/G22/G30/G05/G80 Standard ID7 HUD)"},
            {480, 240, false, "480x240 (1er F40 / 2er F44 Combiner HUD)"},
            {353, 203, true,  "353x203 (iDrive 8 MGU21 HUD)"},
            {353, 173, true,  "353x173 (iDrive 8 Compact HUD View)"},
        };
        for (const auto& hw : hwSpecs) {
            HudLayoutConfig lcfg;
            lcfg.canvasW = hw.w;
            lcfg.canvasH = hw.h;
            lcfg.isIdrive8 = hw.id8;
            std::vector<uint8_t> outBuf;
            HudCanvasRenderer::renderHud800x480(st, td, lcfg, outBuf);
            if (outBuf.size() != (size_t)hw.w * hw.h * 4) {
                fprintf(stderr, "FAIL: HUD %s buffer size mismatch!\n", hw.name);
                return 1;
            }
            int litPx = 0, minX = hw.w, maxX = -1, minY = hw.h, maxY = -1;
            for (int y = 0; y < hw.h; ++y) {
                for (int x = 0; x < hw.w; ++x) {
                    uint8_t a = outBuf[((size_t)y * hw.w + x) * 4 + 3];
                    if (a >= 16) {
                        litPx++;
                        if (x < minX) minX = x;
                        if (x > maxX) maxX = x;
                        if (y < minY) minY = y;
                        if (y > maxY) maxY = y;
                    }
                }
            }
            printf("  [%s] litPx=%d bbox=[%d..%d, %d..%d] inside %dx%d\n",
                   hw.name, litPx, minX, maxX, minY, maxY, hw.w, hw.h);
            if (litPx < 600 || minX < 0 || maxX >= hw.w || minY < 0 || maxY >= hw.h) {
                fprintf(stderr, "FAIL: HUD %s rendered out of bounds or empty!\n", hw.name);
                return 1;
            }
            if (hw.w < 800) {
                // Verify all 4 quadrants of the compact HUD canvas contain active HUD elements (Zone A top-left, Zone B top-right, Zone C bottom-left, Zone D bottom-right)
                int qTL = 0, qTR = 0, qBL = 0, qBR = 0;
                for (int y = 0; y < hw.h; ++y) {
                    for (int x = 0; x < hw.w; ++x) {
                        if (outBuf[((size_t)y * hw.w + x) * 4 + 3] >= 24) {
                            bool left = (x < hw.w / 2);
                            bool top  = (y < hw.h / 2);
                            if (left && top) qTL++;
                            else if (!left && top) qTR++;
                            else if (left && !top) qBL++;
                            else qBR++;
                        }
                    }
                }
                if (qTL < 100 || (td.active && qTR < 100) || qBL < 80 || qBR < 60) {
                    fprintf(stderr, "FAIL: Compact HUD %s missing quadrant content (TL=%d TR=%d BL=%d BR=%d)!\n",
                            hw.name, qTL, qTR, qBL, qBR);
                    return 1;
                }
            }
        }
    }

    // 8. End-to-end Unix Domain Socket IPC test simulating `cluster-render` Protocol v1:
    //    Verifies `800x480` initial hello -> `hud_slot = auto` disconnect & reconnect as `480x240` (F40) -> `353x203` (ID8),
    //    including whole-frame upload and sub-rect dirty upload!
    printf("\n=== 8. Testing ClusterRenderClient Live Unix Socket Handshake & Auto-Resize (800x480 -> 480x240 -> 353x203) ===\n");
    {
        std::string sockPath = "/tmp/test_cr_hud_" + std::to_string(::getpid()) + ".sock";
        ::unlink(sockPath.c_str());
        int srv = ::socket(AF_UNIX, SOCK_STREAM, 0);
        assert(srv >= 0);
        struct sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::strncpy(addr.sun_path, sockPath.c_str(), sizeof(addr.sun_path) - 1);
        assert(::bind(srv, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0);
        assert(::listen(srv, 4) == 0);

        auto sendServerJson = [](int cfd, const std::string& body) {
            std::vector<uint8_t> pkt(5 + body.size());
            uint32_t len = (uint32_t)(body.size() + 1);
            pkt[0] = len & 0xff; pkt[1] = (len >> 8) & 0xff; pkt[2] = (len >> 16) & 0xff; pkt[3] = (len >> 24) & 0xff;
            pkt[4] = 0x4a; // 'J'
            std::memcpy(pkt.data() + 5, body.data(), body.size());
            ssize_t n = ::send(cfd, pkt.data(), pkt.size(), 0);
            assert(n == (ssize_t)pkt.size());
        };
        auto readClientMsg = [](int cfd, uint8_t& outType, std::vector<uint8_t>& outBody) -> bool {
            uint8_t hdr[5];
            size_t got = 0;
            while (got < 5) {
                ssize_t n = ::recv(cfd, hdr + got, 5 - got, 0);
                if (n <= 0) return false;
                got += (size_t)n;
            }
            uint32_t len = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) | ((uint32_t)hdr[2] << 16) | ((uint32_t)hdr[3] << 24);
            outType = hdr[4];
            outBody.resize(len - 1);
            size_t bgot = 0;
            while (bgot < outBody.size()) {
                ssize_t n = ::recv(cfd, outBody.data() + bgot, outBody.size() - bgot, 0);
                if (n <= 0) return false;
                bgot += (size_t)n;
            }
            return true;
        };

        ClusterRenderClient cli(sockPath, "xu_amap_hud");
        struct SimStage { const char* backend; const char* targets; int expW; int expH; };
        const SimStage stages[] = {
            {"id7", "map:1088x480,panel:1920x720,hud:800x480", 800, 480},
            {"id7", "map:1088x480,panel:1920x720,hud:480x240", 480, 240}, // F40 auto-slot move!
            {"id8", "map:874x749,hud:353x203,guide:702x213",   353, 203}, // iDrive 8 HUD!
        };
        int64_t fakeNow = 2000;
        for (const auto& stg : stages) {
            fakeNow += 2000;
            cli.tick(fakeNow);
            int cfd = ::accept(srv, nullptr, nullptr);
            assert(cfd >= 0);
            int rcvBuf = 2 * 1024 * 1024;
            ::setsockopt(cfd, SOL_SOCKET, SO_RCVBUF, &rcvBuf, sizeof(rcvBuf));

            uint8_t mtype = 0;
            std::vector<uint8_t> mbody;
            assert(readClientMsg(cfd, mtype, mbody) && mtype == 0x4a); // client `hello`
            std::string helloEv = std::string("{\"ev\":\"hello\",\"proto\":1,\"backend\":\"") + stg.backend +
                                  "\",\"targets\":\"" + stg.targets + "\"}";
            sendServerJson(cfd, helloEv);
            ::usleep(5000);
            cli.tick(fakeNow + 10);

            assert(cli.isConnected());
            assert(cli.backend() == stg.backend);
            assert(cli.hudWidth() == stg.expW && cli.hudHeight() == stg.expH);

            // Frame 1: Whole-frame upload at `expW x expH`
            std::vector<uint8_t> frame((size_t)stg.expW * stg.expH * 4, 0);
            frame[((size_t)12 * stg.expW + 20) * 4 + 1] = 220;
            frame[((size_t)12 * stg.expW + 20) * 4 + 3] = 255;
            cli.updateHudLayer(true, frame.data(), stg.expW, stg.expH, true);

            assert(readClientMsg(cfd, mtype, mbody) && mtype == 0x4a); // `op: layer`
            std::string layerJson(reinterpret_cast<const char*>(mbody.data()), mbody.size());
            std::string expSizeFrag = "\"w\":" + std::to_string(stg.expW) + ",\"h\":" + std::to_string(stg.expH);
            assert(layerJson.find(expSizeFrag) != std::string::npos);

            assert(readClientMsg(cfd, mtype, mbody) && mtype == 0x46); // `F` whole frame
            assert(mbody.size() == 14 + (size_t)stg.expW * stg.expH * 4);
            assert(readClientMsg(cfd, mtype, mbody) && mtype == 0x4a); // `op: set visible:1`

            // Frame 2: Change 1 pixel at `y = 14` (outside `80..410` on compact HUDs!) -> must emit 1x1 dirty rect!
            frame[((size_t)14 * stg.expW + 22) * 4 + 0] = 250;
            frame[((size_t)14 * stg.expW + 22) * 4 + 3] = 255;
            if (stg.expH == 480) {
                // On 800x480 optical window is `80..410`, so place test pixel at `y = 120`
                frame[((size_t)120 * stg.expW + 200) * 4 + 0] = 250;
                frame[((size_t)120 * stg.expW + 200) * 4 + 3] = 255;
            }
            cli.updateHudLayer(true, frame.data(), stg.expW, stg.expH, true);
            assert(readClientMsg(cfd, mtype, mbody) && mtype == 0x46); // `F` dirty rect (22 + 4 = 26 bytes!)
            assert(mbody.size() == 14 + 8 + 4);

            printf("  [IPC Stage %s %dx%d] hello -> layer(%dx%d) -> whole(%zu B) -> dirty(1x1, %zu B) PASS\n",
                   stg.backend, stg.expW, stg.expH, stg.expW, stg.expH,
                   14 + (size_t)stg.expW * stg.expH * 4, mbody.size());
            ::close(cfd);
            ::usleep(5000);
            cli.tick(fakeNow + 20); // observe disconnect cleanly
            assert(!cli.isConnected());
        }
        ::close(srv);
        ::unlink(sockPath.c_str());
    }

    printf("\n=== 8. Testing v0.8.4 No-Lane Card Stability, Updated Amap Cruise & Wallpaper-Agnostic Night Split-Screen ===\n");
    {
        // (a) Verify `session_20261225_072850` no-lane single-compartment card (`f0428` vs `f0429`) NEVER suffers rounded-corner sky bleed!
        ImageBuf f428, f429;
        std::string p428 = std::string(datasetRoot) + "/session_20261225_072850/frame_000428_20261225_073720_961.jpg";
        std::string p429 = std::string(datasetRoot) + "/session_20261225_072850/frame_000429_20261225_073721_983.jpg";
        if (f428.load(p428.c_str()) && f429.load(p429.c_str())) {
            FramePerception fp1 = det.analyzeRGBA(f428.rgba.data(), f428.w, f428.h, true);
            FramePerception fp2 = det.analyzeRGBA(f429.rgba.data(), f429.w, f429.h, true);
            TurnGuidanceData td1 = HudCanvasRenderer::extractTurnCardFromAmap(f428.rgba.data(), f428.w, f428.h, fp1.mode, &fp1);
            TurnGuidanceData td2 = HudCanvasRenderer::extractTurnCardFromAmap(f429.rgba.data(), f429.w, f429.h, fp2.mode, &fp2);
            printf("  [No-lane corner-bleed regression] f428=%dx%d vs f429=%dx%d (hasLane=%d,%d)\n",
                   td1.cardW, td1.cardH, td2.cardW, td2.cardH, fp1.cardHasLaneCompartment ? 1 : 0, fp2.cardHasLaneCompartment ? 1 : 0);
            assert(td1.active && td2.active);
            assert(td1.cardW <= 360 && td2.cardW <= 360);
            assert(td1.cardW == td2.cardW && td1.cardH == td2.cardH);
        }

        // (b) Verify updated Dec 25 Amap Cruise UI (`f0050`, `f0138`, `f0900` — circular speed ball + Eagle-Eye shield + dual lights)
        for (const char* rel : {
            "session_20261225_072850/frame_000050_20261225_072955_922.jpg",
            "session_20261225_072850/frame_000138_20261225_073152_021.jpg",
            "session_20261225_072850/frame_000900_20261225_074603_189.jpg"
        }) {
            ImageBuf cr;
            std::string full = std::string(datasetRoot) + "/" + rel;
            if (cr.load(full.c_str())) {
                FramePerception cfp = det.analyzeRGBA(cr.rgba.data(), cr.w, cr.h, true);
                printf("  [Updated Cruise UI] %s -> mode=%d lights=%zu\n", rel, (int)cfp.mode, cfp.lights.size());
                assert(cfp.mode == SceneMode::AmapCruise);
            }
        }

        // (c) Verify Wallpaper-Agnostic Night Split-Screen (pure-black, red-tinted, teal-tinted CarPlay wallpapers)
        ImageBuf spNight;
        std::string spPath = std::string(datasetRoot) + "/session_20261224_094142/frame_000150_20261224_094415_592.jpg";
        if (spNight.load(spPath.c_str())) {
            struct WpTint { const char* name; int rAdd; int gAdd; int bAdd; bool pureBlackGutter; };
            const WpTint tints[] = {
                {"Pure-black CarPlay night", -32, -32, -46, true},
                {"iOS Crimson-red night",    +36, -12, -24, false},
                {"iOS Teal-emerald night",   -16, +26, +18, false},
            };
            for (const auto& wt : tints) {
                std::vector<uint8_t> mod = spNight.rgba;
                for (int y = 0; y < spNight.h; ++y) {
                    for (int x = 1186; x < spNight.w; ++x) {
                        uint8_t* p = &mod[((size_t)y * spNight.w + x) * 4];
                        int lum = (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8;
                        if (lum <= 115) {
                            bool inGut = (x <= 1199) || (x >= 1903) || (y <= 17) || (y >= 354 && y <= 366) || (y >= 703);
                            if (wt.pureBlackGutter && inGut) {
                                p[0] = 2; p[1] = 2; p[2] = 3;
                            } else {
                                p[0] = (uint8_t)std::clamp((int)p[0] + wt.rAdd, wt.pureBlackGutter ? 16 : 0, 128);
                                p[1] = (uint8_t)std::clamp((int)p[1] + wt.gAdd, wt.pureBlackGutter ? 16 : 0, 128);
                                p[2] = (uint8_t)std::clamp((int)p[2] + wt.bAdd, wt.pureBlackGutter ? 18 : 0, 136);
                            }
                        }
                    }
                }
                FramePerception mfp = det.analyzeRGBA(mod.data(), spNight.w, spNight.h, true);
                TurnGuidanceData mtd = HudCanvasRenderer::extractTurnCardFromAmap(mod.data(), spNight.w, spNight.h, mfp.mode, &mfp);
                printf("  [Night Wallpaper '%s'] mode=%d split=%d dist=%dm card=%dx%d\n",
                       wt.name, (int)mfp.mode, mfp.isSplitScreenNav ? 1 : 0, mfp.turnDistanceMeters, mtd.cardW, mtd.cardH);
                assert(mfp.mode == SceneMode::AmapNavigating && mfp.isSplitScreenNav && mtd.active && mtd.cardH == 162);
            }
        }
    }

    printf("\nALL MULTI-RESOLUTION, 12.3\"/10.25\" DPI, SPLIT-SCREEN, DOCK-ORIENTATION & ADAPTIVE HUD HARDWARE TESTS PASSED!\n");
    return 0;
}
