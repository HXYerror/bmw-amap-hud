#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>

#include "../src/amap_vision.h"
#include "../src/hud_tracker.h"
#include "../src/hud_renderer.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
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
        };
        for (const auto& rc : realSplitNav) {
            std::string p = std::string(datasetRoot) + "/" + rc.rel;
            ImageBuf rsImg;
            if (!rsImg.load(p.c_str())) continue;
            FramePerception rfp = det.analyzeRGBA(rsImg.rgba.data(), rsImg.w, rsImg.h, false);
            TurnGuidanceData rtd = HudCanvasRenderer::extractTurnCardFromAmap(rsImg.rgba.data(), rsImg.w, rsImg.h, rfp.mode, &rfp);
            printf("  [Real Split Nav %s] mode=%d split=%d darkInk=%d dist=%dm lanes=%zu lights=%zu card=%dx%d\n",
                   rc.rel, (int)rfp.mode, rfp.isSplitScreenNav ? 1 : 0, rfp.navCardDarkInk ? 1 : 0,
                   rfp.turnDistanceMeters, rfp.laneBar.lanes.size(), rfp.lights.size(), rtd.cardW, rtd.cardH);
            if (rfp.mode != SceneMode::AmapNavigating || !rfp.isSplitScreenNav ||
                rfp.turnDistanceMeters != rc.expDist || (int)rfp.laneBar.lanes.size() != rc.expLanes ||
                (int)rfp.lights.size() < rc.minLights || !rtd.active || rtd.cardH != 162 || rtd.cardW > 360) {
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

    printf("\nALL MULTI-RESOLUTION, 12.3\"/10.25\" DPI, SPLIT-SCREEN & DOCK-ORIENTATION TESTS PASSED!\n");
    return 0;
}
