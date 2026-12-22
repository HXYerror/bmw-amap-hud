#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#include "../src/amap_vision.h"
#include "../src/hud_tracker.h"
#include "../src/hud_renderer.h"
#include <cstdlib>
#include <dirent.h>
#include <sys/stat.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace amap_hud;

struct ImageBuf {
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    bool load(const char* path) {
        struct stat st{};
        if (stat(path, &st) != 0 || st.st_size < 1024) return false;
        CFStringRef cf = CFStringCreateWithCString(nullptr, path, kCFStringEncodingUTF8);
        CFURLRef url = CFURLCreateWithFileSystemPath(nullptr, cf, kCFURLPOSIXPathStyle, false);
        CFRelease(cf);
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

static int64_t parseTsMs(const std::string& name, size_t idx) {
    int fno = 0, ymd = 0, hms = 0, ms = 0;
    if (sscanf(name.c_str(), "frame_%d_%d_%d_%d", &fno, &ymd, &hms, &ms) == 4) {
        int hh = hms / 10000, mm = (hms / 100) % 100, ss = hms % 100;
        return ((int64_t)hh * 3600 + (int64_t)mm * 60 + (int64_t)ss) * 1000 + ms;
    }
    return (int64_t)idx * 1000;
}

static void appendLightVec(std::string& out, const std::vector<TrafficLightPhase>& ls) {
    out += "[";
    char buf[128];
    for (size_t i = 0; i < ls.size(); ++i) {
        const auto& l = ls[i];
        snprintf(buf, sizeof(buf), "%s{\"c\":%d,\"d\":%d,\"s\":%d,\"k\":%s,\"cap\":%s,\"cx\":%d,\"cy\":%d}",
                 i ? "," : "", (int)l.color, (int)l.dir, l.seconds,
                 l.coasting ? "true" : "false", l.hasArrowCapsule ? "true" : "false", l.cx, l.cy);
        out += buf;
    }
    out += "]";
}

int main(int argc, char** argv) {
    const char* dsEnv = std::getenv("AMAP_DATASET_DIR");
    const char* dsRoot = (argc > 1) ? argv[1] : (dsEnv ? dsEnv : "../../dataset");
    const char* manifestPath = (argc > 2) ? argv[2] : "ground_truth.json";
    const char* outPredPath  = (argc > 3) ? argv[3] : "actual_predictions.json";
    DIR* rdp = opendir(dsRoot);
    if (!rdp) return 1;
    std::vector<std::string> sessions;
    while (auto* de = readdir(rdp)) {
        if (strncmp(de->d_name, "session_", 8) == 0) sessions.emplace_back(de->d_name);
    }
    closedir(rdp);
    std::sort(sessions.begin(), sessions.end());

    FILE* mf = fopen(manifestPath, "rb");
    std::string mstr;
    if (mf) {
        fseek(mf, 0, SEEK_END);
        long sz = ftell(mf);
        fseek(mf, 0, SEEK_SET);
        mstr.resize((size_t)sz);
        fread(mstr.data(), 1, (size_t)sz, mf);
        fclose(mf);
    }
    std::map<std::string, std::vector<bool>> wanted;
    if (!mstr.empty()) {
        NSData* jdata = [NSData dataWithBytesNoCopy:mstr.data() length:mstr.size() freeWhenDone:NO];
        id rootObj = [NSJSONSerialization JSONObjectWithData:jdata options:0 error:nil];
        if ([rootObj isKindOfClass:[NSDictionary class]]) {
            NSDictionary* dict = (NSDictionary*)rootObj;
            NSArray* items = dict[@"items"];
            if ([items isKindOfClass:[NSArray class]]) {
                for (NSDictionary* it in items) {
                    if (![it isKindOfClass:[NSDictionary class]]) continue;
                    NSString* s = it[@"session"];
                    NSNumber* idxN = it[@"idx"];
                    if (s && idxN) {
                        std::string sname = [s UTF8String];
                        int idx = [idxN intValue];
                        if (idx >= 0) {
                            if ((int)wanted[sname].size() <= idx) wanted[sname].resize((size_t)idx + 1, false);
                            wanted[sname][(size_t)idx] = true;
                        }
                    }
                }
            }
            NSArray* sheets = dict[@"sheets"];
            if ([sheets isKindOfClass:[NSArray class]]) {
                for (NSDictionary* sh in sheets) {
                    NSArray* frs = sh[@"frames"];
                    if (![frs isKindOfClass:[NSArray class]]) continue;
                    for (NSDictionary* it in frs) {
                        NSString* s = it[@"session"];
                        NSNumber* idxN = it[@"idx"];
                        if (s && idxN) {
                            std::string sname = [s UTF8String];
                            int idx = [idxN intValue];
                            if (idx >= 0) {
                                if ((int)wanted[sname].size() <= idx) wanted[sname].resize((size_t)idx + 1, false);
                                wanted[sname][(size_t)idx] = true;
                            }
                        }
                    }
                }
            }
        }
    }

    std::vector<std::string> activeSessions;
    for (const auto& s : sessions) {
        if (wanted.find(s) != wanted.end()) activeSessions.push_back(s);
    }

    std::vector<std::vector<std::string>> sessionRecords(activeSessions.size());
    std::atomic<size_t> nextIdx{0};
    std::atomic<size_t> totalProcessed{0};

    unsigned nThreads = std::clamp(std::thread::hardware_concurrency(), 2u, 8u);
    std::vector<std::thread> workers;
    for (unsigned t = 0; t < nThreads; ++t) {
        workers.emplace_back([&]() {
            while (true) {
                size_t si = nextIdx.fetch_add(1);
                if (si >= activeSessions.size()) break;
                const std::string& sname = activeSessions[si];
                std::string sdir = std::string(dsRoot) + "/" + sname;
                DIR* dp = opendir(sdir.c_str());
                if (!dp) continue;
                std::vector<std::string> fs;
                while (auto* de = readdir(dp)) {
                    if (strncmp(de->d_name, "frame_", 6) == 0 && strstr(de->d_name, ".jpg")) {
                        std::string p = sdir + "/" + de->d_name;
                        struct stat st{};
                        if (stat(p.c_str(), &st) == 0 && st.st_size >= 1024) fs.emplace_back(de->d_name);
                    }
                }
                closedir(dp);
                std::sort(fs.begin(), fs.end());

                AmapVisionDetector det;
                HudTemporalTracker trk;
                ImageBuf im;
                int64_t t0 = -1, prevTs = -1000;
                const auto& wvec = wanted[sname];

                for (size_t i = 0; i < fs.size(); ++i) {
                    @autoreleasepool {
                        std::string p = sdir + "/" + fs[i];
                        if (!im.load(p.c_str())) continue;
                        totalProcessed.fetch_add(1, std::memory_order_relaxed);
                        int64_t rts = parseTsMs(fs[i], i);
                        if (t0 < 0) t0 = rts;
                        int64_t ts = rts - t0;
                        if (ts <= prevTs) ts = prevTs + 250;

                        FramePerception raw = det.analyzeRGBA(im.rgba.data(), im.w, im.h, false);
                        HudDisplayState trkSt = trk.update(raw, ts, raw.visualSpeedKmh, true);
                        prevTs = ts;

                        if (i < wvec.size() && wvec[i]) {
                            char hdr[1024];
                            snprintf(hdr, sizeof(hdr),
                                     "  {\"session\":\"%s\",\"idx\":%zu,\"file\":\"%s\",\"theme\":%d,"
                                     "\"raw_mode\":%d,\"trk_mode\":%d,"
                                     "\"sliding\":%s,\"junc\":%s,"
                                     "\"raw_dist\":%d,\"trk_dist\":%d,"
                                     "\"raw_lanes\":%zu,\"trk_lanes\":%zu,"
                                     "\"raw_spd\":%d,\"trk_spd\":%d,"
                                     "\"raw_ball_red\":%s,\"trk_ball_red\":%s,"
                                     "\"raw_road_lim\":%d,\"trk_road_lim\":%d,"
                                     "\"raw_cam\":{\"on\":%s,\"lim\":%d,\"dist\":%d,\"iv\":%s},"
                                     "\"trk_cam\":{\"on\":%s,\"lim\":%d,\"dist\":%d,\"iv\":%s},"
                                     "\"raw_iv\":{\"on\":%s,\"red\":%s,\"lim\":%d,\"avg\":%d,\"rem\":%d},"
                                     "\"trk_iv\":{\"on\":%s,\"red\":%s,\"lim\":%d,\"avg\":%d,\"rem\":%d},"
                                     "\"raw_lights\":",
                                     sname.c_str(), i, fs[i].c_str(), (int)raw.theme,
                                     (int)raw.mode, (int)trkSt.mode,
                                     raw.turnCardTransitioning ? "true" : "false",
                                     trkSt.junctionDetail.active ? "true" : "false",
                                     raw.turnDistanceMeters, trkSt.turnDistanceMeters,
                                     raw.laneBar.lanes.size(), trkSt.laneBar.lanes.size(),
                                     raw.visualSpeedKmh, trkSt.currentSpeedKmh,
                                     raw.speedBallOverspeed ? "true" : "false", trkSt.speedBallOverspeed ? "true" : "false",
                                     raw.roadLimitKmh, trkSt.roadLimitKmh,
                                     raw.speedLimit.active ? "true" : "false", raw.speedLimit.limitKmh, raw.speedLimit.distanceMeters, raw.speedLimit.isIntervalZone ? "true" : "false",
                                     trkSt.speedLimit.active ? "true" : "false", trkSt.speedLimit.limitKmh, trkSt.speedLimit.distanceMeters, trkSt.speedLimit.isIntervalZone ? "true" : "false",
                                     raw.intervalSpeed.active ? "true" : "false", raw.intervalSpeed.isOverspeedRed ? "true" : "false", raw.intervalSpeed.limitKmh, raw.intervalSpeed.avgSpeedKmh, raw.intervalSpeed.remainingMeters,
                                     trkSt.intervalSpeed.active ? "true" : "false", trkSt.intervalSpeed.isOverspeedRed ? "true" : "false", trkSt.intervalSpeed.limitKmh, trkSt.intervalSpeed.avgSpeedKmh, trkSt.intervalSpeed.remainingMeters);
                            std::string rec(hdr);
                            appendLightVec(rec, raw.lights);
                            rec += ",\"trk_lights\":";
                            appendLightVec(rec, trkSt.lights);
                            rec += "}";
                            sessionRecords[si].push_back(std::move(rec));
                        }
                    }
                }
            }
        });
    }
    for (auto& th : workers) th.join();

    FILE* outFp = fopen(outPredPath, "w");
    fprintf(outFp, "[\n");
    bool first = true;
    size_t exported = 0;
    for (const auto& vec : sessionRecords) {
        for (const auto& r : vec) {
            fprintf(outFp, "%s%s", first ? "" : ",\n", r.c_str());
            first = false;
            exported++;
        }
    }
    fprintf(outFp, "\n]\n");
    fclose(outFp);
    printf("Exported %zu sampled predictions across %zu total sequential frames (%u threads).\n",
           exported, totalProcessed.load(), nThreads);
    return 0;
}
