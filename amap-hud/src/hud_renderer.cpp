#include "hud_renderer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace amap_hud {
namespace {

struct Color { uint8_t r, g, b, a; };

class Surface {
public:
    int w, h;
    std::vector<uint8_t>& buf;

    Surface(int width, int height, std::vector<uint8_t>& b) : w(width), h(height), buf(b) {
        buf.assign((size_t)w * h * 4, 0);
    }

    inline void blendPx(int x, int y, Color c) {
        if (x < 0 || x >= w || y < 0 || y >= h || c.a == 0) return;
        uint8_t* dst = &buf[((size_t)y * w + x) * 4];
        if (c.a == 255 || dst[3] == 0) {
            dst[0] = c.r; dst[1] = c.g; dst[2] = c.b; dst[3] = c.a;
            return;
        }
        int inv = 255 - c.a;
        dst[0] = (uint8_t)((c.r * c.a + dst[0] * inv) / 255);
        dst[1] = (uint8_t)((c.g * c.a + dst[1] * inv) / 255);
        dst[2] = (uint8_t)((c.b * c.a + dst[2] * inv) / 255);
        dst[3] = (uint8_t)std::min(255, (int)c.a + (dst[3] * inv) / 255);
    }

    void fillRoundRect(int x0, int y0, int rw, int rh, int rad, Color c) {
        for (int dy = 0; dy < rh; ++dy) {
            for (int dx = 0; dx < rw; ++dx) {
                int cx = dx < rad ? (rad - dx) : (dx >= rw - rad ? (dx - (rw - rad - 1)) : 0);
                int cy = dy < rad ? (rad - dy) : (dy >= rh - rad ? (dy - (rh - rad - 1)) : 0);
                if (cx > 0 && cy > 0) {
                    float d = std::sqrt((float)(cx * cx + cy * cy));
                    if (d > rad + 0.5f) continue;
                    if (d > rad - 0.5f) {
                        Color edge = c;
                        edge.a = (uint8_t)(c.a * (rad + 0.5f - d));
                        blendPx(x0 + dx, y0 + dy, edge);
                        continue;
                    }
                }
                blendPx(x0 + dx, y0 + dy, c);
            }
        }
    }

    // Crisp anti-aliased hollow rounded-rectangle border (`thickness` px wide) with zero bright block glare on HUD!
    void drawRoundRectBorder(int x0, int y0, int rw, int rh, float rad, float thickness, Color c) {
        float halfW = rw * 0.5f, halfH = rh * 0.5f;
        float r = std::clamp(rad, 1.0f, std::min(halfW, halfH));
        float bx = halfW - r, by = halfH - r;
        float midX = x0 + (rw - 1) * 0.5f, midY = y0 + (rh - 1) * 0.5f;
        for (int dy = -1; dy <= rh; ++dy) {
            for (int dx = -1; dx <= rw; ++dx) {
                float qx = std::abs((x0 + dx) - midX) - bx;
                float qy = std::abs((y0 + dy) - midY) - by;
                float outD = std::hypot(std::max(qx, 0.0f), std::max(qy, 0.0f)) + std::min(std::max(qx, qy), 0.0f) - r;
                // Border occupies `outD in [-thickness, 0.0]`
                if (outD > 0.65f || outD < -thickness - 0.65f) continue;
                float cov = 1.0f;
                if (outD > -0.65f) cov = std::min(cov, (0.65f - outD) / 1.3f);
                if (outD < -thickness + 0.65f) cov = std::min(cov, (outD - (-thickness - 0.65f)) / 1.3f);
                Color e = c;
                e.a = (uint8_t)std::round(c.a * std::clamp(cov, 0.0f, 1.0f));
                blendPx(x0 + dx, y0 + dy, e);
            }
        }
    }

    void fillCircle(float cx, float cy, float rad, Color c) {
        int x0 = (int)std::floor(cx - rad - 1), x1 = (int)std::ceil(cx + rad + 1);
        int y0 = (int)std::floor(cy - rad - 1), y1 = (int)std::ceil(cy + rad + 1);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                float d = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy));
                if (d <= rad - 0.6f) {
                    blendPx(x, y, c);
                } else if (d <= rad + 0.6f) {
                    Color e = c;
                    e.a = (uint8_t)(c.a * (rad + 0.6f - d) / 1.2f);
                    blendPx(x, y, e);
                }
            }
        }
    }

    void drawRing(float cx, float cy, float outerR, float innerR, Color c) {
        int x0 = (int)std::floor(cx - outerR - 1), x1 = (int)std::ceil(cx + outerR + 1);
        int y0 = (int)std::floor(cy - outerR - 1), y1 = (int)std::ceil(cy + outerR + 1);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                float d = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy));
                if (d < innerR - 0.6f || d > outerR + 0.6f) continue;
                float cov = 1.0f;
                if (d < innerR + 0.6f) cov = std::min(cov, (d - (innerR - 0.6f)) / 1.2f);
                if (d > outerR - 0.6f) cov = std::min(cov, ((outerR + 0.6f) - d) / 1.2f);
                Color e = c;
                e.a = (uint8_t)(c.a * std::clamp(cov, 0.0f, 1.0f));
                blendPx(x, y, e);
            }
        }
    }

    void drawThickLine(float x0, float y0, float x1, float y1, float halfW, Color c) {
        int minX = (int)std::floor(std::min(x0, x1) - halfW - 1);
        int maxX = (int)std::ceil(std::max(x0, x1) + halfW + 1);
        int minY = (int)std::floor(std::min(y0, y1) - halfW - 1);
        int maxY = (int)std::ceil(std::max(y0, y1) + halfW + 1);
        float vx = x1 - x0, vy = y1 - y0;
        float len2 = vx * vx + vy * vy;
        for (int y = minY; y <= maxY; ++y) {
            for (int x = minX; x <= maxX; ++x) {
                float t = len2 > 0.001f ? std::clamp(((x - x0) * vx + (y - y0) * vy) / len2, 0.0f, 1.0f) : 0.0f;
                float px = x0 + t * vx, py = y0 + t * vy;
                float d = std::sqrt((x - px) * (x - px) + (y - py) * (y - py));
                if (d <= halfW - 0.5f) blendPx(x, y, c);
                else if (d <= halfW + 0.5f) {
                    Color e = c;
                    e.a = (uint8_t)(c.a * (halfW + 0.5f - d));
                    blendPx(x, y, e);
                }
            }
        }
    }

    // Crisp vector directional arrow inside traffic-light circle
    void drawArrow(float cx, float cy, float r, ArrowDir dir, Color c) {
        float sw = std::max(1.8f, r * 0.14f);
        if (dir == ArrowDir::Straight) {
            drawThickLine(cx, cy + r * 0.52f, cx, cy - r * 0.48f, sw, c);
            drawThickLine(cx - r * 0.38f, cy - r * 0.08f, cx, cy - r * 0.50f, sw, c);
            drawThickLine(cx + r * 0.38f, cy - r * 0.08f, cx, cy - r * 0.50f, sw, c);
        } else if (dir == ArrowDir::Left) {
            drawThickLine(cx + r * 0.52f, cy, cx - r * 0.48f, cy, sw, c);
            drawThickLine(cx - r * 0.08f, cy - r * 0.38f, cx - r * 0.50f, cy, sw, c);
            drawThickLine(cx - r * 0.08f, cy + r * 0.38f, cx - r * 0.50f, cy, sw, c);
        } else if (dir == ArrowDir::Right) {
            drawThickLine(cx - r * 0.52f, cy, cx + r * 0.48f, cy, sw, c);
            drawThickLine(cx + r * 0.08f, cy - r * 0.38f, cx + r * 0.50f, cy, sw, c);
            drawThickLine(cx + r * 0.08f, cy + r * 0.38f, cx + r * 0.50f, cy, sw, c);
        } else {
            // U-Turn
            drawThickLine(cx + r * 0.28f, cy + r * 0.48f, cx + r * 0.28f, cy - r * 0.18f, sw, c);
            drawThickLine(cx + r * 0.28f, cy - r * 0.18f, cx - r * 0.28f, cy - r * 0.18f, sw, c);
            drawThickLine(cx - r * 0.28f, cy - r * 0.18f, cx - r * 0.28f, cy + r * 0.38f, sw, c);
            drawThickLine(cx - r * 0.50f, cy + r * 0.14f, cx - r * 0.28f, cy + r * 0.42f, sw, c);
            drawThickLine(cx - r * 0.06f, cy + r * 0.14f, cx - r * 0.28f, cy + r * 0.42f, sw, c);
        }
    }

    // Crisp vector 7-segment digit renderer for HUD countdowns & speed limits
    void draw7SegDigit(int dig, float x0, float y0, float dw, float dh, float thick, Color c) {
        if (dig < 0 || dig > 9) return;
        static constexpr int kSeg[10][7] = {
            {1,1,1,1,1,1,0}, // 0
            {0,1,1,0,0,0,0}, // 1
            {1,1,0,1,1,0,1}, // 2
            {1,1,1,1,0,0,1}, // 3
            {0,1,1,0,0,1,1}, // 4
            {1,0,1,1,0,1,1}, // 5
            {1,0,1,1,1,1,1}, // 6
            {1,1,1,0,0,0,0}, // 7
            {1,1,1,1,1,1,1}, // 8
            {1,1,1,1,0,1,1}, // 9
        };
        float hw = thick * 0.5f;
        float xL = x0 + hw, xR = x0 + dw - hw;
        float yT = y0 + hw, yM = y0 + dh * 0.5f, yB = y0 + dh - hw;
        float pad = (dw < 9.8f) ? 0.2f : (hw * 0.85f);
        if (dig == 1) {
            float xm = x0 + dw * 0.62f;
            drawThickLine(xm, yT + pad * 0.5f, xm, yB - pad * 0.5f, hw, c);
            return;
        }
        if (kSeg[dig][0]) drawThickLine(xL + pad, yT, xR - pad, yT, hw, c);
        if (kSeg[dig][1]) drawThickLine(xR, yT + pad, xR, yM - pad * 0.6f, hw, c);
        if (kSeg[dig][2]) drawThickLine(xR, yM + pad * 0.6f, xR, yB - pad, hw, c);
        if (kSeg[dig][3]) drawThickLine(xL + pad, yB, xR - pad, yB, hw, c);
        if (kSeg[dig][4]) drawThickLine(xL, yM + pad * 0.6f, xL, yB - pad, hw, c);
        if (kSeg[dig][5]) drawThickLine(xL, yT + pad, xL, yM - pad * 0.6f, hw, c);
        if (kSeg[dig][6]) drawThickLine(xL + pad, yM, xR - pad, yM, hw, c);
    }

    void drawNumber(int num, float cx, float cy, float digitW, float digitH, float thick, float gap, Color c, bool appendM = false) {
        char buf[16];
        snprintf(buf, sizeof(buf), "%d", std::max(0, num));
        int len = (int)std::strlen(buf);
        float mWidth = appendM ? (digitW * 1.15f + gap) : 0.0f;
        float totalW = len * digitW + (len - 1) * gap + mWidth;
        float curX = cx - totalW * 0.5f;
        float y0 = cy - digitH * 0.5f;
        for (int i = 0; i < len; ++i) {
            draw7SegDigit(buf[i] - '0', curX, y0, digitW, digitH, thick, c);
            curX += digitW + gap;
        }
        if (appendM) {
            // Draw compact 'm' unit baseline-aligned
            float my0 = y0 + digitH * 0.38f, my1 = y0 + digitH;
            float mw = digitW * 1.10f, hw = thick * 0.42f;
            drawThickLine(curX, my0, curX, my1, hw, c);
            drawThickLine(curX + mw * 0.5f, my0 + 1, curX + mw * 0.5f, my1, hw, c);
            drawThickLine(curX + mw, my0 + 2, curX + mw, my1, hw, c);
            drawThickLine(curX, my0 + 1, curX + mw, my0 + 1, hw, c);
        }
    }

    // Draw formatted distance (`981m` for `< 1000m`, or `7.8km` for `>= 1000m`) centered at `(cx, cy)`!
    void drawFormattedDistance(int meters, float cx, float cy, float digitW, float digitH, float thick, float gap, Color c) {
        if (meters < 1000) {
            drawNumber(meters, cx, cy, digitW, digitH, thick, gap, c, true);
            return;
        }
        int tenthsKm = (meters + 50) / 100;
        int intPart = tenthsKm / 10;
        int fracPart = tenthsKm % 10;
        char ibuf[16];
        std::snprintf(ibuf, sizeof(ibuf), "%d", intPart);
        int ilen = (int)std::strlen(ibuf);
        bool showDecimal = (intPart < 100 && fracPart > 0);
        float dotW = showDecimal ? (thick * 1.4f + gap) : 0.0f;
        float fracW = showDecimal ? (digitW + gap) : 0.0f;
        float kw = digitW * 0.85f, mw = digitW * 1.05f;
        float unitW = kw + gap * 0.7f + mw;
        float totalW = ilen * digitW + (ilen - 1) * gap + (showDecimal ? gap : gap * 1.1f) + dotW + fracW + unitW;
        float curX = cx - totalW * 0.5f;
        float y0 = cy - digitH * 0.5f;
        for (int i = 0; i < ilen; ++i) {
            draw7SegDigit(ibuf[i] - '0', curX, y0, digitW, digitH, thick, c);
            curX += digitW + gap;
        }
        if (showDecimal) {
            fillCircle(curX + thick * 0.6f, y0 + digitH - thick * 0.55f, thick * 0.65f, c);
            curX += dotW;
            draw7SegDigit(fracPart, curX, y0, digitW, digitH, thick, c);
            curX += fracW;
        }
        // Compact 'k' + 'm' baseline-aligned
        float hw = thick * 0.42f;
        float ky0 = y0 + digitH * 0.16f, ky1 = y0 + digitH;
        drawThickLine(curX, ky0, curX, ky1, hw, c);
        drawThickLine(curX + kw * 0.92f, y0 + digitH * 0.42f, curX + kw * 0.15f, y0 + digitH * 0.68f, hw, c);
        drawThickLine(curX + kw * 0.25f, y0 + digitH * 0.64f, curX + kw * 0.96f, ky1, hw, c);
        curX += kw + gap * 0.7f;
        float my0 = y0 + digitH * 0.42f;
        drawThickLine(curX, my0, curX, ky1, hw, c);
        drawThickLine(curX + mw * 0.5f, my0 + 0.8f, curX + mw * 0.5f, ky1, hw, c);
        drawThickLine(curX + mw, my0 + 1.5f, curX + mw, ky1, hw, c);
        drawThickLine(curX, my0 + 0.8f, curX + mw, my0 + 0.8f, hw, c);
    }
    // Crisp vector gear glyph ('P', 'R', 'N', 'D', 'S', 'M') for HUD powertrain strip above speedometer
    void drawGearLetter(char ch, float x0, float y0, float gw, float gh, float thick, Color c) {
        float hw = thick * 0.5f;
        float xL = x0 + hw, xR = x0 + gw - hw, xM = x0 + gw * 0.5f;
        float yT = y0 + hw, yM = y0 + gh * 0.5f, yB = y0 + gh - hw;
        switch (ch) {
            case 'P':
                drawThickLine(xL, yT, xL, yB, hw, c);
                drawThickLine(xL, yT, xR - 1.5f, yT, hw, c);
                drawThickLine(xL, yM, xR - 1.5f, yM, hw, c);
                drawThickLine(xR - 1.0f, yT + 1.5f, xR - 1.0f, yM - 1.5f, hw, c);
                break;
            case 'R':
                drawThickLine(xL, yT, xL, yB, hw, c);
                drawThickLine(xL, yT, xR - 1.5f, yT, hw, c);
                drawThickLine(xL, yM, xR - 1.5f, yM, hw, c);
                drawThickLine(xR - 1.0f, yT + 1.5f, xR - 1.0f, yM - 1.5f, hw, c);
                drawThickLine(xM + 0.5f, yM, xR, yB, hw, c);
                break;
            case 'N':
                drawThickLine(xL, yT, xL, yB, hw, c);
                drawThickLine(xL + 0.5f, yT + 0.5f, xR - 0.5f, yB - 0.5f, hw, c);
                drawThickLine(xR, yT, xR, yB, hw, c);
                break;
            case 'D':
                drawThickLine(xL, yT, xL, yB, hw, c);
                drawThickLine(xL, yT, xR - 3.0f, yT, hw, c);
                drawThickLine(xL, yB, xR - 3.0f, yB, hw, c);
                drawThickLine(xR - 3.0f, yT, xR, yT + 3.5f, hw, c);
                drawThickLine(xR, yT + 3.5f, xR, yB - 3.5f, hw, c);
                drawThickLine(xR - 3.0f, yB, xR, yB - 3.5f, hw, c);
                break;
            case 'S':
                drawThickLine(xL + 1.5f, yT, xR, yT, hw, c);
                drawThickLine(xL, yT + 1.5f, xL, yM - 1.0f, hw, c);
                drawThickLine(xL + 1.5f, yM, xR - 1.5f, yM, hw, c);
                drawThickLine(xR, yM + 1.0f, xR, yB - 1.5f, hw, c);
                drawThickLine(xL, yB, xR - 1.5f, yB, hw, c);
                break;
            case 'M':
                drawThickLine(xL, yT, xL, yB, hw, c);
                drawThickLine(xR, yT, xR, yB, hw, c);
                drawThickLine(xL, yT + 0.5f, xM, yM + 1.5f, hw * 0.92f, c);
                drawThickLine(xR, yT + 0.5f, xM, yM + 1.5f, hw * 0.92f, c);
                break;
            default:
                drawThickLine(xL, yM, xR, yM, hw, c);
                break;
        }
    }

    // Crisp vector icons & degree-Celsius unit for bottom-right Oil + Coolant temperature pill:
    //   1) `drawOilDropIcon`: sleek oil droplet silhouette (`cx, cy`)
    //   2) `drawCoolantIcon`: thermometer stem + bulb + twin wave lines (`cx, cy`)
    //   3) `drawTempValueC`: signed integer + `°` ring (`-40..160°`)
    void drawOilDropIcon(float cx, float cy, Color c) {
        fillCircle(cx, cy + 2.5f, 4.2f, c);
        drawThickLine(cx - 3.6f, cy + 1.0f, cx, cy - 6.2f, 1.3f, c);
        drawThickLine(cx + 3.6f, cy + 1.0f, cx, cy - 6.2f, 1.3f, c);
        drawThickLine(cx, cy - 4.0f, cx, cy + 2.0f, 1.8f, c);
    }

    void drawCoolantIcon(float cx, float cy, Color c) {
        // Thermometer bulb & stem
        fillCircle(cx, cy + 3.8f, 3.0f, c);
        drawThickLine(cx, cy - 6.2f, cx, cy + 3.2f, 1.35f, c);
        drawThickLine(cx + 0.5f, cy - 4.5f, cx + 3.2f, cy - 4.5f, 0.9f, c);
        drawThickLine(cx + 0.5f, cy - 1.5f, cx + 3.2f, cy - 1.5f, 0.9f, c);
        // Subtle twin coolant wave bars below
        drawThickLine(cx - 5.8f, cy + 6.8f, cx + 5.8f, cy + 6.8f, 0.85f, {c.r, c.g, c.b, 190});
    }

    void drawTempValueDeg(int tempC, float leftX, float midY, Color c) {
        char buf[16];
        bool neg = (tempC < 0);
        std::snprintf(buf, sizeof(buf), "%d", std::abs(tempC));
        int len = (int)std::strlen(buf);
        float dw = 8.8f, dh = 16.0f, th = 2.3f, gap = 2.6f;
        float curX = leftX;
        if (neg) {
            drawThickLine(curX, midY, curX + 5.5f, midY, 1.15f, c);
            curX += 8.0f;
        }
        float y0 = midY - dh * 0.5f;
        for (int i = 0; i < len; ++i) {
            draw7SegDigit(buf[i] - '0', curX, y0, dw, dh, th, c);
            curX += dw + gap;
        }
        // Degree symbol `°` + compact `C`
        float degCx = curX + 1.8f, degCy = y0 + 2.6f;
        drawRing(degCx, degCy, 2.2f, 1.35f, c);
        float cx0 = degCx + 4.5f, cyT = y0 + 3.5f, cyB = y0 + dh - 1.0f;
        drawThickLine(cx0, cyT + 1.5f, cx0, cyB - 1.5f, 1.05f, c);
        drawThickLine(cx0 + 1.0f, cyT, cx0 + 5.5f, cyT, 1.05f, c);
        drawThickLine(cx0 + 1.0f, cyB, cx0 + 5.5f, cyB, 1.05f, c);
    }

    // Crisp `X.XXG` total G-force readout (`0.00G` .. `2.50G`) for the bottom-right G-ball widget
    void drawGValueReadout(float totalG, float leftX, float midY, Color c) {
        int centiG = std::clamp((int)std::round(totalG * 100.0f), 0, 250);
        int dInt = centiG / 100;
        int dTen = (centiG / 10) % 10;
        int dOne = centiG % 10;
        float dw = 8.4f, dh = 15.6f, th = 2.25f, gap = 2.4f;
        float y0 = midY - dh * 0.5f;
        float curX = leftX;

        draw7SegDigit(dInt, curX, y0, dw, dh, th, c);
        curX += dw + 2.2f;
        fillCircle(curX + 1.1f, y0 + dh - 1.4f, 1.4f, c);
        curX += 4.2f;
        draw7SegDigit(dTen, curX, y0, dw, dh, th, c);
        curX += dw + gap;
        draw7SegDigit(dOne, curX, y0, dw, dh, th, c);
        curX += dw + 3.6f;

        // Crisp vector 'G' unit glyph
        float gx0 = curX, gx1 = curX + 7.4f, gy0 = y0 + 2.2f, gy1 = y0 + dh - 0.6f, gyM = (gy0 + gy1) * 0.5f + 0.6f;
        drawThickLine(gx0 + 1.2f, gy0, gx1 - 0.5f, gy0, 1.05f, c);
        drawThickLine(gx0, gy0 + 1.2f, gx0, gy1 - 1.2f, 1.05f, c);
        drawThickLine(gx0 + 1.2f, gy1, gx1 - 0.8f, gy1, 1.05f, c);
        drawThickLine(gx1, gyM, gx1, gy1 - 0.8f, 1.05f, c);
        drawThickLine(gx0 + 3.6f, gyM, gx1, gyM, 1.05f, c);
    }

    // Bilinear-downscale blit of pre-matted RGBA sprite
    void blitScaled(const uint8_t* src, int sw, int sh, int dx0, int dy0, int dw, int dh) {
        if (!src || sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0) return;
        for (int dy = 0; dy < dh; ++dy) {
            float fy = ((dy + 0.5f) * sh) / dh - 0.5f;
            int y0 = std::clamp((int)std::floor(fy), 0, sh - 1);
            int y1 = std::min(sh - 1, y0 + 1);
            float wy = fy - y0;
            for (int dx = 0; dx < dw; ++dx) {
                float fx = ((dx + 0.5f) * sw) / dw - 0.5f;
                int x0 = std::clamp((int)std::floor(fx), 0, sw - 1);
                int x1 = std::min(sw - 1, x0 + 1);
                float wx = fx - x0;

                const uint8_t* p00 = &src[((size_t)y0 * sw + x0) * 4];
                const uint8_t* p10 = &src[((size_t)y0 * sw + x1) * 4];
                const uint8_t* p01 = &src[((size_t)y1 * sw + x0) * 4];
                const uint8_t* p11 = &src[((size_t)y1 * sw + x1) * 4];

                auto bilerp = [&](int ch) {
                    float top = p00[ch] * (1.0f - wx) + p10[ch] * wx;
                    float bot = p01[ch] * (1.0f - wx) + p11[ch] * wx;
                    return (uint8_t)std::clamp((int)std::round(top * (1.0f - wy) + bot * wy), 0, 255);
                };
                Color c{bilerp(0), bilerp(1), bilerp(2), bilerp(3)};
                if (c.a >= 12) blendPx(dx0 + dx, dy0 + dy, c);
            }
        }
    }
};

Color hudBulbColor(LightColor lc) {
    switch (lc) {
        case LightColor::Red:    return {255, 52, 58, 255};
        case LightColor::Yellow: return {255, 192, 32, 255};
        case LightColor::Green:  return {36, 224, 128, 255};
        default:                 return {180, 180, 180, 255};
    }
}

} // namespace

TurnGuidanceData HudCanvasRenderer::extractTurnCardFromAmap(
    const uint8_t* rgba,
    int w,
    int h,
    SceneMode mode,
    const FramePerception* rawPerception
) {
    TurnGuidanceData out;
    if (!rgba || w != 1920 || h != 720 || mode != SceneMode::AmapNavigating) return out;

    auto isCardNavyPx = [](const uint8_t* p) {
        return p[0] <= 52 &&
               p[1] <= 72 &&
               p[2] >= 8 && p[2] <= 90 &&
               (int)p[2] >= (int)p[0] + 4;
    };

    int navTopY = 0;
    int navHdrBotY = 0;

    if (rawPerception && rawPerception->mode == SceneMode::AmapNavigating) {
        if (rawPerception->turnCardTransitioning) return out;
        navTopY = rawPerception->navCardTopY;
        navHdrBotY = rawPerception->navHeaderBottomY;
    } else {
        // Standalone fallback when `rawPerception` is not supplied:
        int topHits = 0, shiftHits = 0;
        for (int cx : {340, 520, 640, 740}) {
            const uint8_t* p44  = &rgba[((size_t)44 * w + cx) * 4];
            const uint8_t* p180 = &rgba[((size_t)180 * w + cx) * 4];
            const uint8_t* p168 = &rgba[((size_t)168 * w + cx) * 4];
            const uint8_t* p304 = &rgba[((size_t)304 * w + cx) * 4];
            if (isCardNavyPx(p44) && p44[0] <= 42 && isCardNavyPx(p180) && p180[0] <= 42) topHits++;
            if (isCardNavyPx(p168) && p168[0] <= 42 && isCardNavyPx(p304) && p304[0] <= 42 &&
                (!isCardNavyPx(p44) || p44[0] >= 43)) shiftHits++;
        }
        int yShift = (shiftHits >= 2 && topHits < 3) ? 124 : 0;
        navTopY = 20 + yShift;

        // Clean top-padding slide check (`y = navTopY + 12` & `+ 16`, where text/arrows never reach!)
        int yPad1 = navTopY + 12, yPad2 = navTopY + 16;
        int refR = -1, refG = 0, refB = 0;
        for (int cx : {640, 460, 740}) {
            const uint8_t* pr = &rgba[((size_t)yPad1 * w + cx) * 4];
            if (isCardNavyPx(pr) && pr[0] <= 40) { refR = pr[0]; refG = pr[1]; refB = pr[2]; break; }
        }
        if (refR < 0) return out;
        auto isPad = [&](const uint8_t* q) {
            if (isCardNavyPx(q) && std::abs((int)q[0] - refR) <= 13 &&
                std::abs((int)q[1] - refG) <= 13 && std::abs((int)q[2] - refB) <= 15) return true;
            int ql = (q[0] * 77 + q[1] * 150 + q[2] * 29) >> 8;
            int sat = std::max({q[0], q[1], q[2]}) - std::min({q[0], q[1], q[2]});
            return ql >= 180 && sat <= 18;
        };
        int bestS = -1, bestE = -1, curS = -1, curLast = -1, gap = 0;
        for (int x = 165; x <= 808; ++x) {
            bool ok = (x <= 796) &&
                      isPad(&rgba[((size_t)yPad1 * w + x) * 4]) &&
                      isPad(&rgba[((size_t)yPad2 * w + x) * 4]);
            if (ok) { if (curS < 0) curS = x; curLast = x; gap = 0; }
            else if (curS >= 0) {
                if (++gap >= 8 || x > 796) {
                    if (curLast - curS > bestE - bestS) { bestS = curS; bestE = curLast; }
                    curS = -1; gap = 0;
                }
            }
        }
        if (bestS < 0 || bestS > 178 || bestE < 786 || (bestE - bestS) < 610) return out;

        int refLum = (refR * 77 + refG * 150 + refB * 29) >> 8;
        int lastBothY = navTopY + 156, divY = 0;
        for (int y = navTopY + 156; y <= std::min(h - 4, navTopY + 340); y += 2) {
            const uint8_t* pL = &rgba[((size_t)y * w + 182) * 4];
            const uint8_t* pR = &rgba[((size_t)y * w + 780) * 4];
            int lL = (pL[0] * 77 + pL[1] * 150 + pL[2] * 29) >> 8;
            int lR = (pR[0] * 77 + pR[1] * 150 + pR[2] * 29) >> 8;
            if (y >= navTopY + 196 && y <= navTopY + 264) {
                const uint8_t* bL = &rgba[((size_t)std::min(h - 2, y + 12) * w + 182) * 4];
                const uint8_t* bR = &rgba[((size_t)std::min(h - 2, y + 12) * w + 780) * 4];
                int lbL = (bL[0] * 77 + bL[1] * 150 + bL[2] * 29) >> 8;
                int lbR = (bR[0] * 77 + bR[1] * 150 + bR[2] * 29) >> 8;
                bool trayBelow = isCardNavyPx(bL) && isCardNavyPx(bR) && lbL <= refLum + 1 && lbR <= refLum + 1 &&
                                 (lbL < refLum || std::abs(lL - lbL) >= 2);
                bool isDiv = (std::abs(lL - lR) <= 6) && ((lL <= std::max(3, refLum - 2)) || (lL >= refLum + 4 && lL <= 95));
                if (isDiv && trayBelow) { if (divY == 0) divY = y; lastBothY = y; continue; }
            }
            if (isCardNavyPx(pL) && isCardNavyPx(pR) && pL[0] <= 44 && pR[0] <= 44 && lL <= refLum + 4 && lR <= refLum + 4) {
                lastBothY = y;
            } else if (y >= navTopY + 160) {
                break;
            }
        }
        if (lastBothY >= navTopY + 266) {
            int laneTop = (divY >= navTopY + 196 && lastBothY - divY >= 64 && lastBothY - divY <= 92) ? (divY + 2) : (lastBothY - 78);
            navHdrBotY = laneTop - 4;
        } else {
            navHdrBotY = lastBothY;
        }
    }

    if (navTopY <= 0 || navHdrBotY <= navTopY + 135) return out;

    // Fixed Compartment Coordinates inside Amap's `x = 160..804` Turn Card:
    //   - Left margin is anchored to `x0 = 196` (2px left of the turn arrow, zero wasted dead space).
    //   - Logical width is locked to `548px` (`196..743`) for 98%+ of all road cards (`scale = 230 / 548 = 0.420f` at `rightX = 388` -> `388..618`!),
    //     so short strings (`"0米 / 进入 辅路"`) and normal strings (`"15.1公里 / 进入 S26沪常高速"`) NEVER oscillate in font size!
    //   - Only if an ultra-wide 2-line road name genuinely reaches `fgMaxX > 738` (`x = 739..787`), `maxX` extends cleanly up to `fgMaxX + 5` so zero characters are clipped!
    const int x0 = 196;
    const int x1 = 787;
    const int y0 = std::max(16, navTopY + 12);
    const int scanMaxY = std::min(h - 4, navHdrBotY - 6);
    if (scanMaxY <= y0 + 110) return out;

    // Sample background luminance from clean top margin row `y0`
    int bgLum = 255;
    for (int bx : {190, 340, 480, 640, 760}) {
        const uint8_t* bp = &rgba[((size_t)y0 * w + bx) * 4];
        int bl = (bp[0] * 77 + bp[1] * 150 + bp[2] * 29) >> 8;
        if (bl < bgLum) bgLum = bl;
    }

    // Fixed-tile dual-branch Day / Night foreground threshold:
    //   - Daytime card (`bgLum = 25..38`): crisp high-contrast threshold (`d >= 24`, secondary fork `18..42`)
    //   - Nighttime card (`bgLum = 0..20`, including full-range `0..6`): preserves thin anti-aliased strokes (`d >= 20`, secondary fork `16..40`)
    const bool isNightCard = (rawPerception && rawPerception->theme == MapTheme::Night) || (bgLum <= 21);
    const int mainDeltaMin = isNightCard ? 20 : 24;
    const int secDeltaMin  = isNightCard ? 16 : 18;
    auto isHeaderInk = [&](const uint8_t* p, int& outLumDelta, bool& outIsGreenBadge, bool& outIsSecondaryBranch) -> bool {
        int lum = (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8;
        outLumDelta = lum - bgLum;
        // Highway green exit/shield pill (`[出口 40B]`, `[出口 O]`, `G15`/`S20`): `G >= 88 && G >= R + 40`
        outIsGreenBadge = (p[1] >= 88 && (int)p[1] - (int)p[0] >= 40 && (int)p[1] >= (int)p[2] - 18);
        // Secondary grey split-fork arrow branch (`去往 辅路` fork, `RGB ~ 24..42, 28..46, 34..52`, `d ~ 16..42`)
        int sat = std::max({p[0], p[1], p[2]}) - std::min({p[0], p[1], p[2]});
        outIsSecondaryBranch = (!outIsGreenBadge && outLumDelta >= secDeltaMin && outLumDelta < 42 && sat <= 20);
        return outIsGreenBadge || outLumDelta >= mainDeltaMin || outIsSecondaryBranch;
    };

    int fgMinY = scanMaxY, fgMaxY = y0, fgMinX = x1, fgMaxX = x0, primaryInkCount = 0;
    for (int y = y0 + 4; y <= scanMaxY; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const uint8_t* p = &rgba[((size_t)y * w + x) * 4];
            int d = 0; bool isGreen = false, isSec = false;
            if (isHeaderInk(p, d, isGreen, isSec)) {
                if (d >= 45 || isGreen) {
                    primaryInkCount++;
                    // Measure true text/arrow left & right edges strictly on primary ink (`d >= 45 || isGreen`)
                    // so horizontal centering in `ZONE B` is visually exact to the pixel!
                    if (x < fgMinX) fgMinX = x;
                    if (x > fgMaxX) fgMaxX = x;
                }
                if (y < fgMinY) fgMinY = y;
                if (y > fgMaxY) fgMaxY = y;
            }
        }
    }
    // Require genuine maneuver arrow + text (`primaryInkCount >= 220`) AND ensure Row-2 road name / badge is present
    // (`fgMaxY - fgMinY >= 96`), preventing arrow-only partial renders!
    if (primaryInkCount < 220 || fgMaxY - fgMinY < 96 || fgMaxX <= fgMinX) return out;

    // SYMMETRIC TIGHT TRUE-CONTENT BOUNDS (`fgMinX - 4 .. fgMaxX + 4`):
    //   - Symmetric 4px left/right padding around actual glyph ink so horizontal centering in `[rightX .. rightX + rightW]`
    //     places the maneuver block dead-center above the multi-lane pill!
    //   - Short & normal road names (`<= 448px`) stay at `0.50f` natural unshrunk size; extra-long road names (`> 448px`)
    //     flexibly scale down (`224.0f / cardW`) to fit cleanly inside `388..612`!
    int minX = std::clamp(fgMinX - 4, x0, x1 - 40);
    int maxX = std::clamp(std::max(minX + 80, fgMaxX + 4), minX + 80, x1);
    int minY = std::max(y0, navTopY + 16);
    bool isTwoLineCard = (navHdrBotY - navTopY >= 232) && (fgMaxY - minY >= 174);
    int fixedH = isTwoLineCard ? 222 : 166;
    if (minY + fixedH - 1 >= h - 2) return out;
    int maxY = minY + fixedH - 1;

    int cw = maxX - minX + 1;
    int ch = maxY - minY + 1;
    out.active = true;
    out.cardW = cw;
    out.cardH = ch;
    out.cardRgba.resize((size_t)cw * ch * 4, 0);

    for (int y = 0; y < ch; ++y) {
        for (int x = 0; x < cw; ++x) {
            const uint8_t* p = &rgba[((size_t)(minY + y) * w + (minX + x)) * 4];
            uint8_t* dst = &out.cardRgba[((size_t)y * cw + x) * 4];
            int d = 0; bool isGreen = false, isSec = false;
            if (!isHeaderInk(p, d, isGreen, isSec)) {
                dst[0] = 0; dst[1] = 0; dst[2] = 0; dst[3] = 0;
            } else if (isGreen) {
                // Crisp highway emerald `[出口 40B]` / `[G15]` shield with full legibility on HUD
                dst[0] = (uint8_t)std::min(255, (int)p[0] + 10);
                dst[1] = (uint8_t)std::clamp((int)p[1] + 32, 145, 245);
                dst[2] = (uint8_t)std::clamp((int)p[2] + 20, 95, 200);
                dst[3] = 248;
            } else if (isSec) {
                // Subtle slate-silver secondary branch on split-fork highway arrows (`去往 辅路`)
                uint8_t v = (uint8_t)std::clamp(95 + d * 2, 110, 165);
                dst[0] = v; dst[1] = (uint8_t)std::min(255, v + 6); dst[2] = (uint8_t)std::min(255, v + 14);
                dst[3] = (uint8_t)std::clamp((d - 14) * 9, 90, 210);
            } else {
                int alpha = std::clamp((d - 16) * 255 / 135, 55, 255);
                bool saturated = (std::max({p[0], p[1], p[2]}) - std::min({p[0], p[1], p[2]})) > 48;
                if (saturated) {
                    dst[0] = p[0]; dst[1] = p[1]; dst[2] = p[2]; dst[3] = (uint8_t)alpha;
                } else {
                    uint8_t v = (uint8_t)std::clamp(170 + d / 2, 185, 255);
                    dst[0] = v; dst[1] = v; dst[2] = v; dst[3] = (uint8_t)alpha;
                }
            }
        }
    }
    return out;
}

void HudCanvasRenderer::renderHud800x480(
    const HudDisplayState& state,
    const TurnGuidanceData& turnData,
    const HudLayoutConfig& cfg,
    std::vector<uint8_t>& outRgba800x480
) {
    Surface s(cfg.canvasW, cfg.canvasH, outRgba800x480);
    bool hasPowertrain = cfg.showTachAndGear && (state.gearText[0] != '\0' || state.engineRpm >= 0);
    bool hasPedals = cfg.showPedals && (state.throttlePct >= 0 || state.autoHoldActive);
    if (!state.visible && !hasPowertrain && !hasPedals && !(cfg.showTemps && (state.oilTempC > -100 || state.coolantTempC > -100))) return;

    const int ox = cfg.offsetX;
    const int oy = cfg.offsetY;
    const bool hasAnySpeedAlert = (state.speedLimit.active && state.speedLimit.limitKmh > 0) || state.intervalSpeed.active;
    const bool isOverspeedAlert = cfg.showOverspeedFlash && cfg.showSpeedCamera &&
                                  state.overspeedCamera && hasAnySpeedAlert;
    const bool isPointCamOverspeed = isOverspeedAlert && state.speedLimit.active &&
                                     state.speedLimit.distanceMeters > 0 && state.speedLimit.distanceMeters <= 400 &&
                                     state.currentSpeedKmh > (state.speedLimit.limitKmh * 110) / 100;
    const float pulse = std::clamp(state.flashPulse, 0.0f, 1.0f);

    // =========================================================================
    // ZONE A (Top-Left `x: 164..376, y: 110..238` — NO top red border bar at HUD ceiling!)
    //   1) Traffic Light Countdown Capsule (supports 1, 2, or 3 phases, and 1..3 digit countdowns)
    //   2) Speed-Limit Camera Alert Ring + Distance (with red breathing halo on <=400m overspeed!)
    // =========================================================================
    int curLeftY = 110 + oy;

    if (state.visible && cfg.showTrafficLight && !state.lights.empty()) {
        int n = (int)std::min<size_t>(state.lights.size(), 3);
        if (n == 1) {
            const auto& ph = state.lights[0];
            // Keep steady full-brightness bulb & countdown colors even during brief 1..3s `ph.coasting` frames
            // so stationary/approaching traffic lights NEVER flicker bright/dim!
            Color bc = hudBulbColor(ph.color);
            Color numCol = bc;
            Color fgCol  = Color{255, 255, 255, 255};
            bool threeDig = (ph.seconds >= 100);
            int pillW = threeDig ? 166 : 148;
            int pillH = 58;
            float cy  = curLeftY + 29.0f;
            float bx  = 194.0f + ox;
            // Subtle dark HUD backing pill (`#080c14` low luminance so projector shows crisp contrast without halo)
            s.fillRoundRect(164 + ox, curLeftY, pillW, pillH, 29, {10, 14, 22, 220});
            s.fillCircle(bx, cy, 22.5f, bc);
            if (ph.dir == ArrowDir::Circle) {
                s.fillCircle(bx, cy, 11.2f, fgCol);
                s.fillCircle(bx, cy, 7.4f, bc);
            } else {
                s.drawArrow(bx, cy, 17.0f, ph.dir, fgCol);
            }
            if (ph.seconds >= 0) {
                float numCx = threeDig ? (272.0f + ox) : (264.0f + ox);
                float digW  = threeDig ? 15.5f : 18.0f;
                float digH  = threeDig ? 31.0f : 34.0f;
                float digT  = threeDig ? 4.1f  : 4.5f;
                float digG  = threeDig ? 4.5f  : 5.5f;
                s.drawNumber(ph.seconds, numCx, cy, digW, digH, digT, digG, numCol);
            }
            curLeftY += 64;
        } else {
            // Multi-phase horizontal HUD strip (`[ 🔴← 46 | 🔴↑ 45 ]`), cleanly proportioned while staying left of `rightX = 388` for 2 phases (`totalW = 206`)
            int itemW = (n == 2) ? 98 : 88;
            int totalW = n * itemW + 10;
            int pillH = 56;
            s.fillRoundRect(164 + ox, curLeftY, totalW, pillH, 28, {10, 14, 22, 220});
            for (int i = 0; i < n; ++i) {
                const auto& ph = state.lights[i];
                Color bc = hudBulbColor(ph.color);
                Color numCol = bc;
                Color fgCol  = Color{255, 255, 255, 255};
                float bx = 169.0f + ox + i * itemW + 20.0f;
                float by = curLeftY + 28.0f;
                float br = (n == 2) ? 19.5f : 18.0f;
                s.fillCircle(bx, by, br, bc);
                if (ph.dir == ArrowDir::Circle) {
                    s.fillCircle(bx, by, br * 0.50f, fgCol);
                    s.fillCircle(bx, by, br * 0.33f, bc);
                } else {
                    s.drawArrow(bx, by, br * 0.76f, ph.dir, fgCol);
                }
                if (ph.seconds >= 0) {
                    float dw = (n == 2) ? 14.5f : 13.0f;
                    float dh = (n == 2) ? 29.0f : 26.0f;
                    float dt = (n == 2) ? 3.9f  : 3.5f;
                    s.drawNumber(ph.seconds, bx + (n == 2 ? 49.0f : 44.0f), by, dw, dh, dt, 4.0f, numCol);
                }
            }
            curLeftY += 62;
        }
    }

    // Skip redundant 2-tier `区间测速 起点/终点` gate ring when the rich continuous `state.intervalSpeed` capsule is already active!
    bool showPointCamBadge = state.speedLimit.active && state.speedLimit.limitKmh > 0 &&
                             !(state.speedLimit.isIntervalZone && state.intervalSpeed.active && state.speedLimit.distanceMeters <= 0);
    if (state.visible && cfg.showSpeedCamera && showPointCamBadge) {
        int badgeY = curLeftY;
        float ringCx = 191.0f + ox;
        float ringCy = badgeY + 26.0f;

        if (isPointCamOverspeed) {
            // Breathing crimson pill aura + expanding red halo around the speed-limit sign!
            uint8_t pillGlowA = (uint8_t)std::round(55.0f + 135.0f * pulse);
            uint8_t haloOuterA = (uint8_t)std::round(40.0f + 130.0f * pulse);
            s.fillRoundRect(160 + ox, badgeY - 4, 160, 60, 30, {220, 20, 32, pillGlowA});
            s.drawRing(ringCx, ringCy, 27.5f + 3.5f * pulse, 23.0f, {255, 36, 44, haloOuterA});
            // Invert circle interior at high pulse into vivid crimson + crisp white digits for unmistakable warning!
            if (pulse >= 0.45f) {
                s.fillCircle(ringCx, ringCy, 23.5f, {235, 28, 38, 255});
                s.drawRing(ringCx, ringCy, 24.5f, 19.5f, {255, 210, 210, 255});
                s.drawNumber(state.speedLimit.limitKmh, ringCx, ringCy,
                             state.speedLimit.limitKmh >= 100 ? 8.5f : 10.5f,
                             20.0f, 3.0f, 2.5f, {255, 255, 255, 255});
            } else {
                s.fillCircle(ringCx, ringCy, 23.5f, {252, 235, 236, 255});
                s.drawRing(ringCx, ringCy, 24.8f, 18.2f, {255, 32, 40, 255});
                s.drawNumber(state.speedLimit.limitKmh, ringCx, ringCy,
                             state.speedLimit.limitKmh >= 100 ? 8.5f : 10.5f,
                             20.0f, 2.9f, 2.5f, {160, 12, 18, 255});
            }
        } else {
            if (state.speedLimit.distanceMeters > 0 || state.speedLimit.isIntervalZone) {
                s.fillRoundRect(164 + ox, badgeY, 152, 52, 26, {12, 16, 24, 220});
            }
            s.fillCircle(ringCx, ringCy, 23.5f, {248, 250, 252, 255});
            s.drawRing(ringCx, ringCy, 24.5f, 18.5f, {245, 42, 48, 255});
            s.drawNumber(state.speedLimit.limitKmh, ringCx, ringCy,
                         state.speedLimit.limitKmh >= 100 ? 8.5f : 10.5f,
                         20.0f, 2.8f, 2.5f, {18, 20, 24, 255});
        }

        if (state.speedLimit.isIntervalZone) {
            // 2-tier Interval Start/End Gate (`区间测速 起点/终点`): hollow dark backing + crisp blue/red border outline (no glaring solid fill!)
            // NEVER pass `limitKmh` to `drawFormattedDistance` when `distanceMeters <= 0` (which previously drew `"60m"` for a `60 km/h` gate!).
            if (!state.intervalSpeed.active) {
                Color borderCol = isPointCamOverspeed ? Color{255, 58, 66, 252} : Color{52, 156, 255, 250};
                s.fillRoundRect(222 + ox, badgeY + 11, 88, 30, 9, {10, 14, 22, 206});
                s.drawRoundRectBorder(222 + ox, badgeY + 11, 88, 30, 9.0f, 2.1f, borderCol);
                if (state.speedLimit.distanceMeters > 0) {
                    s.drawFormattedDistance(state.speedLimit.distanceMeters, 266.0f + ox, ringCy, 8.8f, 17.0f, 2.4f, 2.2f, {245, 250, 255, 255});
                } else {
                    // Clean vector bidirectional `<--->` interval span glyph inside the hollow blue-bordered tag!
                    Color symCol = {140, 205, 255, 255};
                    float cySym = ringCy;
                    float xL = 240.0f + ox, xR = 292.0f + ox;
                    s.drawThickLine(xL + 2.0f, cySym, xR - 2.0f, cySym, 1.2f, symCol);
                    s.drawThickLine(xL, cySym, xL + 7.5f, cySym - 5.5f, 1.2f, symCol);
                    s.drawThickLine(xL, cySym, xL + 7.5f, cySym + 5.5f, 1.2f, symCol);
                    s.drawThickLine(xR, cySym, xR - 7.5f, cySym - 5.5f, 1.2f, symCol);
                    s.drawThickLine(xR, cySym, xR - 7.5f, cySym + 5.5f, 1.2f, symCol);
                }
            }
        } else if (state.speedLimit.distanceMeters > 0) {
            Color distCol = (isPointCamOverspeed && pulse >= 0.45f)
                            ? Color{255, 255, 255, 255}
                            : Color{255, 214, 64, 255};
            s.drawNumber(state.speedLimit.distanceMeters, 266.0f + ox, ringCy,
                         11.5f, 22.0f, 3.0f, 3.2f, distCol, true);
        }
        curLeftY += 56;
    }

    // =========================================================================
    // ZONE A2 — Continuous Interval Average-Speed Capsule (`区间测速`: `117 km/h | 7.8km` or `83 km/h | 981m`)
    //   - Coexists cleanly with BOTH Traffic Lights AND Point Speed Cameras (`(120)(压线) 385米` in `f1556`!)
    //   - Royal Blue (`#1C7AF2`) when within interval speed limit; Crimson Red (`#E8222E`) when interval average speed exceeds limit!
    // =========================================================================
    if (state.visible && cfg.showSpeedCamera && state.intervalSpeed.active) {
        const auto& iv = state.intervalSpeed;
        bool ivRed = iv.isOverspeedRed || (iv.limitKmh > 0 && iv.avgSpeedKmh > iv.limitKmh);
        int ivH = (curLeftY - oy > 180) ? 40 : 44; // Auto-compact to 40px when stacked below BOTH traffic light & point camera (`y = 230..270`, wait: keep above `baseY = 256`!)
        // Ensure zero overlap with `ZONE C` (`y = 256`): if stacked 3-deep (`light + pointCam + interval`), place `interval` cleanly at `x = 164` with `ivH = 38` (`curLeftY` max `230` -> shift up 14px or place beside!)
        int ivX = 164 + ox;
        int ivY = curLeftY;
        if (ivY + ivH > 250 + oy) {
            // Rare 3-stack (`light + pointCam + interval` all active at once): place compact pill at `y = 212` or right-shift to `x = 320`
            ivY = std::min(ivY, 212 + oy);
        }
        int ivW = 206;
        // Subtle dark HUD capsule interior + crisp 2.2px blue border outline (crimson border when overspeeding) — zero bright blue block glare!
        Color borderCol = ivRed ? Color{255, 58, 66, 255} : Color{52, 156, 255, 252};
        s.fillRoundRect(ivX, ivY, ivW, ivH, ivH / 2, {10, 14, 22, 208});
        s.drawRoundRectBorder(ivX, ivY, ivW, ivH, ivH * 0.5f, 2.2f, borderCol);

        float midY = ivY + ivH * 0.5f;
        float curX = (float)ivX + 4.0f;

        // Optional compact limit ring `(120)` / `(80)` on left end of interval pill
        if (iv.limitKmh > 0) {
            float rCx = ivX + ivH * 0.5f + 2.0f;
            float rR  = ivH * 0.39f;
            s.fillCircle(rCx, midY, rR, {248, 250, 252, 255});
            s.drawRing(rCx, midY, rR + 0.8f, rR - 3.5f, {242, 38, 46, 255});
            s.drawNumber(iv.limitKmh, rCx, midY, iv.limitKmh >= 100 ? 5.8f : 7.2f, 12.6f, 2.0f, 1.6f, {18, 22, 28, 255});
            curX = ivX + ivH + 5.0f;
        } else {
            curX = ivX + 12.0f;
        }

        // Real-time Interval Average Speed (`117` or `83`) + divider + Remaining Distance (`7.8km` or `981m`)
        Color avgCol = ivRed ? Color{255, 92, 98, 255} : Color{246, 250, 255, 255};
        Color divCol = ivRed ? Color{255, 92, 98, 175} : Color{82, 168, 255, 185};
        if (iv.avgSpeedKmh >= 0 && iv.remainingMeters >= 0) {
            float avgCx = curX + 24.0f;
            s.drawNumber(iv.avgSpeedKmh, avgCx, midY, iv.avgSpeedKmh >= 100 ? 8.4f : 9.8f, 17.5f, 2.5f, 2.2f, avgCol);
            float divX = curX + 52.0f;
            s.drawThickLine(divX, (float)(ivY + 9), divX, (float)(ivY + ivH - 9), 0.85f, divCol);
            float remCx = (divX + (ivX + ivW - 6)) * 0.5f;
            s.drawFormattedDistance(iv.remainingMeters, remCx, midY, 8.6f, 16.5f, 2.3f, 2.1f, {255, 226, 108, 255});
        } else if (iv.remainingMeters >= 0) {
            float remCx = (curX + (ivX + ivW - 8)) * 0.5f;
            s.drawFormattedDistance(iv.remainingMeters, remCx, midY, 8.8f, 17.0f, 2.4f, 2.2f, {255, 226, 108, 255});
        } else if (iv.avgSpeedKmh >= 0) {
            float avgCx = (curX + (ivX + ivW - 8)) * 0.5f;
            s.drawNumber(iv.avgSpeedKmh, avgCx, midY, 9.8f, 18.0f, 2.6f, 2.5f, avgCol);
        }
        curLeftY += ivH + 6;
    }

    // =========================================================================
    // ZONE C (Powertrain Gear + Tachometer + Pedals + Fixed Speedometer Overspeed Red Bar DIRECTLY ABOVE BMW's HUD Speed!)
    //   - When Amap turn card is active, BMW moves `0 km/h` + horizontal line to bottom-left (`x: 170..316, y: 306..368`),
    //     so we anchor the telemetry strip right above that horizontal line (`x: 168, y: 256..292`)!
    //   - When cruising without a turn card, BMW centers `0 km/h` at the bottom (`x: 330..476, y: 306..368`),
    //     so we follow the speedometer to bottom-center (`x: 320, y: 256..292`)!
    //   - Whenever Amap's fixed `(904, 96)` speedometer ball turns RED (`state.speedBallOverspeed`), we crown BMW's native
    //     HUD speedometer with a crisp steady crimson warning bar + crimson capsule tint right above the speed digits (`y = 294..300`),
    //     WITHOUT flashing (flashing is reserved strictly for `< 400m` camera overspeed)!
    // =========================================================================
    const bool showSpeedOverCap = (state.visible && state.speedBallOverspeed);
    if (hasPowertrain || hasPedals || showSpeedOverCap) {
        bool speedYieldedLeft = (cfg.showTurnAndLanes && state.mode == SceneMode::AmapNavigating && turnData.active);
        int baseX = (speedYieldedLeft ? 168 : 320) + ox;
        int baseY = 256 + oy;
        int tachW = hasPowertrain ? 156 : 0;
        int pedalW = hasPedals ? 40 : 0;
        int stripW = tachW + (hasPowertrain && hasPedals ? 6 : 0) + pedalW;
        int stripH = 36;
        if (hasPowertrain || hasPedals) {
            s.fillRoundRect(baseX, baseY, stripW, stripH, 11, {10, 14, 22, 198});
        }
        if (showSpeedOverCap) {
            // Single clean steady crimson horizon bar (`y = baseY + 39 = 295`, `w = max(stripW, 156)`) sitting DIRECTLY ABOVE BMW's HUD speed digits!
            int capW = std::max(stripW, 156);
            int capY = (hasPowertrain || hasPedals) ? (baseY + stripH + 3) : (292 + oy);
            s.fillRoundRect(baseX, capY, capW, 5, 2, {255, 48, 56, 252});
        }

        if (hasPowertrain) {
            float curX = baseX + 10.0f;
            float midY = baseY + 14.5f;

            if (state.gearText[0] != '\0') {
                char g0 = state.gearText[0];
                // BMW HUD styling: Sport/Manual (`S`/`M`) vivid amber-orange, Reverse red, Drive/Park warm BMW amber-white
                Color gearCol = (g0 == 'S' || g0 == 'M') ? Color{255, 168, 38, 255}
                              : (g0 == 'R')              ? Color{255, 76, 76, 255}
                                                         : Color{255, 214, 128, 255};
                s.drawGearLetter(g0, curX, midY - 9.5f, 12.5f, 19.0f, 2.9f, gearCol);
                curX += 15.5f;
                if (state.gearText[1] >= '1' && state.gearText[1] <= '9') {
                    s.draw7SegDigit(state.gearText[1] - '0', curX, midY - 9.0f, 10.5f, 18.0f, 2.6f, gearCol);
                    curX += 13.5f;
                } else {
                    curX += 3.0f;
                }
                // Crisp subtle divider between Gear (`D4`) and RPM (`1850`)
                s.drawThickLine(curX + 2.0f, baseY + 7.0f, curX + 2.0f, baseY + 22.0f, 0.8f, {90, 110, 138, 180});
                curX += 9.0f;
            }

            if (state.engineRpm >= 0) {
                int rpm = std::clamp(state.engineRpm, 0, 8000);
                Color rpmCol = (rpm >= 5800) ? Color{255, 64, 64, 255}
                             : (rpm >= 4200) ? Color{255, 190, 44, 255}
                                             : Color{236, 242, 250, 250};
                float rpmAreaLeft = curX;
                float rpmAreaRight = baseX + tachW - 10.0f;
                float rpmCx = (rpmAreaLeft + rpmAreaRight) * 0.5f;
                s.drawNumber(rpm, rpmCx, midY, 9.6f, 17.5f, 2.5f, 3.0f, rpmCol, false);

                // Sleek BMW M-style progressive RPM bar along bottom of strip (`y = baseY + 28`, matching native speed line!)
                int barX = baseX + 10;
                int barY = baseY + 28;
                int barW = tachW - 20;
                s.fillRoundRect(barX, barY, barW, 4, 2, {42, 52, 68, 210});
                float ratio = std::clamp(rpm / 6800.0f, 0.0f, 1.0f);
                int fillW = (int)std::round(barW * ratio);
                if (fillW >= 3) {
                    int greenEnd = (int)std::round(barW * (4200.0f / 6800.0f));
                    int amberEnd = (int)std::round(barW * (5800.0f / 6800.0f));
                    int seg1 = std::min(fillW, greenEnd);
                    if (seg1 > 0) s.fillRoundRect(barX, barY, seg1, 4, 2, {235, 240, 248, 245});
                    if (fillW > greenEnd) {
                        int seg2 = std::min(fillW, amberEnd) - greenEnd;
                        if (seg2 > 0) s.fillRoundRect(barX + greenEnd, barY, seg2, 4, 1, {255, 182, 36, 250});
                    }
                    if (fillW > amberEnd) {
                        int seg3 = fillW - amberEnd;
                        if (seg3 > 0) s.fillRoundRect(barX + amberEnd, barY, seg3, 4, 1, {255, 52, 58, 255});
                    }
                }
            }
        }

        if (hasPedals) {
            int pedX0 = baseX + (hasPowertrain ? (tachW + 2) : 8);
            if (hasPowertrain) {
                s.drawThickLine((float)pedX0, (float)(baseY + 6), (float)pedX0, (float)(baseY + stripH - 6), 0.8f, {82, 102, 128, 175});
                pedX0 += 7;
            }
            int colH = 26;
            int colY0 = baseY + 5;

            // Left slot: Crisp RED AutoHold active indicator (`AUTOH_AKTIVIERT_UND_HAELT_FAHRZEUG`) — NO inaccurate brake effort bar!
            int ahX = pedX0;
            int ahW = 11;
            if (state.autoHoldActive) {
                s.fillRoundRect(ahX - 1, colY0 - 1, ahW + 2, colH + 2, 5, {255, 36, 44, 95});
                s.fillRoundRect(ahX, colY0, ahW, colH, 4, {245, 42, 50, 252});
                // Crisp white 'H' glyph centered inside the red AutoHold badge
                float hxL = ahX + 3.0f, hxR = ahX + ahW - 3.0f, hyM = colY0 + colH * 0.5f;
                s.drawThickLine(hxL, hyM - 5.2f, hxL, hyM + 5.2f, 0.85f, {255, 255, 255, 250});
                s.drawThickLine(hxR, hyM - 5.2f, hxR, hyM + 5.2f, 0.85f, {255, 255, 255, 250});
                s.drawThickLine(hxL, hyM, hxR, hyM, 0.85f, {255, 255, 255, 250});
            } else {
                // Subtle unlit dark slot when AutoHold is not holding the vehicle
                s.fillRoundRect(ahX + 1, colY0 + 3, ahW - 2, colH - 6, 3, {34, 40, 50, 145});
            }

            // Right column: Accurate Throttle pedal opening (`0..100%`, crisp emerald `#24E080`, cyan-blue at WOT `>= 92%`)
            int thrX = pedX0 + 15;
            int colW = 8;
            int thrPct = std::clamp(state.throttlePct >= 0 ? state.throttlePct : 0, 0, 100);
            s.fillRoundRect(thrX, colY0, colW, colH, 3, {26, 44, 42, 215});
            if (thrPct > 0) {
                int fh = std::max(2, (int)std::round(colH * (thrPct / 100.0f)));
                Color tc = (thrPct >= 92) ? Color{56, 210, 255, 255} : Color{36, 224, 128, 248};
                s.fillRoundRect(thrX, colY0 + colH - fh, colW, fh, 2, tc);
            }
        }
    }

    // =========================================================================
    // ZONE D (Bottom-Right Engine Oil + Coolant Temperature Pill: `x: 454..606, y: 332..366`)
    //   - ALL-SCENE persistent (stays cleanly in bottom-right corner whether Amap is active or on BMW/CarPlay media,
    //     zero overlap with centered/left speedometer `x <= 410` and zero overlap with right lane card `y <= 302`!)
    //   - Smart BMW B48/B58 thermal color-coding:
    //       Cold `< 72°C` -> Ice Blue (`#5AC8FA`), Normal `72..114°C` -> Crisp White, Hot `>= 115°C` -> Amber/Red!
    // =========================================================================
    // =========================================================================
    // ZONE D (Bottom-Right Thermal / G-Force Ball Smart Slot: `x: 452..608, y: 314..368`)
    //   - Smart Switch Rule:
    //       1) When BOTH Oil Temp AND Coolant Temp are strictly inside `(80°C, 100°C)` (`81..99°C`),
    //          engine & coolant are in the optimal golden thermal window -> automatically switch to
    //          BMW M-style **G-Force Ball (`G值球`)** (`0.5G` inner ring + `1.0G` outer ring + crosshair + live G dot + `0.xxG`)!
    //       2) At ALL other times (cold warmup `<= 80°C`, spirited/high load `>= 100°C`, or missing sensor),
    //          display **Engine Oil + Coolant Temperature Pill** so thermal status is immediately visible!
    // =========================================================================
    bool hasOil = (state.oilTempC > -100);
    bool hasWat = (state.coolantTempC > -100);
    bool goldenThermalWindow = hasOil && hasWat &&
                               (state.oilTempC > 80 && state.oilTempC < 100) &&
                               (state.coolantTempC > 80 && state.coolantTempC < 100);
    if (cfg.showTemps && goldenThermalWindow) {
        float latG = (state.latAccelMg > -9000) ? (state.latAccelMg * 0.001f) : 0.0f;
        float lonG = (state.lonAccelMg > -9000) ? (state.lonAccelMg * 0.001f) : 0.0f;
        float totG = std::hypot(latG, lonG);

        // Compact M-style G-Meter + `X.XXG` readout pill (`126 x 52`, right-aligned at `x = 608`, `y = 316..368`)
        int boxW = 126;
        int boxH = 52;
        int boxX = 608 + ox - boxW;
        int boxY = 316 + oy;
        // Pure transparent HUD background (`#000000` alpha=0) — NO dark backing box behind the G-Force Ball!

        float gCx = boxX + 27.0f;
        float gCy = boxY + boxH * 0.5f;
        float rOuter = 20.5f; // 1.0G full-scale ring
        float rInner = 10.2f; // 0.5G inner ring

        // Crosshair axes + 0.5G / 1.0G concentric rings
        s.drawThickLine(gCx - rOuter - 1.5f, gCy, gCx + rOuter + 1.5f, gCy, 0.65f, {64, 82, 108, 165});
        s.drawThickLine(gCx, gCy - rOuter - 1.5f, gCx, gCy + rOuter + 1.5f, 0.65f, {64, 82, 108, 165});
        // Hollow 0.5G / 1.0G concentric wireframe rings (`innerR = r - thickness`) — ZERO solid disc fill!
        s.drawRing(gCx, gCy, rInner, rInner - 1.1f, {82, 106, 138, 185});
        s.drawRing(gCx, gCy, rOuter, rOuter - 1.45f, {128, 156, 192, 235});

        float clampedG = std::min(totG, 1.08f);
        float scaleG = (totG > 1e-4f) ? (clampedG / totG) : 0.0f;
        float dotX = gCx + (latG * scaleG) * rOuter;
        float dotY = gCy - (lonG * scaleG) * rOuter;

        // Dynamic M-color cue: <0.35G Crisp Cyan-Green, 0.35..0.68G Warm Amber, >=0.68G Vivid M-Red
        Color dotCol = (totG >= 0.68f) ? Color{255, 56, 60, 255}
                     : ((totG >= 0.35f) ? Color{255, 192, 38, 255} : Color{44, 226, 152, 255});
        if (totG >= 0.04f) {
            s.drawThickLine(gCx, gCy, dotX, dotY, 1.15f, {dotCol.r, dotCol.g, dotCol.b, 175});
        }
        s.fillCircle(dotX, dotY, 4.4f, dotCol);
        s.fillCircle(dotX, dotY, 1.8f, {250, 253, 255, 255});

        Color txtCol = (totG >= 0.68f) ? Color{255, 92, 96, 255}
                     : ((totG >= 0.35f) ? Color{255, 206, 76, 255} : Color{236, 242, 250, 248});
        s.drawGValueReadout(totG, boxX + 56.0f, gCy, txtCol);
    } else if (cfg.showTemps && (hasOil || hasWat)) {
        auto tempColor = [](int t, int coldLim, int warnLim, int critLim) -> Color {
            if (t < coldLim)  return {90, 200, 250, 252};  // Cold engine protection cue (Ice Blue)
            if (t >= critLim) return {255, 58, 62, 255};   // High temp alert (Crimson)
            if (t >= warnLim) return {255, 186, 42, 255};  // Warm/spirited load (Amber)
            return {236, 242, 250, 248};                   // Normal operating temp (Crisp White)
        };
        int pillW = (hasOil && hasWat) ? 156 : 82;
        int pillH = 32;
        int pillX = 608 + ox - pillW; // Right-aligned at `x = 608` inside safe optical window (`x: 160..616`)
        int pillY = 334 + oy;
        s.fillRoundRect(pillX, pillY, pillW, pillH, 10, {10, 14, 22, 198});

        float curX = (float)(pillX + 12);
        float midY = pillY + pillH * 0.5f;
        if (hasOil) {
            Color oc = tempColor(state.oilTempC, 72, 116, 125);
            s.drawOilDropIcon(curX, midY, {255, 196, 68, 245});
            s.drawTempValueDeg(state.oilTempC, curX + 9.0f, midY, oc);
            curX += 72.0f;
        }
        if (hasOil && hasWat) {
            s.drawThickLine(curX - 3.0f, (float)(pillY + 7), curX - 3.0f, (float)(pillY + pillH - 7), 0.8f, {82, 102, 128, 175});
            curX += 6.0f;
        }
        if (hasWat) {
            Color wc = tempColor(state.coolantTempC, 68, 110, 117);
            s.drawCoolantIcon(curX, midY, {76, 194, 255, 245});
            s.drawTempValueDeg(state.coolantTempC, curX + 9.0f, midY, wc);
        }
    }

    if (!state.visible) return;

    // =========================================================================
    // ZONE B (Right HUD Turn + Amap Multi-Lane Guidance + Future Junction Detail: `x: 386..610, y: 110..330`)
    //   Note: BMW's native HUD speedometer automatically yields to bottom-left (`x: 175..320, y: 310..368`)
    //   whenever CarPlay Amap navigation is active, giving generous vertical headroom on the right half!
    // =========================================================================
    if (cfg.showTurnAndLanes && state.mode == SceneMode::AmapNavigating) {
        int rightX = 388 + ox;
        int rightW = 224;
        int curRightY = 112 + oy;

        if (turnData.active && turnData.cardW > 0 && turnData.cardH > 0) {
            // NATURAL FULL-SIZE BASELINE (`kBaseScale = 0.50f`) + FLEXIBLE AUTO-SHRINK ONLY WHEN TEXT OVERFLOWS (`rightW = 224`, `388..612 <= 616`!):
            //   1) When text fits naturally (`cardW * 0.50f <= 224`, i.e. `cardW <= 448px` — covers `"0米 进入辅路"`, `"94米 进入吴淞江路"`,
            //      `"15.1公里 进入S26沪常高速"`, `"去往 独墅湖隧道 独墅湖大道"`!), DO NOT shrink at all: keep exact `0.50f` full crisp size!
            //   2) ONLY when a long road name has too many characters (`cardW > 448px`, e.g. `"[出口43] 去往 嘉闵高架路 虹桥枢纽"` `515px`),
            //      flexibly scale down (`224.0f / cardW`) and cap height at `100px` so every character fits cleanly inside the HUD safe window!
            constexpr float kNaturalScale = 0.50f;
            float scale = std::min({kNaturalScale, (float)rightW / (float)turnData.cardW, 100.0f / (float)turnData.cardH});
            int dw = std::min(rightW, std::max(1, (int)std::round(turnData.cardW * scale)));
            int dh = std::max(1, (int)std::round(turnData.cardH * scale));
            int drawX = rightX + (rightW - dw) / 2;
            s.blitScaled(turnData.cardRgba.data(), turnData.cardW, turnData.cardH, drawX, curRightY, dw, dh);
            curRightY += dh + 10;
        }

        if (state.laneBar.active && state.laneBar.cropW > 0 && state.laneBar.cropH > 0) {
            // Same rule for lane arrows: natural `0.56f` when 2..5 lanes fit naturally, flexibly shrinking ONLY when 6..8 lanes exceed `rightW - 12`,
            // and horizontally centered inside `[rightX .. rightX + rightW]` right below the centered turn header!
            float lScale = std::min(0.56f, std::min((float)(rightW - 12) / state.laneBar.cropW, 46.0f / state.laneBar.cropH));
            int lw = std::max(1, (int)std::round(state.laneBar.cropW * lScale));
            int lh = std::max(1, (int)std::round(state.laneBar.cropH * lScale));
            int pillW = std::min(rightW, std::max(lw + 24, 136));
            int pillX = rightX + (rightW - pillW) / 2;
            s.fillRoundRect(pillX, curRightY - 4, pillW, lh + 12, 12, {10, 14, 22, 210});
            s.drawRoundRectBorder(pillX, curRightY - 4, pillW, lh + 12, 12.0f, 1.2f, {68, 88, 114, 165});
            int lx = pillX + (pillW - lw) / 2;
            s.blitScaled(state.laneBar.hudRgba.data(), state.laneBar.cropW, state.laneBar.cropH, lx, curRightY + 2, lw, lh);
            curRightY += lh + 14;
        }

        // Note: Do NOT project noisy 2D/3D junction map thumbnails onto the optical HUD (`ZONE B` strictly renders clean Turn Header + Lane Arrows ONLY!).
    }
}

} // namespace amap_hud
