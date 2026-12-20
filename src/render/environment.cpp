// ariFS environment: procedural terrain, sky-dome cloud texture, airport
// textures (runway/apron/terminal/tower/hangar) and static airport geometry.
#include <limits>
#include "renderer.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace arifs {

// ---------------------------------------------------------------- helpers
static double clamp01(double v) { return std::max(0.0, std::min(1.0, v)); }

static double hash2i(int x, int z) {
    double s = std::sin(x * 127.1 + z * 311.7) * 43758.5453123;
    return s - std::floor(s);
}
static double vnoise(double x, double z) {
    int xi = (int)std::floor(x), zi = (int)std::floor(z);
    double xf = x - xi, zf = z - zi;
    double u = xf * xf * (3 - 2 * xf), v = zf * zf * (3 - 2 * zf);
    double a = hash2i(xi, zi), b = hash2i(xi + 1, zi), c = hash2i(xi, zi + 1), d = hash2i(xi + 1, zi + 1);
    return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}
static double fbm2(double x, double z) {
    double s = 0, a = 0.5, f = 1;
    for (int i = 0; i < 4; i++) { s += a * vnoise(x * f, z * f); f *= 2.03; a *= 0.5; }
    return s * 1.0667;
}

Geom transformed(const Geom& src, const Mat4& m) {
    Geom g;
    g.verts.resize(src.verts.size());
    g.idx = src.idx;
    const float* e = m.m;
    double det = e[0] * (e[5] * e[10] - e[6] * e[9]) - e[4] * (e[1] * e[10] - e[2] * e[9]) + e[8] * (e[1] * e[6] - e[2] * e[5]);
    for (size_t i = 0; i < src.vcount(); i++) {
        const float* v = &src.verts[i * 12];
        double x = v[0], y = v[1], z = v[2];
        g.verts[i*12+0] = (float)(e[0]*x + e[4]*y + e[8]*z + e[12]);
        g.verts[i*12+1] = (float)(e[1]*x + e[5]*y + e[9]*z + e[13]);
        g.verts[i*12+2] = (float)(e[2]*x + e[6]*y + e[10]*z + e[14]);
        double nx = v[3], ny = v[4], nz = v[5];
        Vec3 nn{e[0]*nx + e[4]*ny + e[8]*nz, e[1]*nx + e[5]*ny + e[9]*nz, e[2]*nx + e[6]*ny + e[10]*nz};
        nn = nn.normalized();
        if (nn.lengthSq() < 0.5) nn = {0, 1, 0};
        g.verts[i*12+3] = (float)nn.x; g.verts[i*12+4] = (float)nn.y; g.verts[i*12+5] = (float)nn.z;
        g.verts[i*12+6] = v[6]; g.verts[i*12+7] = v[7];
        g.verts[i*12+8] = v[8]; g.verts[i*12+9] = v[9]; g.verts[i*12+10] = v[10]; g.verts[i*12+11] = v[11];
    }
    if (det < 0) {
        for (size_t t = 0; t + 2 < g.idx.size(); t += 3) std::swap(g.idx[t+1], g.idx[t+2]);
    }
    return g;
}

Geom merged(std::vector<Geom> parts) {
    Geom g;
    for (auto& p : parts) {
        uint32_t base = (uint32_t)g.vcount();
        g.verts.insert(g.verts.end(), p.verts.begin(), p.verts.end());
        for (uint32_t i : p.idx) g.idx.push_back(i + base);
    }
    return g;
}

// Blit src onto dst centered at (cx,cy), rotated by rotQ quarter-turns clockwise.
static void blitRotated(Canvas& dst, const Canvas& src, int cx, int cy, int rotQ) {
    for (int sy = 0; sy < src.h; sy++) {
        for (int sx = 0; sx < src.w; sx++) {
            size_t so = ((size_t)sy * src.w + sx) * 4;
            uint8_t a = src.px[so + 3];
            if (a == 0) continue;
            uint8_t pr = src.px[so], pg = src.px[so + 1], pb = src.px[so + 2];
            int dx = sx - src.w / 2, dy = sy - src.h / 2;
            int rx = dx, ry = dy;
            if (rotQ == 1) { rx = -dy; ry = dx; }
            else if (rotQ == 2) { rx = -dx; ry = -dy; }
            else if (rotQ == 3) { rx = dy; ry = -dx; }
            dst.blendPixel(cx + rx, cy + ry, pr, pg, pb, a);
        }
    }
}

static uint32_t packCv(int r, int g, int b, int a = 255) {
    return (uint32_t(r) << 24) | (uint32_t(g) << 16) | (uint32_t(b) << 8) | uint32_t(a);
}

// ---------------------------------------------------------------- textures
void paintCloudTexture(Canvas& c) {
    c.clear(packCv(0, 0, 0, 0));
    std::mt19937 rng(4242);
    std::uniform_real_distribution<float> px(30, 226), py(40, 216), pr(16, 62), pa(10, 30);
    int cx = c.w / 2, cy = c.h / 2;
    for (int i = 0; i < 52; i++) {
        float x = px(rng), y = py(rng);
        float rr = pr(rng);
        // bias toward center
        x = cx + (x - cx) * 0.82f;
        y = cy + (y - cy) * 0.62f;
        uint8_t a0 = (uint8_t)pa(rng);
        c.drawCircle((int)x, (int)y, (int)rr, packCv(238, 241, 244, a0), true);
        c.drawCircle((int)x, (int)(y - rr * 0.25f), (int)(rr * 0.62f), packCv(248, 250, 252, a0), true);
        // shaded underside
        c.drawCircle((int)x, (int)(y + rr * 0.42f), (int)(rr * 0.7f), packCv(168, 176, 186, (uint8_t)(a0 * 0.55f)), true);
    }
    // radial fade to keep soft sprite edges
    for (int y = 0; y < c.h; y++) {
        for (int x = 0; x < c.w; x++) {
            double dx = (x - cx) / (c.w * 0.5), dy = (y - cy) / (c.h * 0.5);
            double d = std::sqrt(dx * dx + dy * dy);
            double f = clamp01((1.0 - d) / 0.45);
            size_t o = ((size_t)y * c.w + x) * 4;
            uint8_t a = c.px[o + 3];
            c.px[o + 3] = (uint8_t)(a * f);
        }
    }
}

void paintFanTexture(Canvas& c) {
    c.clear(packCv(0, 0, 0, 0));
    int cx = c.w / 2, cy = c.h / 2;
    // blades: swept tapered lines from hub to rim
    for (int i = 0; i < 20; i++) {
        double a = i * 2 * kPi / 20.0;
        double a2 = a + 0.42;  // sweep
        int x0 = cx + (int)std::cos(a) * 20, y0 = cy + (int)std::sin(a) * 20;
        int x1 = cx + (int)std::cos(a + 0.18) * 66, y1 = cy + (int)std::sin(a + 0.18) * 66;
        int x2 = cx + (int)std::cos(a2) * 118, y2 = cy + (int)std::sin(a2) * 118;
        c.drawLine(x0, y0, x1, y1, packCv(34, 38, 44, 235), 13);
        c.drawLine(x1, y1, x2, y2, packCv(48, 53, 60, 235), 9);
        c.drawLine(x1, y1, x2, y2, packCv(120, 128, 138, 200), 2);
    }
    c.drawCircle(cx, cy, 121, packCv(30, 33, 38, 255), false, 4);
    c.drawCircle(cx, cy, 26, packCv(58, 63, 70, 255), true);
    c.drawCircle(cx, cy, 26, packCv(140, 148, 156, 255), false, 2);
    c.drawCircle(cx, cy, 9, packCv(170, 176, 184, 255), true);
}

void paintTailTexture(Canvas& c) {
    // Deep navy vertical gradient with a white swoosh + gold accent.
    for (int y = 0; y < c.h; y++) {
        double t = y / (double)c.h;
        int r = (int)(16 + 26 * t), g = (int)(44 + 30 * t), b = (int)(96 + 44 * t);
        c.fillRect(0, y, c.w, y + 1, packCv(r, g, b));
    }
    // swoosh bands (arcs)
    c.drawArc(c.w / 2, (int)(c.h * 0.95), (int)(c.h * 0.72), 205, 335, packCv(240, 244, 248, 235), 16);
    c.drawArc(c.w / 2, (int)(c.h * 0.95), (int)(c.h * 0.72) - 22, 210, 330, packCv(212, 160, 60, 220), 5);
    c.drawCircle((int)(c.w * 0.68), (int)(c.h * 0.30), 13, packCv(240, 244, 248, 240), true);
    c.drawCircle((int)(c.w * 0.68), (int)(c.h * 0.30), 13, packCv(212, 160, 60, 255), false, 3);
}

void paintFuselageTexture(Canvas& c) {
    int W = c.w, H = c.h;
    // Base white with subtle vertical (around circumference) shading gradient.
    for (int x = 0; x < W; x++) {
        double u = x / (double)W;
        // belly at u~0 (and 1), top at u~0.5: slight brightening at top.
        double topness = 0.5 + 0.5 * std::sin((u - 0.0) * 2 * kPi - kPi / 2);  // 1 at u=0.5? sin(0-..) check below
        topness = 0.5 + 0.5 * std::sin(u * 2 * kPi - kPi / 2 + kPi);           // = 0.5-0.5*sin(2pi u - pi/2)... keep simple:
        topness = 0.5 + 0.5 * std::cos((u - 0.5) * 2 * kPi);                   // 1 at u=0.5 (top), 0 at u=0/1 (belly)
        int v = (int)(222 + 26 * topness);
        c.fillRect(x, 0, x + 1, H, packCv(v, v + 3 > 255 ? 255 : v + 3, v + 6 > 255 ? 255 : v + 6));
    }
    // Belly fairing band centered on seam (u=0): paint both edges.
    auto bellyBand = [&](int x0) {
        for (int yy = 0; yy < H; yy++) {
            // fade belly toward nose/tail ends
            double edge = std::min(1.0, std::min(yy, H - yy) / 26.0);
            int r = (int)(74 + 60 * (1 - edge)), g = (int)(88 + 62 * (1 - edge)), b = (int)(112 + 58 * (1 - edge));
            c.fillRect(x0, yy, x0 + 64, yy + 1, packCv(r, g, b));
        }
    };
    bellyBand(0);
    bellyBand(W - 64);
    // Window bands: right side u [0.252,0.318], left side u [0.682,0.748].
    const int yWin0 = 30, yWin1 = H - 30;
    auto sideBand = [&](int x0) {
        int bw = (int)(W * 0.066);
        // metallic cheatline background
        c.fillRect(x0, yWin0, x0 + bw, yWin1, packCv(196, 203, 209));
        c.fillRect(x0, yWin1 - 5, x0 + bw, yWin1, packCv(29, 78, 137));  // accent stripe lower edge band (canvas bottom = nose side, fine)
        // windows
        for (int yy = yWin0 + 7; yy < yWin1 - 9; yy += 9) {
            c.fillRect(x0 + 4, yy, x0 + bw - 4, yy + 5, packCv(16, 21, 26));
        }
    };
    sideBand((int)(W * 0.252));
    sideBand((int)(W * 0.682));
    // Doors (both sides) at stations: canvas y for xS: y=(1-v)*H, v=(19.6-xS)/39.2 approx (rings nose 19.6 tail -19.6)
    auto doorAt = [&](int xc, int yc) {
        c.rectOutline(xc - 16, yc - 15, xc + 16, yc + 15, packCv(120, 128, 136), 2);
        c.fillRect(xc - 3, yc - 9, xc + 3, yc - 4, packCv(16, 21, 26));
    };
    double stations[4] = {15.4, 3.0, -8.0, -15.6};
    for (double xs : stations) {
        double v = (19.6 - xs) / 39.2;
        int yc = (int)((1.0 - v) * H);
        doorAt((int)(W * 0.285), yc);
        doorAt((int)(W * 0.715), yc);
    }
    // Radome (canvas bottom rows = nose v~0) and tail cone tip (top rows).
    c.fillRect(0, H - 7, W, H, packCv(176, 183, 189));
    c.fillRect(0, 0, W, 4, packCv(150, 156, 162));
    // Registration-ish dark band near nose sides: cheatline extension fade — skip.
    (void)stations;
}

static void paintRunwayTexture(Canvas& c, const AirportDef& def) {
    int W = c.w, H = c.h;
    std::mt19937 rng(1234);
    if (!def.grassStrip) {
        c.clear(packCv(52, 55, 59));
        // asphalt speckle
        std::uniform_int_distribution<int> sd(0, 40);
        for (int i = 0; i < 9000; i++) {
            int x = (int)(rng() % W), y = (int)(rng() % H);
            int v = 44 + sd(rng);
            c.blendPixel(x, y, (uint8_t)v, (uint8_t)v, (uint8_t)(v + 3), 90);
        }
        double pxPerM = W / def.runwayLengthM;
        // tire marks near touchdown zones
        for (int zone = 0; zone < 2; zone++) {
            double zx = zone == 0 ? 120 : def.runwayLengthM - 320;
            for (int k = 0; k < 26; k++) {
                int x = (int)((zx + (rng() % 220)) * pxPerM);
                int y = H / 2 + (int)(rng() % 44) - 22;
                c.fillRect(x, y, x + 12, y + 2, packCv(20, 21, 23, 70));
            }
        }
        // edge lines
        c.fillRect(0, 5, W, 8, packCv(232, 234, 236, 230));
        c.fillRect(0, H - 8, W, H - 5, packCv(232, 234, 236, 230));
        // centerline dashes (36m dash / 24m gap -> scaled; min visible)
        double dash = std::max(4.0, 36 * pxPerM), gap = 24 * pxPerM;
        for (double x = 120 * pxPerM; x < W - 120 * pxPerM; x += dash + gap)
            c.fillRect((int)x, H / 2 - 2, (int)(x + dash), H / 2 + 2, packCv(238, 240, 242, 235));
        // threshold piano keys: 8 bars each end
        auto piano = [&](bool atStart) {
            double x0 = atStart ? 14 * pxPerM : W - 62 * pxPerM;
            double len = 48 * pxPerM;
            for (int i = 0; i < 8; i++) {
                double y0 = (i + 0.5) * (H / 8.0) - H * 0.045;
                c.fillRect((int)x0, (int)y0, (int)(x0 + len), (int)(y0 + H * 0.09), packCv(240, 242, 244, 240));
            }
        };
        piano(true); piano(false);
        // touchdown zone marks
        auto tz = [&](double fromStartM) {
            int x = (int)(fromStartM * pxPerM);
            int wbar = (int)(22 * pxPerM) + 3;
            c.fillRect(x, H / 2 - 16, x + wbar, H / 2 - 10, packCv(238, 240, 242, 235));
            c.fillRect(x, H / 2 + 10, x + wbar, H / 2 + 16, packCv(238, 240, 242, 235));
            int x2 = W - x - wbar;
            c.fillRect(x2, H / 2 - 16, x2 + wbar, H / 2 - 10, packCv(238, 240, 242, 235));
            c.fillRect(x2, H / 2 + 10, x2 + wbar, H / 2 + 16, packCv(238, 240, 242, 235));
        };
        tz(150); tz(225); tz(300);
        // numbers
        Canvas tmp; tmp.init(128, 128); tmp.clear(packCv(0, 0, 0, 0));
        auto numStr = [&](int n) { return n < 10 ? "0" + std::to_string(n) : std::to_string(n); };
        tmp.drawText(64, 86, numStr(def.runwayNumber), 58, packCv(245, 247, 248, 255), true, 1);
        blitRotated(c, tmp, (int)(95 * pxPerM) + 12, H / 2, 1);
        tmp.clear(packCv(0, 0, 0, 0));
        tmp.drawText(64, 86, numStr(36 - def.runwayNumber >= 36 ? 36 : (def.runwayNumber + 18 > 36 ? def.runwayNumber - 18 : def.runwayNumber + 18)), 58, packCv(245, 247, 248, 255), true, 1);
        blitRotated(c, tmp, W - (int)(95 * pxPerM) - 12, H / 2, 3);
    } else {
        // Grass strip: mottled turf, white threshold bars + faint centerline.
        c.clear(packCv(86, 104, 52));
        std::uniform_int_distribution<int> sd(0, 30);
        for (int i = 0; i < 14000; i++) {
            int x = (int)(rng() % W), y = (int)(rng() % H);
            int v = sd(rng);
            c.blendPixel(x, y, (uint8_t)(70 + v), (uint8_t)(92 + v), (uint8_t)(44 + v / 2), 110);
        }
        double pxPerM = W / def.runwayLengthM;
        // worn centerline strip
        c.fillRect(0, H / 2 - H / 7, W, H / 2 + H / 7, packCv(122, 116, 78, 60));
        for (double x = 40 * pxPerM; x < W - 40 * pxPerM; x += 60 * pxPerM)
            c.fillRect((int)x, H / 2 - 1, (int)(x + 30 * pxPerM), H / 2 + 1, packCv(240, 240, 235, 200));
        c.fillRect(8, 3, 20, H - 3, packCv(242, 242, 238, 235));
        c.fillRect(W - 20, 3, W - 8, H - 3, packCv(242, 242, 238, 235));
    }
}

static void paintApronTexture(Canvas& c) {
    c.clear(packCv(108, 111, 115));
    std::mt19937 rng(99);
    std::uniform_int_distribution<int> sd(0, 26);
    for (int i = 0; i < 16000; i++) {
        int x = (int)(rng() % c.w), y = (int)(rng() % c.h);
        int v = 96 + sd(rng);
        c.blendPixel(x, y, (uint8_t)v, (uint8_t)v, (uint8_t)(v + 2), 80);
    }
    // concrete panel joints
    for (int x = 0; x < c.w; x += 64) c.fillRect(x, 0, x + 2, c.h, packCv(84, 87, 91, 200));
    for (int y = 0; y < c.h; y += 64) c.fillRect(0, y, c.w, y + 2, packCv(84, 87, 91, 200));
    // oil stains
    for (int i = 0; i < 26; i++) {
        int x = (int)(rng() % c.w), y = (int)(rng() % c.h), r = 8 + (int)(rng() % 30);
        c.drawCircle(x, y, r, packCv(52, 54, 57, 60), true);
    }
    // stand boxes + lead-in lines (yellow)
    for (int s = 0; s < 6; s++) {
        int y = 90 + s * 150;
        c.fillRect(60, y, c.w - 60, y + 4, packCv(228, 186, 52, 220));
        c.fillRect(c.w - 130, y - 16, c.w - 60, y - 12, packCv(228, 186, 52, 220));
        c.fillRect(c.w - 130, y + 16, c.w - 60, y + 20, packCv(228, 186, 52, 220));
        c.drawText(84, y - 12, "STAND", 26, packCv(238, 240, 242, 220), true, 0);
    }
    // equipment road (white edge lines top/bottom)
    c.fillRect(0, 30, c.w, 34, packCv(235, 237, 239, 200));
    c.fillRect(0, c.h - 34, c.w, c.h - 30, packCv(235, 237, 239, 200));
}

static void paintTerminalTexture(Canvas& c) {
    c.clear(packCv(178, 183, 188));
    // facade panel lines
    for (int x = 0; x < c.w; x += 32) c.fillRect(x, 0, x + 1, c.h, packCv(150, 155, 160, 160));
    // window bands (two floors of glass)
    auto band = [&](int y0, int hh) {
        c.fillRect(0, y0, c.w, y0 + hh, packCv(38, 50, 58));
        for (int x = 0; x < c.w; x += 16) c.fillRect(x, y0, x + 2, y0 + hh, packCv(96, 112, 122));
        c.fillRect(0, y0, c.w, y0 + 3, packCv(150, 165, 175, 180));
    };
    band(28, 44);
    band(104, 52);
    // parapet + ground shading
    c.fillRect(0, 0, c.w, 20, packCv(120, 126, 132));
    c.fillRect(0, c.h - 26, c.w, c.h, packCv(126, 130, 134));
    // entrance doors hint
    for (int i = 0; i < 5; i++) c.fillRect(60 + i * 100, c.h - 56, 112 + i * 100, c.h - 26, packCv(52, 62, 70));
}

static void paintTowerTexture(Canvas& c) {
    c.clear(packCv(156, 161, 166));
    for (int y = 0; y < c.h; y += 42) c.fillRect(0, y, c.w, y + 2, packCv(120, 126, 131, 170));
    // cab glass near top
    c.fillRect(0, 14, c.w, 92, packCv(26, 36, 44));
    for (int x = 0; x < c.w; x += 24) c.fillRect(x, 14, x + 3, 92, packCv(110, 126, 138));
    c.fillRect(0, 0, c.w, 14, packCv(88, 94, 100));
    c.fillRect(0, 92, c.w, 100, packCv(88, 94, 100));
    // small windows down shaft
    for (int y = 130; y < c.h - 30; y += 56) c.fillRect(20, y, 52, y + 22, packCv(70, 82, 92));
}

static void paintHangarTexture(Canvas& c) {
    c.clear(packCv(128, 138, 148));
    // corrugated vertical stripes
    for (int x = 0; x < c.w; x += 18) {
        c.fillRect(x, 0, x + 9, c.h, packCv(140, 150, 160, 160));
        c.fillRect(x + 9, 0, x + 2, c.h, packCv(108, 116, 126, 160));
    }
    // big door outline
    c.rectOutline(70, 60, c.w - 70, c.h - 8, packCv(66, 74, 84), 4);
    c.drawLine(70, 60, c.w - 70, c.h - 8, packCv(90, 100, 112, 160), 3);
    c.drawLine(c.w - 70, 60, 70, c.h - 8, packCv(90, 100, 112, 160), 3);
    c.fillRect(0, 34, c.w, 40, packCv(104, 112, 122, 200));
}

static void paintGrassTexture(Canvas& c) {
    c.clear(packCv(96, 112, 60));
    std::mt19937 rng(515);
    std::uniform_int_distribution<int> sd(0, 34);
    for (int i = 0; i < 20000; i++) {
        int x = (int)(rng() % c.w), y = (int)(rng() % c.h);
        int v = sd(rng);
        c.blendPixel(x, y, (uint8_t)(82 + v), (uint8_t)(104 + v), (uint8_t)(52 + v / 2), 130);
    }
}

void Renderer::buildCloudTexture() {
    cloudTex_.init(256, 256);
    paintCloudTexture(cloudTex_);
    cloudTex_.uploadTex();
}

// ---------------------------------------------------------------- terrain
// Bake a coarse world-space grid of terrain heights + the two fBm noise
// fields used for terrain coloring. Terrain rebuilds then sample this grid
// bilinearly (microseconds) instead of evaluating analytic fBm per vertex
// (~40k vertices x 5 evaluations = major mobile frame hitch).
void Renderer::bakeHeightfield() {
    if (heightBaked_ || !world_) return;
    bakeCell_ = 250.0; bakeMin_ = -40000.0; bakeMax_ = 40000.0;
    bakeN_ = (int)std::lround((bakeMax_ - bakeMin_) / bakeCell_) + 1;
    bakeH_.assign((size_t)bakeN_ * bakeN_, 0.0f);
    bakeN1_.assign((size_t)bakeN_ * bakeN_, 0.0f);
    bakeN2_.assign((size_t)bakeN_ * bakeN_, 0.0f);
    for (int iz = 0; iz < bakeN_; iz++) {
        double z = bakeMin_ + iz * bakeCell_;
        for (int ix = 0; ix < bakeN_; ix++) {
            double x = bakeMin_ + ix * bakeCell_;
            size_t i = (size_t)iz * bakeN_ + ix;
            bakeH_[i] = (float)world_->terrainHeight(x, z);
            bakeN1_[i] = (float)fbm2(x * 0.0016, z * 0.0016);
            bakeN2_[i] = (float)fbm2(x * 0.012 + 40, z * 0.012);
        }
    }
    heightBaked_ = true;
}

double Renderer::sampleBaked(const std::vector<float>& g, double x, double z) const {
    if (!heightBaked_ || x < bakeMin_ || z < bakeMin_ || x > bakeMax_ || z > bakeMax_)
        return std::numeric_limits<double>::quiet_NaN();
    double gx = (x - bakeMin_) / bakeCell_, gz = (z - bakeMin_) / bakeCell_;
    int ix = std::min(bakeN_ - 2, std::max(0, (int)std::floor(gx)));
    int iz = std::min(bakeN_ - 2, std::max(0, (int)std::floor(gz)));
    double fx = std::min(1.0, std::max(0.0, gx - ix));
    double fz = std::min(1.0, std::max(0.0, gz - iz));
    auto at = [&](int jx, int jz) { return (double)g[(size_t)jz * bakeN_ + jx]; };
    double a = at(ix, iz), b = at(ix + 1, iz), c = at(ix, iz + 1), d = at(ix + 1, iz + 1);
    return (a * (1 - fx) + b * fx) * (1 - fz) + (c * (1 - fx) + d * fx) * fz;
}

void Renderer::rebuildTerrain(const Vec3& center) {
    const GraphicsPreset& p = kGraphicsPresets[presetIdx_];
    double R = p.terrainRadius;
    double step = std::max(120.0, (2 * R) / 200.0);
    int N = (int)std::ceil(2 * R / step) + 1;
    bakeHeightfield();
    Vec3 c{std::round(center.x / 200.0) * 200.0, 0, std::round(center.z / 200.0) * 200.0};
    // Hysteresis: only rebuild once the camera has moved well away from the
    // current tile center (previously every ~264 m, causing regular stalls).
    double trig = std::max(step * 6.0, R * 0.35);
    if (terrainMesh_.valid() &&
        std::hypot(center.x - terrainCenter_.x, center.z - terrainCenter_.z) < trig)
        return;
    Geom g;
    g.verts.reserve((size_t)N * N * 12);
    auto colAt = [&](double x, double z, double h, double slope) {
        double n1 = sampleBaked(bakeN1_, x, z);
        if (std::isnan(n1)) n1 = fbm2(x * 0.0016, z * 0.0016);
        double n2 = sampleBaked(bakeN2_, x, z);
        if (std::isnan(n2)) n2 = fbm2(x * 0.012 + 40, z * 0.012);
        Vec3 sand{0.72, 0.66, 0.50}, dry{0.53, 0.54, 0.32}, grass{0.37, 0.48, 0.26};
        Vec3 forest{0.23, 0.34, 0.19}, scrub{0.46, 0.49, 0.30}, rock{0.48, 0.46, 0.43}, snow{0.90, 0.92, 0.96};
        Vec3 col;
        if (h < 2.0) col = sand;
        else if (h < 60) col = dry * (1 - h / 60) + grass * (h / 60);
        else if (h < 450) col = grass;
        else if (h < 950) col = grass * (1 - (h - 450) / 500) + scrub * ((h - 450) / 500);
        else col = scrub * (1 - std::min(1.0, (h - 950) / 500)) + rock * std::min(1.0, (h - 950) / 500);
        // forest patches
        double fmask = smoothstep(0.52, 0.68, n1) * (1 - smoothstep(500.0, 800.0, h));
        col = col * (1 - fmask) + forest * fmask;
        // slope -> rock
        double rmask = smoothstep(0.45, 0.9, slope);
        col = col * (1 - rmask) + rock * rmask;
        // snow caps
        double smask = smoothstep(1350.0, 1750.0, h + (n2 - 0.5) * 260.0);
        col = col * (1 - smask) + snow * smask;
        // airfield mowed grass tint near airports
        if (world_) {
            for (const auto& ap : world_->airports()) {
                double d = std::hypot(x - ap.center.x, z - ap.center.z);
                if (d < 900) {
                    double m = 1 - smoothstep(450.0, 900.0, d);
                    col = col * (1 - m * 0.65) + Vec3{0.40, 0.50, 0.28} * (m * 0.65);
                }
            }
        }
        double var = 0.90 + 0.20 * n2;
        return col * var;
    };
    for (int iz = 0; iz < N; iz++) {
        for (int ix = 0; ix < N; ix++) {
            double x = c.x - R + ix * step;
            double z = c.z - R + iz * step;
            double h = sampleBaked(bakeH_, x, z);
            if (std::isnan(h)) h = world_->terrainHeight(x, z);
            double hxA = sampleBaked(bakeH_, x + step, z);
            double hx = (std::isnan(hxA) ? world_->terrainHeight(x + step, z) : hxA) - h;
            double hzA = sampleBaked(bakeH_, x, z + step);
            double hz = (std::isnan(hzA) ? world_->terrainHeight(x, z + step) : hzA) - h;
            double slope = std::hypot(hx, hz) / step;
            Vec3 col = colAt(x, z, h, slope);
            g.vert((float)x, (float)h, (float)z, 0, 1, 0, (float)(x / 900.0), (float)(z / 900.0),
                   (float)col.x, (float)col.y, (float)col.z, 1.0f);
        }
    }
    for (int iz = 0; iz + 1 < N; iz++) {
        for (int ix = 0; ix + 1 < N; ix++) {
            uint32_t a = iz * N + ix, b = a + N, cc = a + 1, d = b + 1;
            g.tri(a, b, d); g.tri(a, d, cc);
        }
    }
    geomNormals(g, true);
    Material m;
    m.useVertexColor = true; m.roughness = 0.96f; m.castShadow = true; m.receiveShadow = true;
    if (terrainMesh_.valid()) destroyMesh(terrainMesh_);
    terrainMesh_ = uploadGeom(g, m, "terrain");
    // water plane follows
    {
        Geom wv;
        double W2 = R * 1.6;
        double y = World::kSeaLevel;
        wv.vert((float)(c.x - W2), (float)y, (float)(c.z - W2), 0, 1, 0, 0, 0);
        wv.vert((float)(c.x - W2), (float)y, (float)(c.z + W2), 0, 1, 0, 0, 1);
        wv.vert((float)(c.x + W2), (float)y, (float)(c.z + W2), 0, 1, 0, 1, 1);
        wv.vert((float)(c.x + W2), (float)y, (float)(c.z - W2), 0, 1, 0, 1, 0);
        wv.quad(0, 1, 2, 3);
        Material wm;
        wm.baseColor = {0.09, 0.27, 0.42};
        wm.alpha = 0.94f; wm.metallic = 0.05f; wm.roughness = 0.16f;
        wm.transparent = true; wm.castShadow = false; wm.receiveShadow = true;
        if (waterMesh_.valid()) destroyMesh(waterMesh_);
        waterMesh_ = uploadGeom(wv, wm, "water");
    }
    terrainCenter_ = c;
}

// ---------------------------------------------------------------- airports
struct Frame2 {
    Vec3 origin;      // runway midpoint at surface
    Vec3 along;       // unit vector toward runwayNumber heading
    Vec3 cross;       // unit vector right of along
    double elev = 0;
    double headingDeg = 90;
};
static Frame2 frameOf(const AirportDef& d) {
    return {d.center, d.alongDir(), d.crossDir(), d.elevationM, d.runwayHeadingDeg};
}
static Vec3 fp(const Frame2& f, double alongM, double crossM, double upM = 0) {
    return f.origin + f.along * alongM + f.cross * crossM + Vec3{0, upM, 0};
}
static Mat4 frameRot(const Frame2& f) {
    return Mat4::axisAngle({0, 1, 0}, (90.0 - f.headingDeg) * kDeg2Rad);
}
static Geom groundPlane(const Vec3& p00, const Vec3& p10, const Vec3& p11, const Vec3& p01,
                        float u0 = 0, float v0 = 1, float u1 = 1, float v1 = 0) {
    // corners: p00(-along,-cross) p10(+along,-cross) p11(+along,+cross) p01(-along,+cross)
    Geom g;
    g.vert((float)p00.x, (float)p00.y, (float)p00.z, 0, 1, 0, u0, v0);
    g.vert((float)p01.x, (float)p01.y, (float)p01.z, 0, 1, 0, u0, v1);
    g.vert((float)p11.x, (float)p11.y, (float)p11.z, 0, 1, 0, u1, v1);
    g.vert((float)p10.x, (float)p10.y, (float)p10.z, 0, 1, 0, u1, v0);
    g.quad(0, 1, 2, 3);
    return g;
}
static Geom vertQuad(const Vec3& bl, const Vec3& br, const Vec3& tr, const Vec3& tl) {
    Geom g;
    Vec3 n = (br - bl).cross(tr - bl).normalized();
    auto V = [&](const Vec3& p, float u, float v) {
        g.vert((float)p.x, (float)p.y, (float)p.z, (float)n.x, (float)n.y, (float)n.z, u, v);
    };
    V(bl, 0, 0); V(br, 1, 0); V(tr, 1, 1); V(tl, 0, 1);
    g.quad(0, 3, 2, 1);  // face toward -cross (apron side) for our callers
    return g;
}
static void tintGeom(Geom& g, float r, float gg, float b) {
    for (size_t i = 0; i < g.vcount(); i++) {
        g.verts[i*12+8] = r; g.verts[i*12+9] = gg; g.verts[i*12+10] = b;
    }
}

void Renderer::buildAirports() {
    airportMeshes_.clear();
    airportShadowMeshes_.clear();
    apronTex_.init(1024, 1024); paintApronTexture(apronTex_); apronTex_.uploadTex();
    terminalTex_.init(512, 256); paintTerminalTexture(terminalTex_); terminalTex_.uploadTex();
    towerTex_.init(256, 512); paintTowerTexture(towerTex_); towerTex_.uploadTex();
    hangarTex_.init(512, 256); paintHangarTexture(hangarTex_); hangarTex_.uploadTex();
    grassTex_.init(512, 512); paintGrassTexture(grassTex_); grassTex_.uploadTex();

    Material asphaltMat;
    Material concreteMat;
    int aptIdx = 0;
    for (const AirportDef& def : world_->airports()) {
        Frame2 f = frameOf(def);
        double L = def.runwayLengthM, Wd = def.runwayWidthM;
        // --- runway texture + plane
        if (def.grassStrip) { runwayTex_[aptIdx].init(512, 64); }
        else { runwayTex_[aptIdx].init(1024, 128); }
        paintRunwayTexture(runwayTex_[aptIdx], def);
        runwayTex_[aptIdx].uploadTex();
        {
            double up = def.grassStrip ? 0.05 : 0.07;
            Geom g = groundPlane(fp(f, -L/2, -Wd/2, up), fp(f, L/2, -Wd/2, up),
                                 fp(f, L/2, Wd/2, up), fp(f, -L/2, Wd/2, up));
            Material m;
            m.tex = runwayTex_[aptIdx].tex; m.useTex = true; m.roughness = 0.96f;
            m.castShadow = false;
            Mesh mesh = uploadGeom(g, m, "runway");
            airportMeshes_.push_back(mesh);
        }
        // --- edge / threshold / centerline lights (vertex-colored emissive boxes)
        {
            Geom g;
            auto lightBox = [&](const Vec3& p, float s, Vec3 col) {
                Geom b = boxGeom(s, s * 0.9f, s);
                tintGeom(b, (float)col.x, (float)col.y, (float)col.z);
                Geom t = transformed(b, Mat4::translation(p.x, p.y, p.z));
                uint32_t base = (uint32_t)g.vcount();
                g.verts.insert(g.verts.end(), t.verts.begin(), t.verts.end());
                for (uint32_t i : t.idx) g.idx.push_back(i + base);
            };
            Vec3 white{1, 1, 0.96}, green{0.15, 1, 0.35}, red{1, 0.12, 0.1};
            for (double a = -L/2; a <= L/2; a += 60) {
                lightBox(fp(f, a, -Wd/2 - 1.6, 0.22), 0.3f, white);
                lightBox(fp(f, a, Wd/2 + 1.6, 0.22), 0.3f, white);
                if (!def.grassStrip && std::fmod(a + L/2, 30.0) < 1.0)
                    lightBox(fp(f, a, 0, 0.10), 0.2f, white);
            }
            for (int i = 0; i < 6; i++) {
                double cr = -Wd/2 + (i + 0.5) * (Wd / 6.0);
                lightBox(fp(f, -L/2 + 0.5, cr, 0.22), 0.3f, green);
                lightBox(fp(f, L/2 - 0.5, cr, 0.22), 0.3f, red);
            }
            Material m;
            m.useVertexColor = true;
            m.baseColor = {0, 0, 0};
            m.emissive = {1, 1, 1}; m.emissiveStrength = 0.5f;
            m.castShadow = false; m.receiveShadow = false;
            Mesh mesh = uploadGeom(g, m, "runwayLights");
            edgeLightMeshes_[aptIdx] = mesh;
            airportMeshes_.push_back(mesh);
        }
        // --- PAPIs (4 units per end; meshes shared, material color set per frame)
        for (int end = 0; end < 2; end++) {
            double alongPos = end == 0 ? -L/2 + 320 : L/2 - 320;
            double crossPos = end == 0 ? -(Wd/2 + 12) : (Wd/2 + 12);
            for (int k = 0; k < 4; k++) {
                Vec3 p = fp(f, alongPos + (end == 0 ? 1 : -1) * k * 9.0, crossPos, 0.35);
                Geom b = boxGeom(1.1f, 0.7f, 0.9f);
                Geom t = transformed(b, Mat4::translation(p.x, p.y, p.z) * frameRot(f));
                Material m;
                m.baseColor = {0.05, 0.05, 0.05};
                m.emissive = {1, 0.85, 0.4}; m.emissiveStrength = 2.2f;
                m.castShadow = false;
                papiMeshes_[(aptIdx * 2 + end) * 4 + k] = uploadGeom(t, m, "papi");
                airportMeshes_.push_back(papiMeshes_[(aptIdx * 2 + end) * 4 + k]);
            }
        }
        // --- windsock pole (sock mesh positioned per-frame)
        {
            Vec3 base = fp(f, L * 0.18, -(Wd/2 + 55), 0);
            windsockPos_[aptIdx] = base + Vec3{0, 7.0, 0};
            Geom pole = cylinderYGeom(0.07f, 0.11f, 7.0f, 8);
            Geom t = transformed(pole, Mat4::translation(base.x, base.y + 3.5, base.z));
            Material m; m.baseColor = {0.72, 0.74, 0.76}; m.metallic = 0.6f; m.roughness = 0.4f; m.castShadow = false;
            Mesh mesh = uploadGeom(t, m, "windsockPole");
            airportMeshes_.push_back(mesh);
        }
        if (!def.grassStrip) {
            // --- apron (south side, cross +210, west-of-center)
            {
                double ac = -350, cc = 215, aw = 680, ad = 350;
                Geom g = groundPlane(fp(f, ac - aw/2, cc - ad/2, 0.06), fp(f, ac + aw/2, cc - ad/2, 0.06),
                                     fp(f, ac + aw/2, cc + ad/2, 0.06), fp(f, ac - aw/2, cc + ad/2, 0.06));
                Material m; m.tex = apronTex_.tex; m.useTex = true; m.roughness = 0.95f; m.castShadow = false;
                airportMeshes_.push_back(uploadGeom(g, m, "apron"));
            }
            // --- taxiways: dark strips + yellow centerlines
            {
                Geom dark, yellow;
                auto taxi = [&](double alongC) {
                    double up = 0.09;
                    Geom g = groundPlane(fp(f, alongC - 11.5, Wd/2 - 2, up), fp(f, alongC + 11.5, Wd/2 - 2, up),
                                         fp(f, alongC + 11.5, 48, up), fp(f, alongC - 11.5, 48, up));
                    Geom y2 = groundPlane(fp(f, alongC - 0.09, Wd/2 - 2, up + 0.02), fp(f, alongC + 0.09, Wd/2 - 2, up + 0.02),
                                          fp(f, alongC + 0.09, 48, up + 0.02), fp(f, alongC - 0.09, 48, up + 0.02));
                    dark = merged({dark, g}); yellow = merged({yellow, y2});
                };
                taxi(-350); taxi(150);
                Material dm; dm.baseColor = {0.25, 0.26, 0.27}; dm.roughness = 0.96f; dm.castShadow = false;
                airportMeshes_.push_back(uploadGeom(dark, dm, "taxiway"));
                Material ym; ym.baseColor = {0.85, 0.68, 0.18}; ym.emissive = {0.5, 0.38, 0.05}; ym.emissiveStrength = 0.35f; ym.castShadow = false;
                airportMeshes_.push_back(uploadGeom(yellow, ym, "taxiLine"));
            }
            // --- terminal block + roof + jet bridges
            {
                Mat4 fr = frameRot(f);
                Vec3 tc = fp(f, -350, 435, 0);
                Geom hall = boxGeom(320, 20, 58);
                Geom hallW = transformed(hall, Mat4::translation(tc.x, tc.y + 10, tc.z) * fr);
                Material hm; hm.tex = terminalTex_.tex; hm.useTex = true; hm.roughness = 0.7f; hm.metallic = 0.05f;
                Mesh hallMesh = uploadGeom(hallW, hm, "terminal");
                airportMeshes_.push_back(hallMesh);
                airportShadowMeshes_.push_back(hallMesh);
                Geom roof = boxGeom(328, 1.4f, 64);
                Geom roofW = transformed(roof, Mat4::translation(tc.x, tc.y + 20.7, tc.z) * fr);
                Material rm; rm.baseColor = {0.36, 0.38, 0.40}; rm.roughness = 0.9f;
                Mesh roofMesh = uploadGeom(roofW, rm, "terminalRoof");
                airportMeshes_.push_back(roofMesh);
                airportShadowMeshes_.push_back(roofMesh);
                // jet bridges from terminal front (cross 435-29=406) toward apron
                Geom jb;
                for (int i = 0; i < 5; i++) {
                    double alongP = -350 - 120 + i * 60;
                    Vec3 bc = fp(f, alongP, 396, 0);
                    Geom seg = boxGeom(3.4f, 3.6f, 26);
                    Geom segW = transformed(seg, Mat4::translation(bc.x, bc.y + 4.6, bc.z) * Mat4::axisAngle({0,1,0}, (i - 2) * 0.06) * fr);
                    Geom col = cylinderYGeom(0.5f, 0.5f, 4.8f, 8);
                    Vec3 cc2 = fp(f, alongP, 388, 0);
                    Geom colW = transformed(col, Mat4::translation(cc2.x, cc2.y + 2.4, cc2.z));
                    jb = merged({jb, segW, colW});
                }
                Material jm; jm.baseColor = {0.62, 0.65, 0.68}; jm.metallic = 0.4f; jm.roughness = 0.5f;
                Mesh jbMesh = uploadGeom(jb, jm, "jetbridges");
                airportMeshes_.push_back(jbMesh);
                airportShadowMeshes_.push_back(jbMesh);
            }
            // --- control tower
            {
                Mat4 fr = frameRot(f);
                Vec3 tc = fp(f, -90, 450, 0);
                Geom shaft = boxGeom(11, 42, 11);
                Geom shaftW = transformed(shaft, Mat4::translation(tc.x, tc.y + 21, tc.z) * fr);
                Material sm; sm.tex = towerTex_.tex; sm.useTex = true; sm.roughness = 0.8f;
                Mesh sMesh = uploadGeom(shaftW, sm, "towerShaft");
                airportMeshes_.push_back(sMesh); airportShadowMeshes_.push_back(sMesh);
                Geom cab = boxGeom(18, 6, 18);
                Geom cabW = transformed(cab, Mat4::translation(tc.x, tc.y + 45, tc.z) * fr);
                Material cm; cm.tex = towerTex_.tex; cm.useTex = true; cm.roughness = 0.25f; cm.metallic = 0.3f;
                Mesh cMesh = uploadGeom(cabW, cm, "towerCab");
                airportMeshes_.push_back(cMesh); airportShadowMeshes_.push_back(cMesh);
            }
            // --- hangars
            {
                Mat4 fr = frameRot(f);
                double spots[2] = {280.0, 430.0};
                for (int hi = 0; hi < 2; hi++) {
                    Vec3 hc = fp(f, spots[hi], 445, 0);
                    Geom body = boxGeom(88, 22, 62);
                    Geom bodyW = transformed(body, Mat4::translation(hc.x, hc.y + 11, hc.z) * fr);
                    Material bm; bm.baseColor = {0.50, 0.55, 0.60}; bm.metallic = 0.35f; bm.roughness = 0.55f;
                    Mesh bMesh = uploadGeom(bodyW, bm, "hangar");
                    airportMeshes_.push_back(bMesh); airportShadowMeshes_.push_back(bMesh);
                    // door face toward apron (-cross side)
                    Vec3 bl1 = fp(f, spots[hi] - 38, 445 - 31.2, 1.2);
                    Vec3 br1 = fp(f, spots[hi] + 38, 445 - 31.2, 1.2);
                    Vec3 tr1 = fp(f, spots[hi] + 38, 445 - 31.2, 19.5);
                    Vec3 tl1 = fp(f, spots[hi] - 38, 445 - 31.2, 19.5);
                    Geom door = vertQuad(bl1, br1, tr1, tl1);
                    Material dm2; dm2.tex = hangarTex_.tex; dm2.useTex = true; dm2.roughness = 0.6f; dm2.metallic = 0.3f; dm2.castShadow = false;
                    airportMeshes_.push_back(uploadGeom(door, dm2, "hangarDoor"));
                }
            }
            // --- fuel farm + light poles + cones
            {
                Geom tanks;
                for (int i = 0; i < 3; i++) {
                    Vec3 tc = fp(f, -540 + i * 24, 440, 0);
                    Geom cyl = cylinderYGeom(6.5f, 6.5f, 7.5f, 18);
                    tanks = merged({tanks, transformed(cyl, Mat4::translation(tc.x, tc.y + 3.75, tc.z))});
                    Geom lid = cylinderYGeom(6.6f, 6.6f, 0.5f, 18);
                    tanks = merged({tanks, transformed(lid, Mat4::translation(tc.x, tc.y + 7.7, tc.z))});
                }
                Material tm2; tm2.baseColor = {0.82, 0.83, 0.84}; tm2.metallic = 0.5f; tm2.roughness = 0.35f;
                Mesh tMesh = uploadGeom(tanks, tm2, "fuelTanks");
                airportMeshes_.push_back(tMesh); airportShadowMeshes_.push_back(tMesh);
                // apron floodlight poles + heads
                Geom poles, heads;
                double poleSpots[6][2] = {{-620, 70}, {-350, 70}, {-80, 70}, {-620, 370}, {-350, 370}, {-80, 370}};
                for (auto& ps : poleSpots) {
                    Vec3 pb = fp(f, ps[0], ps[1], 0);
                    Geom pole = cylinderYGeom(0.14f, 0.2f, 17, 8);
                    poles = merged({poles, transformed(pole, Mat4::translation(pb.x, pb.y + 8.5, pb.z))});
                    Geom head = boxGeom(2.6f, 0.5f, 0.7f);
                    heads = merged({heads, transformed(head, Mat4::translation(pb.x, pb.y + 17.2, pb.z) * frameRot(f))});
                }
                Material pm; pm.baseColor = {0.42, 0.44, 0.46}; pm.metallic = 0.6f; pm.roughness = 0.4f; pm.castShadow = false;
                airportMeshes_.push_back(uploadGeom(poles, pm, "lightPoles"));
                Material hm2; hm2.baseColor = {0.1, 0.1, 0.1}; hm2.emissive = {1, 0.96, 0.86}; hm2.emissiveStrength = 0.7f; hm2.castShadow = false;
                Mesh hMesh = uploadGeom(heads, hm2, "floodHeads");
                airportMeshes_.push_back(hMesh);
                // traffic cones along apron taxiline
                Geom cones;
                for (int i = 0; i < 14; i++) {
                    Vec3 cp = fp(f, -620 + i * 42, 90, 0);
                    Geom cone = cylinderYGeom(0.03f, 0.20f, 0.55f, 8);
                    cones = merged({cones, transformed(cone, Mat4::translation(cp.x, cp.y + 0.28, cp.z))});
                }
                Material cm3; cm3.baseColor = {0.92, 0.42, 0.10}; cm3.roughness = 0.8f; cm3.castShadow = false;
                airportMeshes_.push_back(uploadGeom(cones, cm3, "cones"));
            }
        } else {
            // KBLU: small parking plane + one hangar + windsock already added.
            Vec3 pc = fp(f, -40, 60, 0);
            Geom g = groundPlane(fp(f, -140, 20, 0.04), fp(f, 60, 20, 0.04),
                                 fp(f, 60, 110, 0.04), fp(f, -140, 110, 0.04));
            Material m; m.tex = grassTex_.tex; m.useTex = true; m.baseColor = {0.8, 0.78, 0.62}; m.roughness = 1.0f; m.castShadow = false;
            airportMeshes_.push_back(uploadGeom(g, m, "bluParking"));
            (void)pc;
            Mat4 fr = frameRot(f);
            Vec3 hc = fp(f, -60, 130, 0);
            Geom body = boxGeom(46, 13, 34);
            Geom bodyW = transformed(body, Mat4::translation(hc.x, hc.y + 6.5, hc.z) * fr);
            Material bm; bm.baseColor = {0.55, 0.48, 0.36}; bm.roughness = 0.8f;
            Mesh bMesh = uploadGeom(bodyW, bm, "bluHangar");
            airportMeshes_.push_back(bMesh); airportShadowMeshes_.push_back(bMesh);
        }
        aptIdx++;
    }
    // shared windsock cone (positioned/animated per frame; geometry points +X from origin)
    {
        Geom cone = cylinderXGeom(0.38f, 0.02f, 3.6f, 10);
        // taper: wide end at origin(x=-1.8 after centering) -> shift so wide end at x=0 pointing +X narrowing
        Geom t = transformed(cone, Mat4::translation(1.8f, 0, 0));
        // stripes via vertex colors alternating along length
        for (size_t i = 0; i < t.vcount(); i++) {
            float x = t.verts[i*12+0];
            int segI = (int)std::floor(x / 0.9f);
            float c = (segI % 2 == 0) ? 1.0f : 0.12f;
            t.verts[i*12+8] = c; t.verts[i*12+9] = c * (segI % 2 == 0 ? 0.45f : 0.12f); t.verts[i*12+10] = c * 0.08f;
        }
        Material m; m.useVertexColor = true; m.roughness = 0.85f; m.castShadow = false;
        windsockMesh_ = uploadGeom(t, m, "windsock");
    }
    // initial terrain around origin
    rebuildTerrain(Vec3{0, 0, 0});
}


}  // namespace arifs
