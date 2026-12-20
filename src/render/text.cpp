#define STB_TRUETYPE_IMPLEMENTATION
#include "text.hpp"
#include "font_data.hpp"
#include "gl.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace arifs {

FontSet& fonts() {
    static FontSet fs;
    if (!fs.ready) fs.init();
    return fs;
}

bool FontSet::init() {
    // NOTE: third argument is the font offset within the buffer, not the length.
    if (stbtt_InitFont(&regular, kFontRegular, 0) == 0) return false;
    if (stbtt_InitFont(&bold, kFontBold, 0) == 0) return false;
    ready = true;
    return true;
}

// ---------------- Canvas ----------------

void Canvas::init(int width, int height) {
    w = width; h = height;
    px.assign((size_t)w * h * 4, 0);
}

void Canvas::clear(uint32_t c) {
    uint8_t r = (c >> 24) & 255, g = (c >> 16) & 255, b = (c >> 8) & 255, a = c & 255;
    for (size_t i = 0; i + 3 < px.size(); i += 4) {
        px[i] = r; px[i + 1] = g; px[i + 2] = b; px[i + 3] = a;
    }
}

void Canvas::setPixel(int x, int y, uint32_t c) {
    if (x < 0 || y < 0 || x >= w || y >= h) return;
    size_t i = ((size_t)y * w + x) * 4;
    px[i] = (c >> 24) & 255; px[i + 1] = (c >> 16) & 255; px[i + 2] = (c >> 8) & 255; px[i + 3] = c & 255;
}

void Canvas::blendPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    if (x < 0 || y < 0 || x >= w || y >= h) return;
    size_t i = ((size_t)y * w + x) * 4;
    float fa = a / 255.0f;
    px[i] = (uint8_t)(r * fa + px[i] * (1 - fa));
    px[i + 1] = (uint8_t)(g * fa + px[i + 1] * (1 - fa));
    px[i + 2] = (uint8_t)(b * fa + px[i + 2] * (1 - fa));
    px[i + 3] = (uint8_t)(a + px[i + 3] * (1 - fa));
}

void Canvas::fillRect(int x0, int y0, int x1, int y1, uint32_t c) {
    x0 = std::max(0, x0); y0 = std::max(0, y0);
    x1 = std::min(w - 1, x1); y1 = std::min(h - 1, y1);
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) setPixel(x, y, c);
}

void Canvas::rectOutline(int x0, int y0, int x1, int y1, uint32_t c, int thick) {
    for (int t = 0; t < thick; t++) {
        fillRect(x0, y0 + t, x1, y0 + t, c);
        fillRect(x0, y1 - t, x1, y1 - t, c);
        fillRect(x0 + t, y0, x0 + t, y1, c);
        fillRect(x1 - t, y0, x1 - t, y1, c);
    }
}

void Canvas::drawLine(int x0, int y0, int x1, int y1, uint32_t c, int thick) {
    int dx = std::abs(x1 - x0), dy = -std::abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        for (int tx = 0; tx < thick; tx++)
            for (int ty = 0; ty < thick; ty++) setPixel(x0 + tx, y0 + ty, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void Canvas::drawCircle(int cx, int cy, int r, uint32_t c, bool filled, int thick) {
    if (filled) {
        for (int y = -r; y <= r; y++)
            for (int x = -r; x <= r; x++)
                if (x * x + y * y <= r * r) setPixel(cx + x, cy + y, c);
    } else {
        for (int a0 = 0; a0 < 360; a0 += 2) {
            double rad = a0 * 3.14159265 / 180.0;
            for (int t = 0; t < thick; t++)
                setPixel(cx + (int)std::lround(std::cos(rad) * (r - t)), cy + (int)std::lround(std::sin(rad) * (r - t)), c);
        }
    }
}

void Canvas::drawArc(int cx, int cy, int r, double a0Deg, double a1Deg, uint32_t c, int thick) {
    double sweep = a1Deg - a0Deg;
    int steps = std::max(8, (int)std::abs(sweep));
    for (int i = 0; i <= steps; i++) {
        double rad = (a0Deg + sweep * i / steps) * 3.14159265 / 180.0;
        for (int t = 0; t < thick; t++)
            setPixel(cx + (int)std::lround(std::cos(rad) * (r - t)), cy + (int)std::lround(std::sin(rad) * (r - t)), c);
    }
}

// Cached glyph lookup: rasterizes each (face,size,codepoint) once.
static const GlyphEntry& getGlyph(FontSet& fs, bool bold, float size, unsigned char ch) {
    uint64_t key = (uint64_t(bold ? 1 : 0) << 56) |
                   ((uint64_t)(uint32_t)(size * 4.0f + 0.5f) << 8) | (uint64_t)ch;
    auto it = fs.glyphCache.find(key);
    if (it != fs.glyphCache.end()) return it->second;
    stbtt_fontinfo& f = bold ? fs.bold : fs.regular;
    float scale = stbtt_ScaleForPixelHeight(&f, size);
    GlyphEntry e;
    int adv = 0, lsb = 0;
    stbtt_GetCodepointHMetrics(&f, ch, &adv, &lsb);
    e.advPx = adv * scale;
    int gw = 0, gh = 0, gx = 0, gy = 0;
    unsigned char* bmp = stbtt_GetCodepointBitmap(&f, scale, scale, ch, &gw, &gh, &gx, &gy);
    if (bmp && gw > 0 && gh > 0) {
        e.w = gw; e.h = gh; e.xoff = gx; e.yoff = gy;
        e.bits.assign(bmp, bmp + (size_t)gw * gh);
    }
    if (bmp) stbtt_FreeBitmap(bmp, nullptr);
    auto res = fs.glyphCache.emplace(key, std::move(e));
    return res.first->second;
}

float Canvas::textWidth(const std::string& s, float size, bool bold) {
    FontSet& fs = fonts();
    stbtt_fontinfo& f = bold ? fs.bold : fs.regular;
    float scale = stbtt_ScaleForPixelHeight(&f, size);
    float w = 0;
    int prev = 0;
    for (unsigned char ch : s) {
        if (prev) w += stbtt_GetCodepointKernAdvance(&f, prev, ch) * scale;
        w += getGlyph(fs, bold, size, ch).advPx;
        prev = ch;
    }
    return w;
}

void Canvas::drawText(int x, int y, const std::string& s, float size, uint32_t c, bool bold, int align) {
    FontSet& fs = fonts();
    stbtt_fontinfo& f = bold ? fs.bold : fs.regular;
    float scale = stbtt_ScaleForPixelHeight(&f, size);
    float tw = textWidth(s, size, bold);
    float cursor = (float)x - (align == 1 ? tw * 0.5f : (align == 2 ? tw : 0.0f));
    uint8_t r = (c >> 24) & 255, g = (c >> 16) & 255, b = (c >> 8) & 255, a = c & 255;
    int prev = 0;
    for (unsigned char ch : s) {
        if (prev) cursor += stbtt_GetCodepointKernAdvance(&f, prev, ch) * scale;
        const GlyphEntry& ge = getGlyph(fs, bold, size, ch);
        if (ge.w > 0 && ge.h > 0) {
            int baseX = (int)std::floor(cursor) + ge.xoff;
            int baseY = y + ge.yoff;
            for (int yy = 0; yy < ge.h; yy++) {
                const uint8_t* row = &ge.bits[(size_t)yy * ge.w];
                for (int xx = 0; xx < ge.w; xx++) {
                    uint8_t alpha = row[xx];
                    if (alpha) blendPixel(baseX + xx, baseY + yy, r, g, b, (uint8_t)(alpha * a / 255));
                }
            }
        }
        cursor += ge.advPx;
        prev = ch;
    }
}

void Canvas::uploadTex() {
    // Upload flipped vertically so canvas (0,0) top-left maps to UV (0,1):
    // painters draw with canvas y down = texture v up convention used by quads.
    if (flipScratch.size() != px.size()) flipScratch.assign(px.size(), 0);
    std::vector<uint8_t>& flipped = flipScratch;
    size_t row = (size_t)w * 4;
    for (int yy = 0; yy < h; yy++)
        std::memcpy(&flipped[(size_t)yy * row], &px[(size_t)(h - 1 - yy) * row], row);
    if (tex == 0) {
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, flipped.data());
    } else {
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, flipped.data());
    }
}

void Canvas::destroyTex() {
    if (tex) { glDeleteTextures(1, &tex); tex = 0; }
}

}  // namespace arifs
