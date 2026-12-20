// ariFS text rendering: embedded subset fonts (DejaVu) via stb_truetype,
// plus a tiny CPU rasterizer for cockpit displays / textures ("Canvas").
#pragma once
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include <stb/stb_truetype.h>

namespace arifs {

// One rasterized glyph (alpha bitmap + metrics at a specific pixel size).
// Cockpit displays repaint text many times per second; caching avoids
// re-rasterizing glyphs on every draw (a major CPU cost on mobile).
struct GlyphEntry {
    int w = 0, h = 0, xoff = 0, yoff = 0;
    float advPx = 0;                    // advance width in pixels at this size
    std::vector<uint8_t> bits;          // alpha bitmap, w*h (empty for space)
};

struct FontSet {
    stbtt_fontinfo regular;
    stbtt_fontinfo bold;
    bool ready = false;
    bool init();
    std::unordered_map<uint64_t, GlyphEntry> glyphCache;
};
FontSet& fonts();

// ---- Canvas: CPU RGBA surface that can be uploaded to a GL texture ----
struct Canvas {
    int w = 0, h = 0;
    std::vector<uint8_t> px;  // RGBA8, origin top-left
    unsigned int tex = 0;     // GL texture (managed by owner after upload)
    std::vector<uint8_t> flipScratch;  // reused row-flip buffer for uploadTex()

    void init(int width, int height);
    void clear(uint32_t rgba);
    void setPixel(int x, int y, uint32_t rgba);
    void blendPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b, uint8_t a);
    void fillRect(int x0, int y0, int x1, int y1, uint32_t rgba);
    void rectOutline(int x0, int y0, int x1, int y1, uint32_t rgba, int thick = 1);
    void drawLine(int x0, int y0, int x1, int y1, uint32_t rgba, int thick = 1);
    void drawCircle(int cx, int cy, int r, uint32_t rgba, bool filled, int thick = 1);
    void drawArc(int cx, int cy, int r, double a0Deg, double a1Deg, uint32_t rgba, int thick = 1);
    // y is the baseline. align: 0 left, 1 center, 2 right (x is anchor).
    void drawText(int x, int y, const std::string& s, float size, uint32_t rgba, bool bold = false, int align = 0);
    float textWidth(const std::string& s, float size, bool bold = false);
    void uploadTex();  // creates/updates GL texture (needs GL context current)
    void destroyTex();
};

inline uint32_t rgba(unsigned char r, unsigned char g, unsigned char b, unsigned char a = 255) {
    return (uint32_t(r) << 24) | (uint32_t(g) << 16) | (uint32_t(b) << 8) | a;
}

}  // namespace arifs
