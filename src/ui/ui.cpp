// ariFS UI implementation: menus, HUD, touch controls, pause — all painted
// onto a CPU canvas (see text.hpp) and presented through the renderer.
#include "ui.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace arifs {
namespace {

uint32_t C(int r, int g, int b, int a = 255) {
    return (uint32_t(r) << 24) | (uint32_t(g) << 16) | (uint32_t(b) << 8) | uint32_t(a);
}
const uint32_t kPanelFill = C(12, 19, 27, 232);
const uint32_t kPanelBorder = C(66, 104, 132, 255);
const uint32_t kBtnNormal = C(22, 34, 46, 238);
const uint32_t kBtnHover = C(36, 56, 76, 248);
const uint32_t kBtnPrimary = C(13, 84, 158, 250);
const uint32_t kBtnDanger = C(128, 36, 30, 245);
const uint32_t kTextWhite = C(238, 243, 247);
const uint32_t kTextDim = C(158, 174, 190);
const uint32_t kAccent = C(110, 205, 255);
const uint32_t kMagenta = C(232, 64, 204);
const uint32_t kGreen = C(92, 230, 130);
const uint32_t kAmber = C(255, 190, 70);

std::string todString(double h) {
    int hh = (int)std::floor(h) % 24;
    int mm = (int)std::lround((h - std::floor(h)) * 60.0);
    if (mm == 60) { mm = 0; hh = (hh + 1) % 24; }
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%02d:%02d", hh, mm);
    return buf;
}
std::string weatherDisplayName(const std::string& id) {
    if (id == "GoldenHour") return "Golden Hour";
    if (id == "Night") return "Clear Night";
    if (id == "Storm") return "Thunderstorm";
    return id;
}
uint32_t ecamColor(const std::string& s) {
    if (s.find("FAIL") != std::string::npos) return C(255, 100, 90);
    if (s.find("WARN") != std::string::npos) return C(255, 190, 70);
    return C(150, 215, 255);
}

}  // namespace

bool UI::init(Input* input) {
    input_ = input;
    canvas_.init(winW_, winH_);
    return true;
}

void UI::resize(int w, int h) {
    winW_ = std::max(1, w);
    winH_ = std::max(1, h);
    S_ = std::max(0.7f, std::min(winW_ / 1280.0f, winH_ / 800.0f));
    S_ = std::min(S_, 2.0f);
    canvas_.init(winW_, winH_);
}

void UI::setSetupFromSettings(const Settings& s, const World& world) {
    setupTod_ = s.timeOfDay;
    setupAirport_ = 0;
    for (size_t i = 0; i < world.airports().size(); i++)
        if (world.airports()[i].icao == s.lastAirportIcao) setupAirport_ = (int)i;
    setupWeather_ = 0;
    auto ids = weatherPresetIds();
    for (size_t i = 0; i < ids.size(); i++)
        if (ids[i] == s.lastWeatherId) setupWeather_ = (int)i;
}

// --------------------------------------------------------------- pointers
bool UI::fingerDownEdge(int i) const {
    if (!input_) return false;
    return input_->fingers[i].down && !prevFingerDown_[i];
}
bool UI::anyFingerDown() const {
    if (!input_) return false;
    for (auto& f : input_->fingers) if (f.down) return true;
    return false;
}
UI::Pt UI::primaryPos() const {
    if (!input_) return {0, 0};
    if (input_->mouseDown || input_->mouseClicked) return {input_->mouseX, input_->mouseY};
    for (auto& f : input_->fingers)
        if (f.down) return {f.x * winW_, f.y * winH_};
    return {input_->mouseX, input_->mouseY};
}
bool UI::primaryDown() const {
    if (!input_) return false;
    return input_->mouseDown || anyFingerDown();
}
static bool insideRect(float x, float y, float rx, float ry, float rw, float rh) {
    return x >= rx && x <= rx + rw && y >= ry && y <= ry + rh;
}
bool UI::pointerClickedAt(float x, float y, float w, float h) const {
    if (!input_) return false;
    if (input_->mouseClicked && insideRect(input_->mouseX, input_->mouseY, x, y, w, h)) return true;
    for (int i = 0; i < 8; i++) {
        if (fingerDownEdge(i)) {
            float fx = input_->fingers[i].x * winW_, fy = input_->fingers[i].y * winH_;
            if (insideRect(fx, fy, x, y, w, h)) return true;
        }
    }
    return false;
}
bool UI::pointerDownAt(float x, float y, float w, float h) const {
    Pt p = primaryPos();
    return primaryDown() && insideRect(p.x, p.y, x, y, w, h);
}

// --------------------------------------------------------------- widgets
void UI::panel(float x, float y, float w, float h, uint32_t fill, uint32_t border) {
    float r = 12 * S_;
    canvas_.fillRect((int)(x + r), (int)y, (int)(x + w - r), (int)(y + h), fill);
    canvas_.fillRect((int)x, (int)(y + r), (int)(x + w), (int)(y + h - r), fill);
    canvas_.drawCircle((int)(x + r), (int)(y + r), (int)r, fill, true);
    canvas_.drawCircle((int)(x + w - r), (int)(y + r), (int)r, fill, true);
    canvas_.drawCircle((int)(x + r), (int)(y + h - r), (int)r, fill, true);
    canvas_.drawCircle((int)(x + w - r), (int)(y + h - r), (int)r, fill, true);
    canvas_.rectOutline((int)x, (int)y, (int)(x + w), (int)(y + h), border, 1);
}

bool UI::button(float x, float y, float w, float h, const std::string& label, bool primary, bool enabled, bool danger) {
    Pt p = primaryPos();
    bool hover = enabled && insideRect(p.x, p.y, x, y, w, h);
    uint32_t fill = !enabled ? C(30, 36, 44, 200) : danger ? kBtnDanger : primary ? kBtnPrimary : (hover ? kBtnHover : kBtnNormal);
    panel(x, y, w, h, fill, enabled ? (primary ? C(80, 170, 255) : C(74, 104, 128)) : C(70, 78, 88));
    uint32_t tc = enabled ? kTextWhite : C(120, 130, 142);
    canvas_.drawText((int)(x + w / 2), (int)(y + h / 2 + 7 * S_), label, 19 * S_, tc, true, 1);
    if (enabled && pointerClickedAt(x, y, w, h)) {
        if (audio_) audio_->click();
        return true;
    }
    return false;
}

bool UI::segmented(float x, float y, float w, float h, const std::vector<std::string>& labels, int& selected) {
    bool changed = false;
    float n = (float)labels.size();
    float bw = w / n;
    for (size_t i = 0; i < labels.size(); i++) {
        bool sel = (int)i == selected;
        if (button(x + i * bw + 2, y, bw - 4, h, labels[i], sel)) {
            selected = (int)i;
            changed = true;
        }
    }
    return changed;
}

double UI::slider(const std::string& id, float x, float y, float w, double value, double vmin, double vmax) {
    float h = 30 * S_;
    float frac = (float)((value - vmin) / std::max(1e-6, vmax - vmin));
    frac = std::max(0.0f, std::min(1.0f, frac));
    // track
    canvas_.fillRect((int)x, (int)(y + h / 2 - 3 * S_), (int)(x + w), (int)(y + h / 2 + 3 * S_), C(52, 64, 78));
    canvas_.fillRect((int)x, (int)(y + h / 2 - 3 * S_), (int)(x + w * frac), (int)(y + h / 2 + 3 * S_), kAccent);
    // knob
    float kx = x + w * frac;
    canvas_.drawCircle((int)kx, (int)(y + h / 2), (int)(11 * S_), C(220, 228, 236), true);
    canvas_.drawCircle((int)kx, (int)(y + h / 2), (int)(11 * S_), C(90, 120, 145), false, 2);
    if (pointerDownAt(x - 8 * S_, y - 6 * S_, w + 16 * S_, h + 12 * S_)) activeSlider_ = id;
    if (activeSlider_ == id && primaryDown()) {
        Pt p = primaryPos();
        float f = std::max(0.0f, std::min(1.0f, (p.x - x) / w));
        value = vmin + f * (vmax - vmin);
        return value;
    }
    if (!primaryDown() && activeSlider_ == id) activeSlider_.clear();
    return value;
}

bool UI::toggleWidget(float x, float y, float w, const std::string& label, bool& value) {
    canvas_.drawText((int)x, (int)(y + 19 * S_), label, 17 * S_, kTextWhite, false, 0);
    float sw = 58 * S_, sh = 28 * S_;
    float sx = x + w - sw;
    bool hover = insideRect(primaryPos().x, primaryPos().y, sx, y, sw, sh);
    panel(sx, y, sw, sh, value ? C(16, 120, 70) : C(44, 54, 66), hover ? kAccent : C(90, 110, 130));
    canvas_.drawCircle((int)(sx + (value ? sw - 15 * S_ : 15 * S_)), (int)(y + sh / 2), (int)(10 * S_), C(235, 240, 245), true);
    if (pointerClickedAt(sx, y, sw, sh)) {
        value = !value;
        if (audio_) audio_->click();
        return true;
    }
    return false;
}

void UI::chip(float x, float y, const std::string& label, uint32_t color, bool filled) {
    float w = textW(label, 14 * S_, true) + 20 * S_;
    float h = 24 * S_;
    if (filled) {
        panel(x, y, w, h, color, color);
        canvas_.drawText((int)(x + w / 2), (int)(y + h - 6 * S_), label, 14 * S_, C(10, 12, 16), true, 1);
    } else {
        panel(x, y, w, h, C(14, 20, 27, 210), color);
        canvas_.drawText((int)(x + w / 2), (int)(y + h - 6 * S_), label, 14 * S_, color, true, 1);
    }
}
// (chip returns void; layout advances by recomputing widths - see drawFlightHud)

// --------------------------------------------------------------- screens
void UI::drawMenu(const UiFrameData& d, UiActionsOut& out) {
    float W = (float)winW_, H = (float)winH_;
    // left scrim gradient
    for (int i = 0; i < 46; i++) {
        int a = (int)(185 * (1.0 - i / 46.0));
        canvas_.fillRect((int)(i * 13 * S_), 0, (int)((i + 1) * 13 * S_), (int)H, C(8, 12, 18, a));
    }
    float tx = 64 * S_;
    canvas_.drawText((int)tx, (int)(138 * S_), "ari", 88 * S_, kTextWhite, true, 0);
    float tw = textW("ari", 88 * S_, true);
    canvas_.drawText((int)(tx + tw), (int)(138 * S_), "FS", 88 * S_, kAccent, true, 0);
    canvas_.drawText((int)(tx + 4 * S_), (int)(172 * S_), "A I R B U S   A 3 2 0   F L I G H T   S I M U L A T O R", 16 * S_, kTextDim, false, 0);
    float bx = tx, bw = 310 * S_, bh = 54 * S_, gap = 13 * S_;
    float by = 215 * S_;
    if (button(bx, by, bw, bh, d.hasSave ? "CONTINUE FLIGHT" : "CONTINUE (NO SAVE)", false, d.hasSave)) {
        out.loadFlight = true;
    }
    by += bh + gap;
    if (d.hasSave && !d.saveLabel.empty())
        canvas_.drawText((int)bx, (int)(by - 4 * S_), d.saveLabel, 13 * S_, kTextDim, false, 0);
    if (button(bx, by, bw, bh, "NEW FLIGHT", true)) screen_ = UiScreen::Setup;
    by += bh + gap;
    if (button(bx, by, bw, bh, "SETTINGS")) openSettings(UiScreen::Menu);
    by += bh + gap;
    if (button(bx, by, bw, bh, "CONTROLS")) screen_ = UiScreen::Controls;
    by += bh + gap;
    if (button(bx, by, bw, bh, "EXIT", false, true, true)) out.quitApp = true;

    canvas_.drawText((int)tx, (int)(H - 52 * S_),
                     "Last session: " + settings.lastAirportIcao + " · " + weatherDisplayName(settings.lastWeatherId) + " · " + todString(settings.timeOfDay),
                     15 * S_, kTextDim, false, 0);
    canvas_.drawText((int)tx, (int)(H - 26 * S_), "ariFS v1.1 — native C++20 · SDL3 · OpenGL · fully offline", 13 * S_, C(110, 124, 140), false, 0);

    // aircraft info card bottom-right
    float cw = 400 * S_, ch = 128 * S_;
    float cx = W - cw - 36 * S_, cy = H - ch - 36 * S_;
    panel(cx, cy, cw, ch, C(10, 16, 24, 205), kPanelBorder);
    canvas_.drawText((int)(cx + 22 * S_), (int)(cy + 34 * S_), "AIRBUS A320neo", 22 * S_, kTextWhite, true, 0);
    canvas_.drawText((int)(cx + 22 * S_), (int)(cy + 60 * S_), "Fully simulated FBW, autopilot,", 15 * S_, kTextDim, false, 0);
    canvas_.drawText((int)(cx + 22 * S_), (int)(cy + 82 * S_), "autothrottle, ECAM and weather.", 15 * S_, kTextDim, false, 0);
    canvas_.drawText((int)(cx + 22 * S_), (int)(cy + 108 * S_), "Cold & dark starts supported — or jump straight to final.", 15 * S_, kTextDim, false, 0);
}

void UI::drawSetup(const UiFrameData& d, UiActionsOut& out) {
    float W = (float)winW_, H = (float)winH_;
    canvas_.fillRect(0, 0, (int)W, (int)H, C(6, 9, 13, 170));
    float pw = std::min(1040 * S_, W - 60 * S_);
    float ph = 648 * S_;
    float px = (W - pw) / 2, py = std::max(18 * S_, (H - ph) / 2);
    panel(px, py, pw, ph, kPanelFill, kPanelBorder);
    canvas_.drawText((int)(px + 30 * S_), (int)(py + 44 * S_), "NEW FLIGHT", 28 * S_, kTextWhite, true, 0);
    if (button(px + pw - 150 * S_, py + 18 * S_, 122 * S_, 40 * S_, "BACK")) screen_ = UiScreen::Menu;
    float y = py + 78 * S_;
    auto sectionTitle = [&](const char* t) {
        canvas_.drawText((int)(px + 30 * S_), (int)(y), t, 15 * S_, kAccent, true, 0);
        y += 12 * S_;
    };
    // aircraft
    sectionTitle("AIRCRAFT");
    float cardW = (pw - 60 * S_) / 3, cardH = 64 * S_;
    panel(px + 30 * S_, y, cardW, cardH, C(16, 52, 86, 240), kAccent);
    canvas_.drawText((int)(px + 46 * S_), (int)(y + 26 * S_), "AIRBUS A320neo", 18 * S_, kTextWhite, true, 0);
    canvas_.drawText((int)(px + 46 * S_), (int)(y + 48 * S_), "Fully flyable · cold & dark", 13 * S_, kTextDim, false, 0);
    panel(px + 30 * S_ + cardW + 14 * S_, y, cardW, cardH, C(22, 28, 36, 200), C(70, 78, 88));
    canvas_.drawText((int)(px + 46 * S_ + cardW + 14 * S_), (int)(y + 26 * S_), "A321neo", 17 * S_, C(120, 130, 142), true, 0);
    canvas_.drawText((int)(px + 46 * S_ + cardW + 14 * S_), (int)(y + 48 * S_), "In development", 13 * S_, C(105, 114, 126), false, 0);
    panel(px + 30 * S_ + 2 * (cardW + 14 * S_), y, cardW, cardH, C(22, 28, 36, 200), C(70, 78, 88));
    canvas_.drawText((int)(px + 46 * S_ + 2 * (cardW + 14 * S_)), (int)(y + 26 * S_), "A350-900", 17 * S_, C(120, 130, 142), true, 0);
    canvas_.drawText((int)(px + 46 * S_ + 2 * (cardW + 14 * S_)), (int)(y + 48 * S_), "In development", 13 * S_, C(105, 114, 126), false, 0);
    y += cardH + 22 * S_;
    // airport
    sectionTitle("AIRPORT");
    if (d.world) {
        int idx = 0;
        for (const auto& ap : d.world->airports()) {
            float ax = px + 30 * S_ + idx * (cardW + 14 * S_);
            bool sel = idx == setupAirport_;
            panel(ax, y, cardW, cardH, sel ? C(16, 52, 86, 240) : C(20, 30, 42, 235), sel ? kAccent : C(74, 104, 128));
            char buf[96];
            std::snprintf(buf, sizeof(buf), "%s — %s", ap.icao.c_str(), ap.name.c_str());
            canvas_.drawText((int)(ax + 16 * S_), (int)(y + 26 * S_), buf, 17 * S_, kTextWhite, true, 0);
            int rwy2 = ap.runwayNumber + 18 > 36 ? ap.runwayNumber - 18 : ap.runwayNumber + 18;
            std::snprintf(buf, sizeof(buf), "RWY %02d/%02d · %.0f×%.0f m %s · elev %.0f m",
                          ap.runwayNumber, rwy2, ap.runwayLengthM, ap.runwayWidthM,
                          ap.grassStrip ? "grass" : "paved", ap.elevationM);
            canvas_.drawText((int)(ax + 16 * S_), (int)(y + 48 * S_), buf, 13 * S_, kTextDim, false, 0);
            if (pointerClickedAt(ax, y, cardW, cardH)) { setupAirport_ = idx; if (audio_) audio_->click(); }
            idx++;
        }
    }
    y += cardH + 22 * S_;
    // start mode
    sectionTitle("START MODE");
    segmented(px + 30 * S_, y, pw - 60 * S_, 46 * S_, {"Cold & Dark", "Ready for Takeoff", "Final Approach"}, setupMode_);
    y += 46 * S_ + 22 * S_;
    // weather
    sectionTitle("WEATHER");
    {
        auto ids = weatherPresetIds();
        float wx = px + 30 * S_;
        float wmax = px + pw - 30 * S_;
        float wy = y;
        for (size_t i = 0; i < ids.size(); i++) {
            std::string label = weatherDisplayName(ids[i]);
            float bw2 = textW(label, 16 * S_, true) + 34 * S_;
            if (wx + bw2 > wmax) { wx = px + 30 * S_; wy += 50 * S_; }
            if (button(wx, wy, bw2, 42 * S_, label, (int)i == setupWeather_)) {
                setupWeather_ = (int)i;
                setupTod_ = weatherPreset(ids[i]).timeOfDay;
            }
            wx += bw2 + 10 * S_;
        }
        y = wy + 42 * S_ + 18 * S_;
    }
    // time of day
    sectionTitle("TIME OF DAY");
    float sv = (float)slider("tod", px + 30 * S_, y, pw - 220 * S_, setupTod_, 0.0, 24.0);
    setupTod_ = sv;
    canvas_.drawText((int)(px + pw - 180 * S_), (int)(y + 20 * S_), todString(setupTod_), 20 * S_, kTextWhite, true, 0);
    y += 52 * S_;
    // launch
    float ly = py + ph - 78 * S_;
    if (button(px + pw - 300 * S_, ly, 270 * S_, 56 * S_, "LAUNCH FLIGHT", true)) {
        out.startFlight = true;
        out.startAirport = setupAirport_;
        out.startMode = setupMode_;
        auto ids = weatherPresetIds();
        out.weatherId = ids[std::max(0, std::min((int)ids.size() - 1, setupWeather_))];
        out.timeOfDay = setupTod_;
    }
    (void)ph;
}

void UI::drawSettings(const UiFrameData& d, UiActionsOut& out) {
    (void)d;
    float W = (float)winW_, H = (float)winH_;
    canvas_.fillRect(0, 0, (int)W, (int)H, C(6, 9, 13, 170));
    float pw = std::min(820 * S_, W - 60 * S_);
    float ph = 716 * S_;
    float px = (W - pw) / 2, py = std::max(18 * S_, (H - ph) / 2);
    panel(px, py, pw, ph, kPanelFill, kPanelBorder);
    canvas_.drawText((int)(px + 30 * S_), (int)(py + 44 * S_), "SETTINGS", 28 * S_, kTextWhite, true, 0);
    float y = py + 84 * S_;
    auto rowTitle = [&](const char* t) {
        canvas_.drawText((int)(px + 30 * S_), (int)(y), t, 15 * S_, kAccent, true, 0);
        y += 14 * S_;
    };
    rowTitle("GRAPHICS PRESET");
    float segsW = pw - 250 * S_;
#ifdef ARIFS_GLES
    {
        int seg = std::max(0, std::min(2, settings.graphicsPreset - 5));
        segmented(px + 30 * S_, y, segsW, 44 * S_, {"Performance", "Balanced", "High"}, seg);
        settings.graphicsPreset = 5 + seg;
    }
#else
    segmented(px + 30 * S_, y, segsW, 44 * S_, {"Performance", "Low", "Medium", "High", "Ultra"}, settings.graphicsPreset);
#endif
    if (button(px + 30 * S_ + segsW + 14 * S_, y, 190 * S_, 44 * S_, "AUTO-DETECT")) out.autoPreset = true;
    y += 62 * S_;
    rowTitle("VOLUME");
    settings.volume = slider("vol", px + 30 * S_, y, pw - 160 * S_, settings.volume, 0.0, 1.0);
    {
        char buf[16]; std::snprintf(buf, sizeof(buf), "%.0f%%", settings.volume * 100);
        canvas_.drawText((int)(px + pw - 120 * S_), (int)(y + 20 * S_), buf, 17 * S_, kTextWhite, true, 0);
    }
    y += 58 * S_;
    rowTitle("MOUSE / STICK SENSITIVITY");
    settings.sensitivity = slider("sens", px + 30 * S_, y, pw - 160 * S_, settings.sensitivity, 0.3, 2.5);
    {
        char buf[16]; std::snprintf(buf, sizeof(buf), "%.2f", settings.sensitivity);
        canvas_.drawText((int)(px + pw - 120 * S_), (int)(y + 20 * S_), buf, 17 * S_, kTextWhite, true, 0);
    }
    y += 58 * S_;
    rowTitle("CONTROL DEADZONE (GAMEPAD / JOYSTICK)");
    settings.deadzone = slider("dz", px + 30 * S_, y, pw - 160 * S_, settings.deadzone, 0.0, 0.35);
    y += 58 * S_;
    toggleWidget(px + 30 * S_, y, pw - 60 * S_, "Invert Y axis", settings.invertY);
    y += 44 * S_;
    toggleWidget(px + 30 * S_, y, pw - 60 * S_, "Touch controls (virtual joystick & sliders)", settings.touchControls);
    y += 44 * S_;
    toggleWidget(px + 30 * S_, y, pw - 60 * S_, "Gyro tilt assist (mobile devices)", settings.gyroControl);
    y += 58 * S_;
    rowTitle("TOUCH CONTROLS OPACITY");
    settings.touchOpacity = slider("top", px + 30 * S_, y, pw - 160 * S_, settings.touchOpacity, 0.3, 1.0);
    {
        char buf[16]; std::snprintf(buf, sizeof(buf), "%.0f%%", settings.touchOpacity * 100);
        canvas_.drawText((int)(px + pw - 120 * S_), (int)(y + 20 * S_), buf, 17 * S_, kTextWhite, true, 0);
    }
    y += 58 * S_;
    if (button(px + 30 * S_, y, 340 * S_, 40 * S_, "RESET TOUCH LAYOUT")) settings.touchBtnOffsets.clear();
    y += 54 * S_;
    canvas_.drawText((int)(px + 30 * S_), (int)(y), "Changes apply immediately and are saved automatically.", 14 * S_, kTextDim, false, 0);
    if (button(px + pw - 190 * S_, py + ph - 68 * S_, 160 * S_, 46 * S_, "BACK")) screen_ = settingsBack_;
}

void UI::drawControls(const UiFrameData& d, UiActionsOut& out) {
    (void)d; (void)out;
    float W = (float)winW_, H = (float)winH_;
    canvas_.fillRect(0, 0, (int)W, (int)H, C(6, 9, 13, 185));
    float pw = std::min(1060 * S_, W - 50 * S_);
    float ph = 640 * S_;
    float px = (W - pw) / 2, py = std::max(16 * S_, (H - ph) / 2);
    panel(px, py, pw, ph, kPanelFill, kPanelBorder);
    canvas_.drawText((int)(px + 30 * S_), (int)(py + 44 * S_), "CONTROLS", 28 * S_, kTextWhite, true, 0);
    struct Row { const char* label; const char* keys; };
    static const Row rowsL[] = {
        {"Pitch (nose up/down)", "S / ↓   ·   W / ↑"},
        {"Roll", "D / →   ·   A / ←"},
        {"Rudder", "E   ·   Q"},
        {"Throttle", "PgUp / PgDn · wheel"},
        {"Wheel brakes (hold)", "B"},
        {"Parking brake", "Space"},
        {"Landing gear", "G"},
        {"Flaps down / up", "F / Shift+F"},
        {"Speedbrake lever", "=  /  -"},
        {"Autopilot master", "1"},
        {"Autothrottle", "2"},
        {"Approach (arm/capture)", "3"},
        {"AP modes HDG · ALT · VS", "4 · 5 · 6"},
        {"AP knobs heading / altitude", "[ ]  /  ; '"},
    };
    static const Row rowsR[] = {
        {"Camera next / previous", "V / Shift+V"},
        {"Cockpit seat (L/R)", "Shift+C"},
        {"Landing lights", "L"},
        {"Time of day +1h / −1h", "T / Shift+T"},
        {"Electrical: BAT1 BAT2 EXT", "7 · 8 · 9"},
        {"APU start/stop", "0 or C"},
        {"Engine 1 / 2 start", "Z · X"},
        {"Quick save / load", "F5 / F9"},
        {"Reset flight", "F2"},
        {"Pause menu", "Esc or P"},
        {"Look around (cockpit)", "Hold right mouse + drag"},
    };
    float col1 = px + 34 * S_, col2 = px + pw / 2 + 10 * S_;
    float y = py + 92 * S_;
    auto drawRows = [&](const Row* rows, int n, float x) {
        float yy = y;
        for (int i = 0; i < n; i++) {
            canvas_.drawText((int)x, (int)(yy + 16 * S_), rows[i].label, 16 * S_, kTextDim, false, 0);
            canvas_.drawText((int)(x + pw / 2 - 60 * S_), (int)(yy + 16 * S_), rows[i].keys, 16 * S_, kTextWhite, true, 2);
            yy += 32 * S_;
        }
        return yy;
    };
    float yEnd = drawRows(rowsL, (int)(sizeof(rowsL) / sizeof(rowsL[0])), col1);
    drawRows(rowsR, (int)(sizeof(rowsR) / sizeof(rowsR[0])), col2);
    y = yEnd + 16 * S_;
    canvas_.drawText((int)(px + 34 * S_), (int)(y), "Gamepad / joystick: left stick pitch & roll, right stick rudder,", 15 * S_, kTextDim, false, 0);
    y += 22 * S_;
    canvas_.drawText((int)(px + 34 * S_), (int)(y), "RT/LT throttle, A gear, X/Y flaps, Start pause (first device is used).", 15 * S_, kTextDim, false, 0);
    y += 22 * S_;
    canvas_.drawText((int)(px + 34 * S_), (int)(y), "Touch: virtual joystick (bottom-left), throttle slider (right), rudder slider.", 15 * S_, kTextDim, false, 0);
    if (button(px + pw - 190 * S_, py + ph - 68 * S_, 160 * S_, 46 * S_, "BACK")) screen_ = UiScreen::Menu;
}

void UI::drawFlightHud(const UiFrameData& d, UiActionsOut& out) {
    (void)out;
    if (!d.tm || !d.sys) return;
    const Telemetry& tm = *d.tm;
    const A320Systems& sys = *d.sys;
    float W = (float)winW_, H = (float)winH_;
    float x = 14 * S_, y = 12 * S_;
    auto chipRow = [&](const std::string& label, bool on, uint32_t color) {
        chip(x, y, label, color, on);
        x += textW(label, 14 * S_, true) + 20 * S_ + 8 * S_;
    };
    chipRow("AP", sys.ap.master, kMagenta);
    chipRow("ATH", sys.athActive, kMagenta);
    if (sys.ap.appArmed) chipRow("APP*", sys.ap.appMode ? kMagenta : C(120, 160, 190), sys.ap.appMode);
    if (sys.ap.appMode) chipRow("APP", true, kMagenta);
    if (sys.ap.locCaptured) chipRow("LOC", true, kGreen);
    if (sys.ap.gsCaptured) chipRow("G/S", true, kGreen);
    {
        double ext = sys.surfaces.gearTransit;
        if (ext > 0.97 && sys.surfaces.gearDown) { chip(x, y, "GEAR ▼", kGreen, true); }
        else if (ext < 0.03) { chip(x, y, "GEAR ▲", C(120, 130, 142), false); }
        else { chip(x, y, "GEAR TRANSIT", kAmber, true); }
        x += textW("GEAR TRANSIT", 14 * S_, true) + 28 * S_;
    }
    {
        char buf[24];
        std::snprintf(buf, sizeof(buf), "CONF %d", sys.surfaces.flapConfig);
        chip(x, y, buf, C(150, 200, 240), false);
        x += textW(buf, 14 * S_, true) + 28 * S_;
    }
    if (sys.surfaces.parkingBrake) { chip(x, y, "PARK BK", C(255, 90, 80), true); x += textW("PARK BK", 14 * S_, true) + 28 * S_; }
    if (d.landingLights) { chip(x, y, "LDG LT", C(255, 230, 150), true); x += textW("LDG LT", 14 * S_, true) + 28 * S_; }
    if (sys.engines[0].reverser > 0.1 || sys.engines[1].reverser > 0.1) {
        chip(x, y, "REV", kAmber, true);
        x += textW("REV", 14 * S_, true) + 28 * S_;
    }
    if (sys.fms.managedHdg && sys.fms.activeWpt >= 0 && sys.fms.activeWpt < (int)sys.fms.route.size()) {
        std::string navLabel = "NAV " + sys.fms.route[sys.fms.activeWpt];
        chip(x, y, navLabel, kMagenta, true);
    }
    // warnings (top-left under chips)
    {
        float wy = y + 36 * S_;
        int shown = 0;
        for (auto& line : sys.ecam) {
            if (shown++ >= 3) break;
            uint32_t col = ecamColor(line);
            float tw = textW(line, 15 * S_, true) + 18 * S_;
            panel(14 * S_, wy, tw, 24 * S_, C(12, 14, 18, 215), col);
            canvas_.drawText((int)(14 * S_ + 9 * S_), (int)(wy + 18 * S_), line, 15 * S_, col, true, 0);
            wy += 30 * S_;
        }
        if (sys.masterWarning) {
            panel(14 * S_, wy, textW("MASTER WARNING", 16 * S_, true) + 24 * S_, 28 * S_, C(170, 28, 22, 240), C(255, 120, 110));
            canvas_.drawText((int)(14 * S_ + 12 * S_), (int)(wy + 21 * S_), "MASTER WARNING", 16 * S_, kTextWhite, true, 0);
        }
    }
    // top-right: FPS + clock + weather
    {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.0f FPS", d.fps);
        canvas_.drawText((int)(W - 16 * S_), (int)(38 * S_), buf, 18 * S_, kTextWhite, true, 2);
        std::string wxname = d.wx ? d.wx->name : "";
        std::string clk = d.wx ? todString(d.wx->timeOfDay) : "";
        canvas_.drawText((int)(W - 16 * S_), (int)(62 * S_), clk + "  " + wxname, 15 * S_, kTextDim, false, 2);
    }
    // camera hint top-center
    {
        static const char* camNames[10] = {"CHASE CAM", "COCKPIT — CAPTAIN", "COCKPIT — FIRST OFFICER",
                                           "OVERHEAD PANEL", "CENTER PEDESTAL", "MAIN PANEL",
                                           "EXT FRONT", "EXT REAR", "LEFT WING", "RIGHT WING"};
        int cm = std::max(0, std::min(9, d.cameraMode));
        canvas_.drawText((int)(W / 2), (int)(30 * S_),
                         std::string(camNames[cm]) + " — V camera · drag to look · double-tap resets view",
                         13 * S_, C(140, 155, 170, 200), false, 1);
    }
    // bottom-left flight data
    {
        struct Cell { const char* label; std::string value; };
        char b1[32], b2[32], b3[32], b4[32];
        std::snprintf(b1, sizeof(b1), "%d", (int)std::lround(tm.iasMs * 1.943844));
        std::snprintf(b2, sizeof(b2), "%d", (int)std::lround(d.altFt));
        int vs = (int)std::lround(tm.vspeedMs * 196.85);
        std::snprintf(b3, sizeof(b3), "%+d", vs);
        int hdg = (int)std::lround(tm.headingDeg);
        if (hdg < 0) hdg += 360;
        std::snprintf(b4, sizeof(b4), "%03d", hdg % 360);
        Cell cells[4] = {{"IAS KT", b1}, {"ALT FT", b2}, {"VS FPM", b3}, {"HDG", b4}};
        float cw = 104 * S_, ch = 58 * S_;
        float cx0 = 14 * S_, cy0 = H - ch - 14 * S_;
        for (int i = 0; i < 4; i++) {
            float cx = cx0 + i * (cw + 8 * S_);
            panel(cx, cy0, cw, ch, C(10, 15, 22, 205), C(58, 82, 104));
            canvas_.drawText((int)(cx + cw / 2), (int)(cy0 + 16 * S_), cells[i].label, 12 * S_, kTextDim, true, 1);
            canvas_.drawText((int)(cx + cw / 2), (int)(cy0 + 44 * S_), cells[i].value, 23 * S_, kTextWhite, true, 1);
        }
    }
    // bottom-right engine bars
    {
        float bw2 = 150 * S_, bh2 = 92 * S_;
        float cx = W - bw2 - 14 * S_, cy = H - bh2 - 14 * S_;
        panel(cx, cy, bw2, bh2, C(10, 15, 22, 205), C(58, 82, 104));
        for (int i = 0; i < 2; i++) {
            const EngineState& e = sys.engines[i];
            float bx = cx + 18 * S_ + i * 62 * S_;
            float barH = 44 * S_;
            canvas_.fillRect((int)bx, (int)(cy + 14 * S_), (int)(bx + 22 * S_), (int)(cy + 14 * S_ + barH), C(28, 36, 46));
            float fill = std::max(0.0, std::min(1.0, e.n1 / 110.0));
            uint32_t col = e.mode == EngineState::Mode::Failed ? C(255, 90, 80) : e.n1 > 95 ? C(255, 190, 70) : kGreen;
            canvas_.fillRect((int)bx, (int)(cy + 14 * S_ + barH * (1 - fill)), (int)(bx + 22 * S_), (int)(cy + 14 * S_ + barH), col);
            char buf[24];
            std::snprintf(buf, sizeof(buf), "%.0f%%", e.n1);
            canvas_.drawText((int)(bx + 11 * S_), (int)(cy + 14 * S_ + barH + 17 * S_), buf, 13 * S_, kTextWhite, true, 1);
        }
        char buf[24];
        std::snprintf(buf, sizeof(buf), "THR %.0f%%", d.throttle * 100);
        canvas_.drawText((int)(cx + bw2 - 10 * S_), (int)(cy + 16 * S_), buf, 13 * S_, kAccent, true, 2);
    }
    // contextual hint (bottom-center)
    {
        std::string hint;
        const SurfaceCmd& sf = sys.surfaces;
        bool engRunning = sys.engines[0].running() || sys.engines[1].running();
        if (!sys.bat1 || !sys.bat2) hint = "Overhead: BAT 1 + BAT 2 on — keys 7 / 8";
        else if (!engRunning && !sys.apuRunning && !sys.extPower) hint = "Start APU (key 0) or connect EXT PWR (key 9)";
        else if (!engRunning) hint = "Start engines: Z = ENG 1 · X = ENG 2 — watch N1 spool up";
        else if (sf.parkingBrake && tm.onGround) hint = "Release parking brake (Space), then throttle up (PgUp)";
        else if (tm.onGround && !sf.gearDown) hint = "Gear is up?? — press G";
        if (!hint.empty()) {
            float tw = textW(hint, 16 * S_, true) + 36 * S_;
            float hx = (W - tw) / 2, hy = H - 44 * S_;
            panel(hx, hy, tw, 32 * S_, C(10, 16, 24, 215), kAccent);
            canvas_.drawText((int)(W / 2), (int)(hy + 22 * S_), hint, 16 * S_, kTextWhite, true, 1);
        }
        canvas_.drawText((int)(W / 2), (int)(H - 12 * S_), "Esc — menu", 12 * S_, C(130, 144, 158, 190), false, 1);
    }
}

void UI::drawTouchControls(const UiFrameData& d, UiActionsOut& out) {
    (void)out;
    if (!input_) return;
    bool showTouch = settings.touchControls || input_->anyTouchSeen;
    input_->touchBrake = false;
    input_->touchStickActive = false;
    if (!showTouch) { input_->touchThrottleActive = false; return; }
    float W = (float)winW_, H = (float)winH_;
    float offX = (float)settings.touchOffsetX * S_, offY = (float)settings.touchOffsetY * S_;
    float top_ = (float)std::max(0.3, std::min(1.0, settings.touchOpacity));
    auto TC = [&](int r, int g, int b, int a) { return C(r, g, b, (int)(a * top_)); };
    // --- layout edit toggle (top-right chip)
    {
        float ex = W - 206 * S_ + offX, ey = 52 * S_ + offY;
        if (button(ex, ey, 190 * S_, 40 * S_, layoutEdit_ ? "LAYOUT: ON" : "LAYOUT"))
            layoutEdit_ = !layoutEdit_;
        if (layoutEdit_)
            canvas_.drawText((int)(W / 2), (int)(56 * S_), "Drag the buttons to reposition them — tap LAYOUT when done",
                             14 * S_, kAccent, true, 1);
    }
    // --- virtual joystick (bottom-left)
    {
        float bx = 170 * S_ + offX, by = H - 190 * S_ + offY;
        float baseR = 84 * S_, knobR = 70 * S_;
        // capture
        if (joyFinger_ < 0) {
            for (int i = 0; i < 8; i++) {
                if (fingerDownEdge(i)) {
                    float fx = input_->fingers[i].x * winW_, fy = input_->fingers[i].y * winH_;
                    if (std::hypot(fx - bx, fy - by) < baseR + 30 * S_) joyFinger_ = i;
                }
            }
        }
        float dx = 0, dy = 0;
        if (joyFinger_ >= 0) {
            auto& f = input_->fingers[joyFinger_];
            if (!f.down) {
                joyFinger_ = -1;
            } else {
                float fx = f.x * winW_, fy = f.y * winH_;
                dx = fx - bx; dy = fy - by;
                float len = std::hypot(dx, dy);
                if (len > knobR) { dx *= knobR / len; dy *= knobR / len; }
                input_->touchStickActive = true;
                input_->touchRoll = std::max(-1.0, std::min(1.0, (double)(dx / knobR)));
                input_->touchPitch = std::max(-1.0, std::min(1.0, (double)(-dy / knobR)));
            }
        }
        if (joyFinger_ < 0) { input_->touchRoll = 0; input_->touchPitch = 0; }
        canvas_.drawCircle((int)bx, (int)by, (int)baseR, TC(20, 30, 42, 150), true);
        canvas_.drawCircle((int)bx, (int)by, (int)baseR, TC(110, 170, 220, 220), false, 2);
        canvas_.drawCircle((int)(bx + dx), (int)(by + dy), (int)(34 * S_), TC(120, 190, 255, 230), true);
        canvas_.drawText((int)bx, (int)(by + baseR + 18 * S_), "STICK", 12 * S_, kTextDim, true, 1);
    }
    // --- throttle slider (right vertical)
    {
        float tx = W - 76 * S_ + offX, ty = H - 470 * S_ + offY, th = 300 * S_, twd = 40 * S_;
        if (thrFinger_ < 0) {
            for (int i = 0; i < 8; i++) {
                if (fingerDownEdge(i)) {
                    float fx = input_->fingers[i].x * winW_, fy = input_->fingers[i].y * winH_;
                    if (insideRect(fx, fy, tx - 22 * S_, ty - 14 * S_, twd + 44 * S_, th + 28 * S_)) thrFinger_ = i;
                }
            }
        }
        if (thrFinger_ >= 0) {
            auto& f = input_->fingers[thrFinger_];
            if (!f.down) thrFinger_ = -1;
            else {
                float fy = f.y * winH_;
                float v = 1.0f - (fy - ty) / th;
                input_->touchThrottle = std::max(0.0, std::min(1.0, (double)v));
                input_->touchThrottleActive = true;
            }
        }
        float tv = input_->touchThrottleActive ? (float)input_->touchThrottle : (float)d.throttle;
        float ky = ty + th * (1.0f - tv);
        canvas_.fillRect((int)tx, (int)ty, (int)(tx + twd), (int)(ty + th), TC(20, 30, 42, 180));
        canvas_.fillRect((int)tx, (int)ky, (int)(tx + twd), (int)(ty + th), TC(30, 110, 180, 200));
        canvas_.rectOutline((int)tx, (int)ty, (int)(tx + twd), (int)(ty + th), TC(110, 170, 220, 255), 2);
        canvas_.fillRect((int)(tx - 6 * S_), (int)(ky - 5 * S_), (int)(tx + twd + 6 * S_), (int)(ky + 5 * S_), TC(230, 240, 248, 255));
        char buf[16];
        std::snprintf(buf, sizeof(buf), "THR %.0f%%", input_->touchThrottle * 100);
        canvas_.drawText((int)(tx + twd / 2), (int)(ty - 10 * S_), buf, 13 * S_, kTextWhite, true, 1);
    }
    // --- rudder slider (bottom right-center)
    {
        float rx = W - 430 * S_ + offX, ry = H - 84 * S_ + offY, rw = 250 * S_, rh = 34 * S_;
        canvas_.fillRect((int)(rx + rw / 2 - 2 * S_), (int)(ry), (int)(rx + rw / 2 + 2 * S_), (int)(ry + rh), TC(110, 170, 220, 180));
        canvas_.fillRect((int)rx, (int)(ry + rh / 2 - 3 * S_), (int)(rx + rw), (int)(ry + rh / 2 + 3 * S_), TC(20, 30, 42, 180));
        if (rudFinger_ < 0) {
            for (int i = 0; i < 8; i++) {
                if (fingerDownEdge(i)) {
                    float fx = input_->fingers[i].x * winW_, fy = input_->fingers[i].y * winH_;
                    if (insideRect(fx, fy, rx - 16 * S_, ry - 14 * S_, rw + 32 * S_, rh + 28 * S_)) rudFinger_ = i;
                }
            }
        }
        float rv = 0;
        if (rudFinger_ >= 0) {
            auto& f = input_->fingers[rudFinger_];
            if (!f.down) rudFinger_ = -1;
            else {
                float fx = f.x * winW_;
                rv = std::max(-1.0f, std::min(1.0f, ((fx - rx) / rw) * 2.0f - 1.0f));
                input_->touchYaw = rv;
            }
        }
        if (rudFinger_ < 0) input_->touchYaw = 0;
        float kx = rx + rw * (0.5f + rv * 0.5f);
        canvas_.drawCircle((int)kx, (int)(ry + rh / 2), (int)(15 * S_), TC(120, 190, 255, 230), true);
        canvas_.drawText((int)(rx + rw / 2), (int)(ry + rh + 18 * S_), "RUDDER", 12 * S_, kTextDim, true, 1);
    }
    // --- action buttons (right column above throttle)
    {
        float bx = W - 250 * S_ + offX, bw = 160 * S_, bh = 46 * S_, gap = 10 * S_;
        float by = H - 470 * S_ - 8 * (bh + gap) + offY;
        if (by < 60 * S_) by = 60 * S_;
        auto tbtn = [&](const char* label, UiAction a, bool heldIsBrake = false) {
            float ox = 0, oy = 0;
            auto ito = settings.touchBtnOffsets.find(label);
            if (ito != settings.touchBtnOffsets.end()) {
                ox = (float)ito->second.first * S_;
                oy = (float)ito->second.second * S_;
            }
            float bx2 = bx + ox, by2 = by + oy;
            if (layoutEdit_ && input_) {
                if (editFinger_ < 0) {
                    for (int i = 0; i < 8; i++) {
                        auto& f = input_->fingers[i];
                        float fx = f.x * winW_, fy = f.y * winH_;
                        if (f.down && fingerDownEdge(i) && insideRect(fx, fy, bx2, by2, bw, bh)) {
                            editFinger_ = i; editLabel_ = label;
                            editGrabDX_ = fx - bx2; editGrabDY_ = fy - by2;
                        }
                    }
                    if (editFinger_ < 0 && input_->mouseDown &&
                        insideRect(input_->mouseX, input_->mouseY, bx2, by2, bw, bh)) {
                        editFinger_ = 100; editLabel_ = label;
                        editGrabDX_ = input_->mouseX - bx2; editGrabDY_ = input_->mouseY - by2;
                    }
                }
                if (editLabel_ == label) {
                    if (editFinger_ >= 0 && editFinger_ < 8 && input_->fingers[editFinger_].down) {
                        auto& f = input_->fingers[editFinger_];
                        settings.touchBtnOffsets[label] = {(f.x * winW_ - editGrabDX_ - bx) / S_,
                                                           (f.y * winH_ - editGrabDY_ - by) / S_};
                    } else if (editFinger_ == 100 && input_->mouseDown) {
                        settings.touchBtnOffsets[label] = {(input_->mouseX - editGrabDX_ - bx) / S_,
                                                           (input_->mouseY - editGrabDY_ - by) / S_};
                    }
                }
            }
            bool pressedNow = button(bx2, by2, bw, bh, label);
            if (pressedNow && !layoutEdit_) input_->raiseEdge(a);
            if (heldIsBrake) {
                // level: any finger held inside the button rect
                for (int i = 0; i < 8; i++) {
                    auto& f = input_->fingers[i];
                    if (f.down && insideRect(f.x * winW_, f.y * winH_, bx2, by2, bw, bh)) input_->touchBrake = true;
                }
                if (input_->mouseDown && insideRect(input_->mouseX, input_->mouseY, bx2, by2, bw, bh)) input_->touchBrake = true;
            }
            by += bh + gap;
        };
        tbtn("GEAR", UiAction::Gear);
        tbtn("FLAP +", UiAction::FlapDown);
        tbtn("FLAP −", UiAction::FlapUp);
        tbtn("BRAKE", UiAction::Autobrake, true);
        tbtn("REV", UiAction::ReverserToggle);
        tbtn("AUTOPILOT", UiAction::APMaster);
        tbtn("MCDU", UiAction::McduToggle);
        tbtn("CAMERA", UiAction::CameraNext);
        tbtn("❚❚ MENU", UiAction::Pause);
        if (editFinger_ >= 0 && editFinger_ < 8 && !input_->fingers[editFinger_].down) editFinger_ = -1;
        if (editFinger_ == 100 && !input_->mouseDown) editFinger_ = -1;
    }
}

// Interactive MCDU overlay: live flight-management pages fed by the sim
// (INIT fuel/ZFW, PERF V-speeds, F-PLN route entry, NAV data). Keypad edits
// the scratchpad; EXEC validates/applies through A320Systems::fmsExec.
void UI::drawMcdu(const UiFrameData& d, UiActionsOut& out) {
    if (!d.sys || !d.tm) return;
    const A320Systems& sys = *d.sys;
    float W = (float)winW_, H = (float)winH_;
    canvas_.fillRect(0, 0, (int)W, (int)H, C(4, 6, 10, 150));
    float pw = std::min(680 * S_, W - 36 * S_);
    float ph = std::min(640 * S_, H - 24 * S_);
    float px = (W - pw) / 2, py = (H - ph) / 2;
    panel(px, py, pw, ph, C(10, 20, 14, 248), C(90, 200, 140));
    const char* titles[5] = {"IDENT", "INIT", "F-PLN", "PERF", "NAV"};
    int pg = std::max(0, std::min(4, (int)sys.fms.page));
    canvas_.drawText((int)(px + 20 * S_), (int)(py + 36 * S_), std::string("MCDU — ") + titles[pg],
                     22 * S_, C(120, 255, 170), true, 0);
    if (button(px + pw - 124 * S_, py + 12 * S_, 104 * S_, 38 * S_, "CLOSE")) out.closeMcdu = true;
    canvas_.drawLine((int)(px + 14 * S_), (int)(py + 50 * S_), (int)(px + pw - 14 * S_), (int)(py + 50 * S_),
                     C(70, 130, 95), 1);
    // current page data (from live sim state)
    auto rows = sys.mcduLines(*d.tm);
    float ly = py + 78 * S_;
    for (auto& r : rows) {
        if (ly > py + 216 * S_) break;
        canvas_.drawText((int)(px + 20 * S_), (int)ly, r.first, 17 * S_, kTextWhite, true, 0);
        if (!r.second.empty())
            canvas_.drawText((int)(px + pw - 20 * S_), (int)ly, r.second, 17 * S_, C(120, 255, 170), true, 2);
        ly += 28 * S_;
    }
    canvas_.drawText((int)(px + 20 * S_), (int)(py + 228 * S_),
                     "Enter: FUEL14500 · ZFW58500 · FLAP2 · FLEX45 · waypoint id · bare fuel number (INIT)",
                     12 * S_, C(140, 180, 150), false, 0);
    // scratchpad
    float sy = py + 262 * S_;
    canvas_.rectOutline((int)(px + 16 * S_), (int)(sy - 28 * S_), (int)(px + pw - 16 * S_), (int)(sy + 12 * S_),
                        C(90, 200, 140), 2);
    std::string scr = sys.fms.scratch.empty() ? std::string(" ") : sys.fms.scratch;
    canvas_.drawText((int)(px + 24 * S_), (int)(sy - 6 * S_), scr, 22 * S_,
                     sys.fms.scratchError ? C(255, 90, 80) : C(255, 230, 150), true, 0);
    // page keys
    float ky = sy + 26 * S_;
    const char* pgLabels[5] = {"IDENT", "INIT", "F-PLN", "PERF", "NAV"};
    float kw = (pw - 32 * S_ - 4 * 10 * S_) / 5.0f;
    for (int i = 0; i < 5; i++) {
        if (button(px + 16 * S_ + i * (kw + 10 * S_), ky, kw, 40 * S_, pgLabels[i]))
            out.mcduPage = i;
    }
    // alphanumeric keypad
    ky += 50 * S_;
    const char* rowsKeys[5] = {"12345678", "90ABCDEF", "GHIJKLMN", "OPQRSTUV", "WXYZ.-+/"};
    float kw2 = (pw - 32 * S_ - 7 * 8 * S_) / 8.0f;
    for (int r = 0; r < 5; r++) {
        for (int c = 0; c < 8; c++) {
            char ch = rowsKeys[r][c];
            if (button(px + 16 * S_ + c * (kw2 + 8 * S_), ky, kw2, 38 * S_, std::string(1, ch)))
                out.mcduInput.push_back(ch);
        }
        ky += 46 * S_;
    }
    // action row
    float aw = (pw - 32 * S_ - 2 * 10 * S_) / 3.0f;
    if (button(px + 16 * S_, ky, aw, 42 * S_, "EXEC")) out.mcduExec = true;
    if (button(px + 16 * S_ + aw + 10 * S_, ky, aw, 42 * S_, "DEL")) out.mcduDel = true;
    if (button(px + 16 * S_ + 2 * (aw + 10 * S_), ky, aw, 42 * S_, "CLR")) out.mcduClr = true;
}

void UI::drawPause(const UiFrameData& d, UiActionsOut& out) {
    float W = (float)winW_, H = (float)winH_;
    canvas_.fillRect(0, 0, (int)W, (int)H, C(5, 8, 12, 165));
    float pw = std::min(560 * S_, W - 50 * S_);
    float ph = 680 * S_;
    float px = (W - pw) / 2, py = std::max(14 * S_, (H - ph) / 2);
    panel(px, py, pw, ph, kPanelFill, kPanelBorder);
    canvas_.drawText((int)(px + pw / 2), (int)(py + 46 * S_), "PAUSED", 32 * S_, kTextWhite, true, 1);
    float bx = px + 60 * S_, bw = pw - 120 * S_, bh = 48 * S_, gap = 10 * S_;
    float by = py + 74 * S_;
    if (button(bx, by, bw, bh, "RESUME", true)) { out.resume = true; screen_ = UiScreen::Flight; }
    by += bh + gap;
    if (button(bx, by, bw, bh, "SAVE FLIGHT")) out.saveFlight = true;
    by += bh + gap;
    if (button(bx, by, bw, bh, d.hasSave ? "LOAD FLIGHT" : "LOAD FLIGHT (NO SAVE)", false, d.hasSave)) out.loadFlight = true;
    by += bh + gap;
    if (button(bx, by, bw, bh, "RESTART FLIGHT")) out.restartFlight = true;
    by += bh + gap;
    if (button(bx, by, bw, bh, "SETTINGS")) openSettings(UiScreen::Pause);
    by += bh + gap;
    if (button(bx, by, bw, bh, "MAIN MENU")) out.toMenu = true;
    by += bh + gap;
    if (button(bx, by, bw, bh, "QUIT TO DESKTOP", false, true, true)) out.quitApp = true;
    by += bh + 22 * S_;
    // live time
    canvas_.drawText((int)bx, (int)(by), "TIME OF DAY", 14 * S_, kAccent, true, 0);
    by += 12 * S_;
    if (pauseTod_ < 0 && d.wx) pauseTod_ = d.wx->timeOfDay;
    if (pauseTod_ < 0) pauseTod_ = 10.0;
    double nt = slider("pauseTod", bx, by, bw - 110 * S_, pauseTod_, 0.0, 24.0);
    if (std::abs(nt - pauseTod_) > 1e-6) { pauseTod_ = nt; out.newTimeOfDay = nt; }
    canvas_.drawText((int)(bx + bw - 90 * S_), (int)(by + 20 * S_), todString(pauseTod_), 17 * S_, kTextWhite, true, 0);
    by += 48 * S_;
    // live weather chips
    canvas_.drawText((int)bx, (int)(by), "WEATHER", 14 * S_, kAccent, true, 0);
    by += 14 * S_;
    {
        auto ids = weatherPresetIds();
        float wx2 = bx;
        float wmax = bx + bw;
        float wy = by;
        std::string cur = d.wx ? d.wx->name : "";
        for (auto& id : ids) {
            std::string label = weatherDisplayName(id);
            float bw2 = textW(label, 14 * S_, true) + 26 * S_;
            if (wx2 + bw2 > wmax) { wx2 = bx; wy += 40 * S_; }
            bool sel = (cur == weatherPreset(id).name);
            if (button(wx2, wy, bw2, 34 * S_, label, sel)) out.newWeatherId = id;
            wx2 += bw2 + 8 * S_;
        }
        by = wy + 34 * S_ + 16 * S_;
    }
    // failure simulation
    canvas_.drawText((int)bx, (int)(by), "FAILURE SIMULATION", 14 * S_, kAmber, true, 0);
    by += 14 * S_;
    {
        struct FB { const char* label; int kind; };
        static const FB fbs[6] = {{"ENG 1", 1}, {"ENG 2", 2}, {"HYD B", 3}, {"GEAR", 4}, {"APU", 5}, {"CLEAR", -2}};
        float fx2 = bx;
        for (auto& fb : fbs) {
            float bw2 = textW(fb.label, 15 * S_, true) + 30 * S_;
            bool danger = fb.kind > 0;
            if (button(fx2, by, bw2, 38 * S_, fb.label, false, true, danger)) {
                if (fb.kind == -2) out.clearFailures = true;
                else out.failKind = fb.kind;
            }
            fx2 += bw2 + 8 * S_;
        }
    }
}

UiActionsOut UI::frame(const UiFrameData& d, Renderer& renderer) {
    UiActionsOut out;
    Settings before = settings;
    canvas_.clear(C(0, 0, 0, 0));
    switch (screen_) {
        case UiScreen::Menu: drawMenu(d, out); break;
        case UiScreen::Setup: drawSetup(d, out); break;
        case UiScreen::Settings: drawSettings(d, out); break;
        case UiScreen::Controls: drawControls(d, out); break;
        case UiScreen::Flight:
            drawFlightHud(d, out);
            if (d.inFlight) drawTouchControls(d, out);
            break;
        case UiScreen::Pause: drawPause(d, out); break;
        case UiScreen::Mcdu:
            drawFlightHud(d, out);
            drawMcdu(d, out);
            break;
    }
    if (screen_ != UiScreen::Pause) pauseTod_ = -1;
    canvas_.uploadTex();
    renderer.beginUiPass();
    renderer.drawScreenQuad(canvas_.tex, 0, 0, (float)winW_, (float)winH_, 0, 1, 1, 0, 1, 1, 1, 1);
    renderer.endUiPass();
    for (int i = 0; i < 8; i++) prevFingerDown_[i] = input_ ? input_->fingers[i].down : false;
    if (settings.volume != before.volume || settings.sensitivity != before.sensitivity ||
        settings.deadzone != before.deadzone || settings.invertY != before.invertY ||
        settings.touchControls != before.touchControls || settings.gyroControl != before.gyroControl ||
        settings.touchOpacity != before.touchOpacity ||
        settings.touchBtnOffsets != before.touchBtnOffsets ||
        settings.graphicsPreset != before.graphicsPreset) {
        settingsDirty_ = true;
    }
    return out;
}

}  // namespace arifs
