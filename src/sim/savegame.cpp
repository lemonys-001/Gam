#include "savegame.hpp"
#include <cstdio>
#include <map>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <ctime>

namespace arifs {
namespace {

std::map<std::string, std::string> readKv(const std::string& path) {
    std::map<std::string, std::string> kv;
    std::ifstream in(path);
    if (!in) return kv;
    std::string line;
    while (std::getline(in, line)) {
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        kv[line.substr(0, eq)] = line.substr(eq + 1);
    }
    return kv;
}
bool writeKv(const std::string& path, const std::map<std::string, std::string>& kv) {
    std::ofstream out(path, std::ios::trunc);
    if (!out) return false;
    for (auto& [k, v] : kv) out << k << "=" << v << "\n";
    return (bool)out;
}
std::string getS(const std::map<std::string, std::string>& kv, const char* k, const std::string& d = "") {
    auto it = kv.find(k);
    return it == kv.end() ? d : it->second;
}
double getD(const std::map<std::string, std::string>& kv, const char* k, double d = 0) {
    auto it = kv.find(k);
    if (it == kv.end()) return d;
    char* end = nullptr;
    double v = std::strtod(it->second.c_str(), &end);
    return end == it->second.c_str() ? d : v;
}
int getI(const std::map<std::string, std::string>& kv, const char* k, int d = 0) {
    return (int)std::lround(getD(kv, k, d));
}
bool getB(const std::map<std::string, std::string>& kv, const char* k, bool d = false) {
    return getI(kv, k, d ? 1 : 0) != 0;
}
std::string num(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6f", v);
    return buf;
}

}  // namespace

std::string defaultDataDir() {
    const char* env = std::getenv("ARIFS_DATA_DIR");
    if (env && env[0]) return env;
    return ".arifs";
}

bool saveSettingsFile(const std::string& path, const Settings& s) {
    std::map<std::string, std::string> kv;
    kv["graphicsPreset"] = std::to_string(s.graphicsPreset);
    kv["renderScale"] = num(s.renderScale);
    kv["shadows"] = s.shadows ? "1" : "0";
    kv["volume"] = num(s.volume);
    kv["sensitivity"] = num(s.sensitivity);
    kv["invertY"] = s.invertY ? "1" : "0";
    kv["deadzone"] = num(s.deadzone);
    kv["touchControls"] = s.touchControls ? "1" : "0";
    kv["gyroControl"] = s.gyroControl ? "1" : "0";
    kv["touchOpacity"] = num(s.touchOpacity);
    {
        std::string enc;
        for (auto& [name, off] : s.touchBtnOffsets) {
            if (!enc.empty()) enc += ",";
            enc += name + ":" + num(off.first) + ":" + num(off.second);
        }
        kv["touchBtns"] = enc;
    }
    kv["touchOffsetX"] = num(s.touchOffsetX);
    kv["touchOffsetY"] = num(s.touchOffsetY);
    kv["lastAirportIcao"] = s.lastAirportIcao;
    kv["lastWeatherId"] = s.lastWeatherId;
    kv["timeOfDay"] = num(s.timeOfDay);
    kv["lastAircraft"] = std::to_string(s.lastAircraft);
    return writeKv(path, kv);
}

bool loadSettingsFile(const std::string& path, Settings& s) {
    auto kv = readKv(path);
    if (kv.empty()) return false;
    s.graphicsPreset = getI(kv, "graphicsPreset", s.graphicsPreset);
    s.renderScale = getD(kv, "renderScale", s.renderScale);
    s.shadows = getB(kv, "shadows", s.shadows);
    s.volume = getD(kv, "volume", s.volume);
    s.sensitivity = getD(kv, "sensitivity", s.sensitivity);
    s.invertY = getB(kv, "invertY", s.invertY);
    s.deadzone = getD(kv, "deadzone", s.deadzone);
    s.touchControls = getB(kv, "touchControls", s.touchControls);
    s.gyroControl = getB(kv, "gyroControl", s.gyroControl);
    s.touchOpacity = getD(kv, "touchOpacity", s.touchOpacity);
    {
        s.touchBtnOffsets.clear();
        std::string enc = getS(kv, "touchBtns", "");
        size_t i = 0;
        while (i < enc.size()) {
            size_t j = enc.find(',', i);
            std::string tok = enc.substr(i, (j == std::string::npos ? enc.size() : j) - i);
            size_t c1 = tok.find(':');
            size_t c2 = (c1 == std::string::npos) ? std::string::npos : tok.find(':', c1 + 1);
            if (c1 != std::string::npos && c2 != std::string::npos) {
                try {
                    s.touchBtnOffsets[tok.substr(0, c1)] = {std::stod(tok.substr(c1 + 1, c2 - c1 - 1)),
                                                            std::stod(tok.substr(c2 + 1))};
                } catch (...) {}
            }
            if (j == std::string::npos) break;
            i = j + 1;
        }
    }
    s.touchOffsetX = getD(kv, "touchOffsetX", s.touchOffsetX);
    s.touchOffsetY = getD(kv, "touchOffsetY", s.touchOffsetY);
    s.lastAirportIcao = getS(kv, "lastAirportIcao", s.lastAirportIcao);
    s.lastWeatherId = getS(kv, "lastWeatherId", s.lastWeatherId);
    s.timeOfDay = getD(kv, "timeOfDay", s.timeOfDay);
    s.lastAircraft = getI(kv, "lastAircraft", s.lastAircraft);
    return true;
}

bool saveFlightFile(const std::string& path, const Aircraft& ac, const std::string& label) {
    const FlightModel& m = ac.model();
    const A320Systems& s = ac.systems();
    std::map<std::string, std::string> kv;
    kv["format"] = "arifs-flight-1";
    kv["label"] = label;
    std::time_t now = std::time(nullptr);
    char tbuf[32];
    std::strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M", std::localtime(&now));
    kv["savedAt"] = tbuf;
    kv["simTime"] = num(ac.simTime);
    kv["pos"] = num(m.state.pos.x) + "," + num(m.state.pos.y) + "," + num(m.state.pos.z);
    kv["vel"] = num(m.state.vel.x) + "," + num(m.state.vel.y) + "," + num(m.state.vel.z);
    kv["quat"] = num(m.state.quat.w) + "," + num(m.state.quat.x) + "," + num(m.state.quat.y) + "," + num(m.state.quat.z);
    kv["omega"] = num(m.state.omega.x) + "," + num(m.state.omega.y) + "," + num(m.state.omega.z);
    kv["fuel"] = num(m.fuelKg);
    kv["bat1"] = s.bat1 ? "1" : "0"; kv["bat2"] = s.bat2 ? "1" : "0";
    kv["extPwr"] = s.extPower ? "1" : "0";
    kv["apu"] = s.apuRunning ? "1" : "0";
    for (int i = 0; i < 2; i++) {
        std::string p = std::string("eng") + char('1' + i) + "_";
        kv[p + "mode"] = std::to_string((int)s.engines[i].mode);
        kv[p + "n1"] = num(s.engines[i].n1);
        kv[p + "egt"] = num(s.engines[i].egt);
        kv[p + "failed"] = s.failed[i] ? "1" : "0";
    }
    kv["flapLever"] = std::to_string(s.flapLever);
    kv["flapDeg"] = num(s.flapAngleDeg);
    kv["slatDeg"] = num(s.slatAngleDeg);
    kv["gearPos"] = num(s.gearPos);
    kv["gearDown"] = s.gearLeverDown ? "1" : "0";
    kv["parkingBrake"] = s.parkingBrake ? "1" : "0";
    kv["speedbrake"] = num(s.speedbrakeActual);
    kv["throttle"] = num(s.throttleLever);
    kv["apMaster"] = s.ap.master ? "1" : "0";
    kv["apHdg"] = num(s.ap.hdgSelDeg);
    kv["apAltFt"] = num(s.ap.altSelFt);
    kv["apVsFpm"] = num(s.ap.vsSelFpm);
    kv["apSpdKt"] = num(s.ap.spdSelKt);
    kv["apApp"] = s.ap.appMode ? "1" : "0";
    kv["athActive"] = s.athActive ? "1" : "0";
    kv["athThrottle"] = num(s.athThrottle);
    kv["gearDamage"] = num(s.gearDamage);
    kv["airframeDamage"] = num(s.airframeDamage);
    kv["hydBlueFailed"] = s.hydBlueFailed ? "1" : "0";
    kv["gearStuck"] = s.gearStuck ? "1" : "0";
    kv["icao"] = ac.spawnAirport ? ac.spawnAirport->icao : "KARI";
    const WeatherState& w = ac.weather;
    kv["wxName"] = w.name;
    kv["wxWind"] = num(w.windMps.x) + "," + num(w.windMps.y) + "," + num(w.windMps.z);
    kv["wxGust"] = num(w.gustAmp);
    kv["wxTurb"] = num(w.turbulence);
    kv["wxVis"] = num(w.visibilityM);
    kv["wxRain"] = num(w.rain);
    kv["wxTemp"] = num(w.tempC);
    kv["wxCloud"] = num(w.cloudCover);
    kv["wxTtod"] = num(w.timeOfDay);
    kv["wxStorm"] = w.storm ? "1" : "0";
    kv["windRng"] = std::to_string(ac.wind().rngState());
    Vec3 g = ac.wind().gust();
    kv["windGustVec"] = num(g.x) + "," + num(g.y) + "," + num(g.z);
    return writeKv(path, kv);
}

namespace {
bool parseVec3(const std::string& s, Vec3& out) {
    double a, b, c;
    if (std::sscanf(s.c_str(), "%lf,%lf,%lf", &a, &b, &c) != 3) return false;
    out = {a, b, c};
    return true;
}
bool parseVec4(const std::string& s, double& w, double& x, double& y, double& z) {
    return std::sscanf(s.c_str(), "%lf,%lf,%lf,%lf", &w, &x, &y, &z) == 4;
}
}  // namespace

bool loadFlightFile(const std::string& path, Aircraft& ac) {
    auto kv = readKv(path);
    if (kv.empty() || getS(kv, "format") != "arifs-flight-1") return false;
    FlightState st;
    if (!parseVec3(getS(kv, "pos"), st.pos)) return false;
    parseVec3(getS(kv, "vel"), st.vel);
    double qw = 1, qx = 0, qy = 0, qz = 0;
    if (parseVec4(getS(kv, "quat"), qw, qx, qy, qz)) st.quat = Quat(qw, qx, qy, qz).normalized();
    parseVec3(getS(kv, "omega"), st.omega);
    double fuel = getD(kv, "fuel", 10000);
    ac.model().reset(st, fuel);
    A320Systems& s = ac.systems();
    s.resetColdDark(fuel);
    s.bat1 = getB(kv, "bat1"); s.bat2 = getB(kv, "bat2");
    s.extPower = getB(kv, "extPwr");
    s.apuRunning = getB(kv, "apu");
    for (int i = 0; i < 2; i++) {
        std::string p = std::string("eng") + char('1' + i) + "_";
        s.engines[i].mode = (EngineState::Mode)getI(kv, (p + "mode").c_str(), 0);
        s.engines[i].n1 = getD(kv, (p + "n1").c_str(), 0);
        s.engines[i].egt = getD(kv, (p + "egt").c_str(), 15);
        s.failed[i] = getB(kv, (p + "failed").c_str());
    }
    s.flapLever = getI(kv, "flapLever", 0);
    s.flapAngleDeg = getD(kv, "flapDeg", 0);
    s.slatAngleDeg = getD(kv, "slatDeg", 0);
    s.gearPos = getD(kv, "gearPos", 1);
    s.gearLeverDown = getB(kv, "gearDown", true);
    s.parkingBrake = getB(kv, "parkingBrake");
    s.speedbrakeActual = getD(kv, "speedbrake", 0);
    s.throttleLever = getD(kv, "throttle", 0);
    s.ap.master = getB(kv, "apMaster");
    s.ap.hdgSelDeg = getD(kv, "apHdg", 90);
    s.ap.altSelFt = getD(kv, "apAltFt", 5000);
    s.ap.vsSelFpm = getD(kv, "apVsFpm", 0);
    s.ap.spdSelKt = getD(kv, "apSpdKt", 250);
    s.ap.appMode = getB(kv, "apApp");
    s.athActive = getB(kv, "athActive");
    s.athThrottle = getD(kv, "athThrottle", 0);
    s.gearDamage = getD(kv, "gearDamage", 0);
    s.airframeDamage = getD(kv, "airframeDamage", 0);
    s.hydBlueFailed = getB(kv, "hydBlueFailed");
    s.gearStuck = getB(kv, "gearStuck");
    WeatherState& w = ac.weather;
    w.name = getS(kv, "wxName", "Clear");
    parseVec3(getS(kv, "wxWind"), w.windMps);
    w.gustAmp = getD(kv, "wxGust", 0);
    w.turbulence = getD(kv, "wxTurb", 0);
    w.visibilityM = getD(kv, "wxVis", 60000);
    w.rain = getD(kv, "wxRain", 0);
    w.tempC = getD(kv, "wxTemp", 15);
    w.cloudCover = getD(kv, "wxCloud", 0.15);
    w.timeOfDay = getD(kv, "wxTtod", 10);
    w.storm = getB(kv, "wxStorm");
    Vec3 gust{0, 0, 0};
    parseVec3(getS(kv, "windGustVec"), gust);
    ac.wind().restoreState((uint32_t)std::strtoul(getS(kv, "windRng", "1").c_str(), nullptr, 10), gust);
    ac.simTime = getD(kv, "simTime", 0);
    return true;
}

bool flightFileLabel(const std::string& path, std::string& labelOut, std::string& whenOut) {
    auto kv = readKv(path);
    if (kv.empty()) return false;
    labelOut = getS(kv, "label", "Flight");
    whenOut = getS(kv, "savedAt", "");
    return getS(kv, "format") == "arifs-flight-1";
}

}  // namespace arifs
