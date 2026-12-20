#include "world.hpp"
#include <cmath>

namespace arifs {
namespace {

// Deterministic 2D value noise (hash based, smooth interpolation).
uint32_t hash2(int32_t x, int32_t z) {
    uint32_t h = (uint32_t)(x * 374761393 + z * 668265263);
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}
double noise2(double x, double z) {
    int32_t xi = (int32_t)std::floor(x), zi = (int32_t)std::floor(z);
    double xf = x - xi, zf = z - zi;
    double u = xf * xf * (3 - 2 * xf), v = zf * zf * (3 - 2 * zf);
    auto lat = [&](int32_t ix, int32_t iz) { return (hash2(ix, iz) & 0xffffff) / 16777216.0; };
    double a = lat(xi, zi), b = lat(xi + 1, zi), c = lat(xi, zi + 1), d = lat(xi + 1, zi + 1);
    return lerp(lerp(a, b, u), lerp(c, d, u), v) * 2.0 - 1.0;  // [-1,1]
}
double fbm(double x, double z, int octaves) {
    double sum = 0, amp = 1, norm = 0, freq = 1;
    for (int i = 0; i < octaves; i++) {
        sum += amp * noise2(x * freq, z * freq);
        norm += amp;
        amp *= 0.52;
        freq *= 2.03;
    }
    return sum / norm;  // ~[-1,1]
}

}  // namespace

World::World() {
    AirportDef kari;
    kari.icao = "KARI";
    kari.name = "Ari International";
    kari.center = {0, 18, 0};
    kari.elevationM = 18;
    kari.runwayHeadingDeg = 90;   // runway 09/27, along +X
    kari.runwayLengthM = 3200;
    kari.runwayWidthM = 45;
    kari.runwayNumber = 9;
    airports_.push_back(kari);

    AirportDef blu;
    blu.icao = "KBLU";
    blu.name = "Bluefield Strip";
    blu.center = {-9000, 64, -11000};
    blu.elevationM = 64;
    blu.runwayHeadingDeg = 45;    // runway 04/22
    blu.runwayLengthM = 950;
    blu.runwayWidthM = 24;
    blu.runwayNumber = 4;
    blu.grassStrip = true;
    airports_.push_back(blu);
}

double World::rawHeight(double x, double z) const {
    // Rolling inland terrain, mountains to the north (-Z), sea to the south (+Z).
    double base = fbm(x * 0.00011 + 13.7, z * 0.00011 + 4.2, 5);        // large features
    double detail = fbm(x * 0.0016 + 3.1, z * 0.0016 + 8.8, 4);          // local detail
    double h = 34.0 + base * 120.0 + detail * 7.0;
    // Mountain rim far north.
    double northness = smoothstep(-6000.0, -22000.0, z);
    h += northness * (260.0 + 320.0 * std::abs(fbm(x * 0.00007 + 40.0, z * 0.00007, 4)));
    // Coast descending to the sea in the south.
    double southness = smoothstep(5000.0, 15000.0, z);
    h = lerp(h, -6.0 + detail * 1.5, southness);
    // Gentle valley near KARI so the default airport sits in pleasant terrain.
    double dHome = std::sqrt(x * x + z * z);
    double calm = smoothstep(1500.0, 4200.0, dHome);
    h = lerp(16.0 + detail * 1.2, h, calm);
    return std::max(h, -8.0);
}

double World::rectDistance(const AirportDef& ap, double x, double z) const {
    double along, cross;
    ap.toRunwayFrame({x, 0, z}, along, cross);
    double halfL = ap.runwayLengthM * 0.5 + 260;  // apron/taxiway surroundings also flattened
    double halfW = ap.runwayWidthM * 0.5 + 240;
    double a = along - ap.runwayLengthM * 0.5;
    double dx = std::max(0.0, std::abs(a) - halfL);
    double dz = std::max(0.0, std::abs(cross) - halfW);
    return std::sqrt(dx * dx + dz * dz);
}

double World::terrainHeight(double x, double z) const {
    double h = rawHeight(x, z);
    for (const auto& ap : airports_) {
        double d = rectDistance(ap, x, z);
        if (d < 1100.0) {
            double t = smoothstep(180.0, 1100.0, d);
            double flat = ap.elevationM;
            h = lerp(flat, h, t);
            if (d < 180.0) {
                // Exact flat pad around the runway rectangle.
                h = flat;
                break;
            }
        }
    }
    return h;
}

const AirportDef* World::airportByIcao(const std::string& icao) const {
    for (const auto& ap : airports_)
        if (ap.icao == icao) return &ap;
    return &airports_[0];
}

World::RunwayFrame World::runwayFrame(const Vec3& p) const {
    RunwayFrame best;
    double bestDist = 1e18;
    for (const auto& ap : airports_) {
        double along, cross;
        ap.toRunwayFrame(p, along, cross);
        double d = std::abs(cross) + std::max(0.0, -along) + std::max(0.0, along - ap.runwayLengthM);
        if (d < bestDist) {
            bestDist = d;
            best.airport = &ap;
            best.along = along;
            best.cross = cross;
            best.distToCenterline = std::abs(cross);
            best.overRunway = std::abs(cross) < ap.runwayWidthM * 0.5 + 60 &&
                              along > -150 && along < ap.runwayLengthM + 150;
        }
    }
    return best;
}

// ---- WeatherSim ----

uint32_t WeatherSim::nextRand() {
    rng_ = rng_ * 1664525u + 1013904223u;
    return rng_;
}
double WeatherSim::randRange(double lo, double hi) {
    double u = (nextRand() >> 8) / 16777216.0;
    return lo + (hi - lo) * u;
}

Vec3 WeatherSim::update(double dt, const WeatherState& w) {
    // Ornstein-Uhlenbeck gust process per axis, plus altitude shear (wind stronger aloft).
    double theta = 0.25;  // correlation time ~4 s
    double sigma = w.gustAmp * (0.35 + 0.65 * w.turbulence);
    Vec3 drive{randRange(-1, 1), randRange(-0.5, 0.5), randRange(-1, 1)};
    Vec3 target = drive * sigma;
    double k = 1.0 - std::exp(-dt * theta);
    gust_ += (target - gust_) * k * std::min(1.0, dt * 3.0 + k);
    // Vertical gusts are weaker.
    gust_.y *= 0.6;
    return w.windMps + gust_;
}


const std::vector<World::WaypointDef>& World::waypoints() const {
    static const std::vector<WaypointDef> wps = {
        {"KARI", {0, 18, 0}},
        {"KBLU", {-9000, 64, -11000}},
        {"TIDOR", {18000, 3048, -12000}},
        {"NAVEX", {-20000, 3200, 6000}},
        {"SANDI", {6000, 2743, 16000}},
        {"PORLO", {-12000, 3353, -22000}},
        {"ESTAB", {24000, 3658, 8000}},
    };
    return wps;
}

const World::WaypointDef* World::findWaypoint(const std::string& id) const {
    for (const auto& w : waypoints())
        if (id == w.id) return &w;
    return nullptr;
}

}  // namespace arifs
