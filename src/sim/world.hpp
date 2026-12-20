// ariFS world: analytic terrain heightfield, airports, and the runtime wind/gust model.
// Terrain is a pure function of (x,z) so the renderer mesh, physics ground collision and
// the flight model all agree exactly, and the world is effectively infinite.
#pragma once
#include "types.hpp"
#include <cstdint>

namespace arifs {

class World {
public:
    World();
    // Terrain surface height (meters, world Y) at (x,z), before runway flattening is NOT
    // included: this returns the actual ground height (terrain blended flat near airports).
    double terrainHeight(double x, double z) const;
    // Raw (unflattened) rolling terrain height.
    double rawHeight(double x, double z) const;

    const std::vector<AirportDef>& airports() const { return airports_; }
    struct WaypointDef { const char* id; Vec3 pos; };
    const std::vector<WaypointDef>& waypoints() const;
    const WaypointDef* findWaypoint(const std::string& id) const;
    const AirportDef* airportByIcao(const std::string& icao) const;
    const AirportDef& defaultAirport() const { return airports_[0]; }

    // Nearest runway frame data for a position (used by APP mode, PAPI, touchdown detection).
    struct RunwayFrame {
        const AirportDef* airport = nullptr;
        double along = 0;       // m from threshold1
        double cross = 0;       // m right of centerline (facing runway 09 direction)
        double distToCenterline = 0;
        bool overRunway = false; // |cross| < width/2+40 and -100<along<L+100
    };
    RunwayFrame runwayFrame(const Vec3& p) const;

    static constexpr double kSeaLevel = 0.0;

private:
    std::vector<AirportDef> airports_;
    double rectDistance(const AirportDef& ap, double x, double z) const;
};

// Runtime wind with Ornstein-Uhlenbeck gusts (deterministic given a seed).
class WeatherSim {
public:
    explicit WeatherSim(uint32_t seed = 12345) : rng_(seed) {}
    void reset(uint32_t seed) { rng_ = seed; gust_ = {0, 0, 0}; }
    // Advance gust state and return instantaneous wind at (altitude, turbulence).
    Vec3 update(double dt, const WeatherState& w);
    Vec3 gust() const { return gust_; }
    uint32_t rngState() const { return rng_; }
    void restoreState(uint32_t rng, const Vec3& gust) { rng_ = rng; gust_ = gust; }

private:
    uint32_t nextRand();
    double randRange(double lo, double hi);
    uint32_t rng_;
    Vec3 gust_{0, 0, 0};
};

}  // namespace arifs
