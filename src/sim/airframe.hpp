// ariFS flight model: pure 6-DOF aerodynamics + thrust + landing gear ground model.
// Deliberately independent of aircraft systems (FBW/AP) and rendering: given surface
// commands, per-engine thrust and wind, it integrates the rigid-body equations of motion.
#pragma once
#include "types.hpp"
#include "world.hpp"

namespace arifs {

struct FlightState {
    Vec3 pos{0, 0, 0};      // world position of CG (m)
    Vec3 vel{0, 0, 0};      // world velocity (m/s)
    Quat quat{};            // body -> world
    Vec3 omega{0, 0, 0};    // body angular rates (rad/s): x roll, y pitch, z yaw
};

class FlightModel {
public:
    explicit FlightModel(AircraftSpec spec = a320Spec()) : spec_(std::move(spec)) {}

    FlightState state;
    Telemetry tm;
    double massKg = 65000;
    double fuelKg = 10000;

    // Visual/mechanical outputs consumed by the renderer & systems.
    double gearCompress[3] = {0, 0, 0};   // nose, mainL, mainR (0..1 strut compression)
    double wheelAngle[3] = {0, 0, 0};
    bool gearContact[3] = {false, false, false};
    double lastTouchdownSinkMs = 0;
    double lastTouchdownTime = -1e9;
    double strutLoadRatioMax = 0;         // peak spring force / static-design force
    double dbgGearFn[3] = {0,0,0}; double dbgGearFf[3] = {0,0,0}; double dbgGearFl[3] = {0,0,0}; double dbgDragN=0, dbgThrustN=0; Vec3 dbgAccel{0,0,0}; double dbgAeroFx=0, dbgGearFx=0, dbgFuN=0;

    void reset(const FlightState& s, double fuel);
    void setFuel(double fuelKg);
    double inertiaScale() const { return massKg / spec_.refMassForInertia; }

    // Advance physics. thrustN: per-engine thrust (N, +forward). wind: world wind vector.
    // Sub-stepped internally to <= 1/240 s for stability.
    void step(double dt, const SurfaceCmd& surf, const std::array<double, 2>& thrustN,
              const Vec3& windWorld, double rho, const World& world, double simTime);

    const AircraftSpec& spec() const { return spec_; }
    // Current true airspeed / groundspeed helpers from last telemetry.
    double verticalSpeedMs() const { return state.vel.y; }

private:
    AircraftSpec spec_;
    double stepLoadRatio_ = 0;
    bool wasContact_ = false;
    double time_ = 0;
    void substep(double h, const SurfaceCmd& surf, const std::array<double, 2>& thrustN,
                 const Vec3& windWorld, double rho, const World& world);
};

}  // namespace arifs
