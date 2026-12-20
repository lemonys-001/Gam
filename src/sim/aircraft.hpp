// ariFS Aircraft facade: wires the A320 systems layer to the flight model and weather.
// Used identically by the interactive app and the headless test harness.
#pragma once
#include "systems.hpp"

namespace arifs {

class Aircraft {
public:
    explicit Aircraft(const World& world) : world_(world), model_(a320Spec()), sys_(a320Spec()) {}

    FlightModel& model() { return model_; }
    const FlightModel& model() const { return model_; }
    A320Systems& systems() { return sys_; }
    const A320Systems& systems() const { return sys_; }
    WeatherSim& wind() { return wind_; }
    const WeatherSim& wind() const { return wind_; }

    double simTime = 0;
    Vec3 windNow{0, 0, 0};
    WeatherState weather;
    const AirportDef* spawnAirport = nullptr;

    // Spawn presets ---------------------------------------------------------
    void spawnColdDark(const AirportDef& ap, double fuelKg = 12000);
    void spawnTakeoff(const AirportDef& ap, int flapConfig = 1, double fuelKg = 14000);
    void spawnAirborne(const AirportDef& ap, double altM, double speedMs, double headingDeg,
                       double fuelKg = 12000, double distBeforeThrM = 0);

    // One simulation step (systems -> aerodynamics+ground).
    void step(double dt, const ControlInput& in);

    // Damage bookkeeping consumes flight-model touchdown events.
    void evaluateDamage();

private:
    const World& world_;
    FlightModel model_;
    A320Systems sys_;
    WeatherSim wind_{987654321u};
    bool prevOnGround_ = false;
    bool prevTailstrike_ = false;
    double prevTouchdownTime_ = -1e9;
};

}  // namespace arifs
