#include "aircraft.hpp"
#include <cmath>

namespace arifs {
namespace {
Vec3 gatePosition(const AirportDef& ap) {
    Vec3 a = ap.alongDir();
    Vec3 r = ap.crossDir();
    return ap.center - a * 1850.0 + r * 210.0;
}
double groundAt(const World& w, const Vec3& p) {
    return std::max(w.terrainHeight(p.x, p.z), 0.0);
}
FlightState stateAt(const Vec3& pos, double headingDeg, const Vec3& vel) {
    FlightState s;
    s.pos = pos;
    s.vel = vel;
    s.quat = Quat::fromHeadingPitchRoll(headingDeg, 0, 0);
    s.omega = {0, 0, 0};
    return s;
}
}  // namespace

void Aircraft::spawnColdDark(const AirportDef& ap, double fuelKg) {
    spawnAirport = &ap;
    Vec3 gp = gatePosition(ap);
    double gy = groundAt(world_, gp);
    FlightState s = stateAt(gp + Vec3{0, 3.3, 0}, ap.runwayHeadingDeg, {0, 0, 0});
    model_.reset(s, fuelKg);
    sys_.resetColdDark(fuelKg);
    simTime = 0;
    prevOnGround_ = false; prevTailstrike_ = false; prevTouchdownTime_ = -1e9;
    // Settle onto gear with a few physics steps.
    ControlInput in; in.parkingBrake = true;
    for (int i = 0; i < 240; i++) step(1.0 / 240.0, in);
}

void Aircraft::spawnTakeoff(const AirportDef& ap, int flapConfig, double fuelKg) {
    spawnAirport = &ap;
    Vec3 thr = ap.threshold1();
    Vec3 a = ap.alongDir();
    Vec3 p = thr + a * 60.0;
    double gy = groundAt(world_, p);
    FlightState s = stateAt(p + Vec3{0, 3.3, 0}, ap.runwayHeadingDeg, {0, 0, 0});
    model_.reset(s, fuelKg);
    sys_.resetReadyForTakeoff(fuelKg, flapConfig);
    weather = weatherPreset("Clear");
    wind_.reset(12345);
    simTime = 0;
    prevOnGround_ = false; prevTailstrike_ = false; prevTouchdownTime_ = -1e9;
    ControlInput in; in.parkingBrake = true; in.flapLever = flapConfig;
    for (int i = 0; i < 240; i++) step(1.0 / 240.0, in);
}

void Aircraft::spawnAirborne(const AirportDef& ap, double altM, double speedMs, double headingDeg,
                             double fuelKg, double distBeforeThrM) {
    spawnAirport = &ap;
    Vec3 p;
    if (distBeforeThrM > 0) {
        p = ap.finalApproachPos(distBeforeThrM, altM);
    } else {
        p = ap.center + Vec3{0, altM, 0};
    }
    double h = headingDeg * kDeg2Rad;
    Vec3 fwd{std::sin(h), 0, -std::cos(h)};
    FlightState s = stateAt(p, headingDeg, fwd * speedMs);
    model_.reset(s, fuelKg);
    sys_.resetReadyForTakeoff(fuelKg, 0);
    sys_.throttleLever = 0.35;
    simTime = 0;
    prevOnGround_ = false; prevTailstrike_ = false; prevTouchdownTime_ = -1e9;
}

void Aircraft::evaluateDamage() {
    const Telemetry& tm = model_.tm;
    // New touchdown?
    if (model_.lastTouchdownTime > prevTouchdownTime_ + 1e-6 && model_.lastTouchdownTime >= 0) {
        prevTouchdownTime_ = model_.lastTouchdownTime;
        double sink = model_.lastTouchdownSinkMs;
        if (sink > 2.1) {
            double dmg = clampd((sink - 2.1) * 0.10, 0, 1);
            sys_.gearDamage = std::max(sys_.gearDamage, dmg * 0.7);
            sys_.airframeDamage = std::max(sys_.airframeDamage, dmg * 0.5);
        }
        if (sink > 3.4) sys_.gearDamage = std::max(sys_.gearDamage, 0.75);
        if (sink > 4.6) sys_.gearDamage = 1.0;  // collapse
        if (sink > 6.0) sys_.airframeDamage = 1.0;
    }
    if (tm.tailstrike && !prevTailstrike_) {
        sys_.airframeDamage = std::max(sys_.airframeDamage, 0.35);
    }
    prevTailstrike_ = tm.tailstrike;
    if (tm.maxGearLoadRatio > 2.1) sys_.gearDamage = std::max(sys_.gearDamage, 0.55);
    if (tm.maxGearLoadRatio > 2.9) sys_.gearDamage = 1.0;
    prevOnGround_ = tm.onGround;
}

void Aircraft::step(double dt, const ControlInput& in) {
    simTime += dt;
    windNow = wind_.update(dt, weather);
    double rho = densityAtAlt(model_.state.pos.y);
    // Systems own the fuel quantity between steps (burn + FMS entry); the
    // flight model follows so mass always reflects the systems/tank state.
    sys_.update(dt, in, model_.tm, model_.state, weather, world_);
    model_.setFuel(sys_.fuelKg);
    model_.step(dt, sys_.surfaces, sys_.thrustN, windNow, rho, world_, simTime);
    evaluateDamage();
}

}  // namespace arifs
