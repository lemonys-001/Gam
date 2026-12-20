#include "airframe.hpp"
#include <cmath>

namespace arifs {

void FlightModel::reset(const FlightState& s, double fuel) {
    state = s;
    fuelKg = fuel;
    massKg = spec_.emptyMass + fuelKg + 6000;  // + payload allowance
    wasContact_ = false;
    time_ = 0;
    tm = Telemetry{};
    tm.pitchDeg = s.quat.pitchDeg();
    tm.rollDeg = s.quat.rollDeg();
    tm.headingDeg = s.quat.headingDeg();
    for (int i = 0; i < 3; i++) { gearCompress[i] = 0; wheelAngle[i] = 0; gearContact[i] = false; }
    strutLoadRatioMax = 0;
}

void FlightModel::setFuel(double fuel) {
    fuelKg = std::max(0.0, fuel);
    massKg = spec_.emptyMass + fuelKg + 6000;
}

namespace {

struct GearPoint {
    Vec3 attach;
    double wheelRadius;
    double springK;    // N/m
    double damperC;    // N s/m
    double designLoad; // static design force for load ratio
};

}  // namespace

void FlightModel::step(double dt, const SurfaceCmd& surf, const std::array<double, 2>& thrustN,
                       const Vec3& windWorld, double rho, const World& world, double simTime) {
    time_ = simTime;
    double remaining = dt;
    while (remaining > 1e-9) {
        double h = std::min(remaining, 1.0 / 240.0);
        substep(h, surf, thrustN, windWorld, rho, world);
        remaining -= h;
    }
    (void)time_;
}

void FlightModel::substep(double h, const SurfaceCmd& surf, const std::array<double, 2>& thrustN,
                          const Vec3& windWorld, double rho, const World& world) {
    const Quat& q = state.quat;
    Vec3 inertia = spec_.inertiaBase * inertiaScale();
    double m = massKg;

    // --- Aerodynamics (body frame) ---
    Vec3 vBody = q.rotateInv(state.vel - windWorld);
    double V = vBody.length();
    double qdyn = 0.5 * rho * V * V;
    double S = spec_.wingArea, B = spec_.span, cbar = spec_.meanChord;
    double alpha = 0, beta = 0;
    if (V > 0.5) {
        // alpha > 0 when the velocity vector points below the fuselage axis (body +z is down):
        // e.g. nose pitched up with horizontal velocity, or descending flight at level attitude.
        alpha = std::atan2(vBody.z, vBody.x);
        beta = std::atan2(vBody.y, vBody.x);
    }
    int fc = std::max(0, std::min(4, surf.flapConfig));
    double groundYcg = std::max(world.terrainHeight(state.pos.x, state.pos.z), 0.0);
    double agl = state.pos.y - groundYcg;
    double ge = agl < 30.0 ? std::exp(-std::max(agl, 0.0) / 9.0) : 0.0;

    double clMax = 1.45 + spec_.flapCL[fc];
    double alphaStall = spec_.stallAlphaDeg[fc] * kDeg2Rad;
    double cl = spec_.clAlpha * (alpha + spec_.alpha0Deg * kDeg2Rad) + spec_.flapCL[fc];
    if (alpha > alphaStall) {
        double over = alpha - alphaStall;
        cl = clMax - 3.2 * over;
        cl = std::max(cl, clMax * 0.35);
    }
    if (alpha < -0.22) cl = std::max(cl, -0.9);
    cl *= (1.0 + 0.20 * ge);
    double cdi = (cl * cl) / (kPi * spec_.aspect * spec_.oswald) * (1.0 - 0.22 * ge);
    double gearFactor = surf.gearDown ? 1.0 : surf.gearTransit;  // partial drag while transit
    double cd = spec_.cd0Clean + spec_.flapCD[fc] + spec_.gearCD * gearFactor + cdi +
                0.05 * surf.spoilers + 0.10 * surf.groundSpoiler * (surf.groundSpoiler > 0 ? 1 : 0) +
                0.35 * beta * beta;
    if (alpha > alphaStall) cd += 0.10 * std::min(1.0, (alpha - alphaStall) * 4.0);
    double cy = -0.32 * beta - 0.05 * surf.rudder;

    Vec3 aeroForceBody{-cd * qdyn * S, cy * qdyn * S, -cl * qdyn * S};
    dbgDragN = cd * qdyn * S; dbgThrustN = thrustN[0]+thrustN[1];
    Vec3 momentBody{0, 0, 0};
    {
        double phat = V > 1 ? state.omega.x * B / (2 * V) : 0;
        double qhat = V > 1 ? state.omega.y * cbar / (2 * V) : 0;
        double rhat = V > 1 ? state.omega.z * B / (2 * V) : 0;
        double cm = spec_.cm0 + spec_.cmAlpha * alpha + spec_.cmElevator * surf.elevator +
                    spec_.flapCm[fc] + spec_.cmQ * qhat;
        cm *= (1.0 - 0.20 * ge);
        double clCoeff = spec_.clBeta * beta + spec_.clAileron * surf.aileron + spec_.clP * phat +
                         0.02 * rhat;
        double cnCoeff = spec_.cnBeta * beta + spec_.cnRudder * surf.rudder + spec_.cnR * rhat -
                         0.015 * surf.aileron;
        momentBody.x = qdyn * S * B * clCoeff;
        momentBody.y = qdyn * S * cbar * cm;
        momentBody.z = qdyn * S * B * cnCoeff;
        // Spoiler roll effect: dumping panels on one wing rolls away from it (speedbrake dump is symmetric here).
    }

    // Thrust forces + moments (engines below/aft of CG -> pitch & yaw coupling).
    Vec3 thrustBody{0, 0, 0};
    const Vec3 engPos[2] = {spec_.enginePosL, spec_.enginePosR};
    for (int i = 0; i < 2; i++) {
        Vec3 F{thrustN[i], 0, 0};
        thrustBody += F;
        momentBody += engPos[i].cross(F);
    }

    // --- Landing gear ground reaction (3 spring/damper points) ---
    Vec3 forceWorldExtra{0, 0, 0};
    GearPoint gears[3] = {
        {spec_.noseGearAttach, spec_.noseWheelRadius, 1.5e6, 52000, 90000},
        {spec_.mainGearL, spec_.mainWheelRadius, 2.7e6, 95000, 320000},
        {spec_.mainGearR, spec_.mainWheelRadius, 2.7e6, 95000, 320000},
    };
    const double muRollBase = 0.020;
    double muRoll = muRollBase + 0.30 * surf.brake + (surf.parkingBrake ? 0.45 : 0.0);
    double muLat = 0.80;
    bool anyContact = false;
    double noseFwdSpeed = 0;
    Vec3 fwdWorld = q.forward();
    Vec3 rightWorld = q.right();
    Vec3 fwdH = Vec3{fwdWorld.x, 0, fwdWorld.z};
    Vec3 rightH = Vec3{rightWorld.x, 0, rightWorld.z};
    if (fwdH.lengthSq() > 1e-6) fwdH = fwdH.normalized();
    if (rightH.lengthSq() > 1e-6) rightH = rightH.normalized();

    for (int gi = 0; gi < 3; gi++) {
        const GearPoint& g = gears[gi];
        Vec3 rBody = g.attach;
        Vec3 rWorld = q.rotate(rBody);
        Vec3 wheelBottomBody = rBody + Vec3{0, 0, g.wheelRadius};
        Vec3 pWorld = state.pos + q.rotate(wheelBottomBody);
        double gy = std::max(world.terrainHeight(pWorld.x, pWorld.z), 0.0);
        double pen = gy - pWorld.y;
        gearContact[gi] = false;
        gearCompress[gi] = 0;
        if (pen <= 0) continue;
        if (surf.gearTransit < 0.98) {
            // Gear not down: no strut force (fuselage contact handled below).
            continue;
        }
        // Point velocity (world).
        Vec3 omegaWorld = q.rotate(state.omega);
        Vec3 pv = state.vel + omegaWorld.cross(rWorld);
        double fn = g.springK * pen - g.damperC * pv.y;
        if (fn < 0) fn = 0;
        gearContact[gi] = true;
        gearCompress[gi] = clampd(pen / 0.42, 0, 1);
        double loadRatio = fn / g.designLoad;
        strutLoadRatioMax = std::max(strutLoadRatioMax, loadRatio);
        anyContact = true;
        Vec3 F{0, fn, 0};
        // Tire friction: decompose horizontal point velocity into fwd/lateral.
        double vf = pv.dot(fwdH);
        double vl = pv.dot(rightH);
        if (gi == 0) noseFwdSpeed = vf;
        // Viscous creep resistance that vanishes at speed (holds aircraft at rest
        // without acting as speed-proportional drag while rolling fast).
        double kc = surf.parkingBrake ? 140000.0 : 26000.0;
        double viscF = vf * kc * std::exp(-std::abs(vf) / 1.1);
        double ff = -muRoll * fn * std::tanh(vf / 0.9) - viscF;
        double viscL = vl * 34000.0 * std::exp(-std::abs(vl) / 1.0);
        double fl = -muLat * fn * std::tanh(vl / 1.4) - viscL;
        // Clamp total horizontal friction magnitude to mu*Fn (approx) for stability.
        Vec3 Fh = fwdH * ff + rightH * fl;
        double fhLen = Fh.length();
        double fhMax = fn * 0.95;
        if (fhLen > fhMax && fhLen > 1e-6) Fh = Fh * (fhMax / fhLen);
        F += Fh;
        dbgGearFn[gi]=fn; dbgGearFf[gi]=ff; dbgGearFl[gi]=fl;
        forceWorldExtra += F;
        momentBody += rBody.cross(q.rotateInv(F));
        wheelAngle[gi] += vf / g.wheelRadius * h;
    }

    // Fuselage / tail contact -> damage & crash.
    bool fuselageContact = false;
    {
        const Vec3 pts[2] = {spec_.bellyPoint, spec_.tailPoint};
        for (int pi = 0; pi < 2; pi++) {
            Vec3 pWorld = state.pos + q.rotate(pts[pi]);
            double gy = std::max(world.terrainHeight(pWorld.x, pWorld.z), 0.0);
            double pen = gy - pWorld.y;
            if (pen > 0.02) {
                fuselageContact = true;
                if (pi == 1) tm.tailstrike = true;
                // Strong resistive force (crash stop).
                Vec3 F{0, 2.2e6 * pen - 80000 * state.vel.y, 0};
                if (F.y < 0) F.y = 0;
                forceWorldExtra += F;
                momentBody += pts[pi].cross(q.rotateInv(F));
                Vec3 dragF = state.vel * -700.0;
                dragF.y = 0;
                forceWorldExtra += dragF;
            }
        }
    }

    // Touchdown event.
    if (anyContact && !wasContact_) {
        lastTouchdownSinkMs = -state.vel.y;
        lastTouchdownTime = time_;
        tm.touchdownSinkMs = lastTouchdownSinkMs;
    }
    wasContact_ = anyContact;

    // --- Integrate rigid body dynamics ---
    Vec3 forceBody = aeroForceBody + thrustBody;
    Vec3 forceWorld = q.rotate(forceBody) + forceWorldExtra;
    double nz = 0;
    {
        Vec3 nonGravBody = forceBody + q.rotateInv(forceWorldExtra);
        nz = -nonGravBody.z / (m * kG);
    }
    Vec3 accel = forceWorld / m + Vec3{0, -kG, 0};
    dbgAccel = accel; dbgAeroFx = aeroForceBody.x + thrustBody.x; dbgGearFx = forceWorldExtra.x;
    state.vel += accel * h;
    state.pos += state.vel * h;

    // Angular equations (diagonal inertia + gyroscopic term).
    Vec3 om = state.omega;
    Vec3 alphaDot;
    alphaDot.x = (momentBody.x - (inertia.z - inertia.y) * om.y * om.z) / inertia.x;
    alphaDot.y = (momentBody.y - (inertia.x - inertia.z) * om.z * om.x) / inertia.y;
    alphaDot.z = (momentBody.z - (inertia.y - inertia.x) * om.x * om.y) / inertia.z;
    state.omega += alphaDot * h;
    state.omega.x = clampd(state.omega.x, -3.0, 3.0);
    state.omega.y = clampd(state.omega.y, -2.0, 2.0);
    state.omega.z = clampd(state.omega.z, -2.0, 2.0);

    // Nose-wheel steering (kinematic yaw-rate blend while nose gear loaded).
    if (gearContact[0] && surf.gearTransit > 0.98) {
        double steerMax = lerp(65.0, 7.0, clampd(std::abs(noseFwdSpeed) / 45.0, 0, 1)) * kDeg2Rad;
        double steer = surf.noseSteer * steerMax;
        double targetYawRate = std::tan(steer) * noseFwdSpeed / 14.7;
        double k = std::min(1.0, 7.0 * h);
        state.omega.z += (targetYawRate - state.omega.z) * k;
    }
    state.quat = state.quat.integrated(state.omega, h);

    // --- Telemetry ---
    tm.iasMs = V;  // calibrated approx (error small below Mach 0.6)
    tm.tasMs = V;
    tm.mach = V / speedOfSound(state.pos.y);
    tm.alphaDeg = alpha * kRad2Deg;
    tm.betaDeg = beta * kRad2Deg;
    tm.pitchDeg = q.pitchDeg();
    tm.rollDeg = q.rollDeg();
    tm.headingDeg = q.headingDeg();
    tm.vspeedMs = state.vel.y;
    tm.groundSpeedMs = std::sqrt(state.vel.x * state.vel.x + state.vel.z * state.vel.z);
    tm.gLoad = nz;
    tm.aglM = agl;
    tm.radioAltM = agl;
    tm.rho = rho;
    tm.onGround = anyContact;
    tm.pitchRateDegS = state.omega.y * kRad2Deg;
    tm.rollRateDegS = state.omega.x * kRad2Deg;
    tm.yawRateDegS = state.omega.z * kRad2Deg;
    tm.maxGearLoadRatio = stepLoadRatio_;
    if (fuselageContact && state.vel.length() > 4.0) tm.crashed = true;
    if (fuselageContact && tm.touchdownSinkMs > 5.5) tm.crashed = true;
}

}  // namespace arifs
