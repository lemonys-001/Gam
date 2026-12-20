#include "systems.hpp"
#include <cmath>

namespace arifs {
namespace {
double approach(double v, double target, double maxDelta) {
    if (v < target) return std::min(target, v + maxDelta);
    return std::max(target, v - maxDelta);
}
}  // namespace

void A320Systems::resetColdDark(double fuel) {
    bat1 = bat2 = false;
    extPower = false;
    apuRunning = false; apuFault = false; apuN = 0;
    engines[0] = EngineState{}; engines[1] = EngineState{};
    hydGreen = hydYellow = hydBlue = 0;
    fuelKg = fuel;
    flapLever = 0; flapAngleDeg = 0; slatAngleDeg = 0;
    speedbrakeActual = 0;
    gearLeverDown = true; gearPos = 1;
    parkingBrake = true; brakePedal = 0; autobrakeArmed = false;
    throttleLever = 0; athThrottle = 0; athActive = false;
    ap = ApState{};
    failed[0] = failed[1] = false; hydBlueFailed = false; gearStuck = false;
    gearDamage = 0; airframeDamage = 0;
    fireWarning = false; masterWarning = false; stallWarning = false; gpwsPullUp = false;
    groundSpoilerLatch = 0;
    elecPowered = false; controlAuthority = 0.25;
}

void A320Systems::resetReadyForTakeoff(double fuel, int flapConfig) {
    resetColdDark(fuel);
    bat1 = bat2 = true;
    extPower = true;
    apuRunning = true; apuN = 100;
    for (int i = 0; i < 2; i++) {
        engines[i].mode = EngineState::Mode::Running;
        engines[i].n1 = spec_.idleN1;
        engines[i].egt = 470;
    }
    hydGreen = hydBlue = 1; hydYellow = 0.8;
    flapLever = std::max(0, std::min(4, flapConfig));
    flapAngleDeg = spec_.flapSurfaceDeg[flapLever];
    slatAngleDeg = spec_.slatDeg[flapLever];
    elecPowered = true; controlAuthority = 1;
}

void A320Systems::setBattery(int which, bool on) {
    if (which == 1) bat1 = on; else bat2 = on;
}

void A320Systems::startAPU() {
    if (apuFault) return;
    if (!(bat1 || bat2 || extPower)) return;  // needs at least battery power to start
    apuRunning = true;
}

void A320Systems::startEngine(int i) {
    EngineState& e = engines[i];
    if (e.mode == EngineState::Mode::Running || e.mode == EngineState::Mode::Starting) return;
    if (failed[i]) return;
    bool powered = bat1 || bat2 || extPower || apuN > 40 || engines[0].running() || engines[1].running();
    if (!powered) return;
    bool airSource = extPower || apuRunning || engines[1 - i].running();
    if (!airSource) return;  // need bleed air to start
    e.mode = EngineState::Mode::Starting;
    e.startT = 0;
}

void A320Systems::stopEngine(int i) {
    EngineState& e = engines[i];
    if (e.mode == EngineState::Mode::Running || e.mode == EngineState::Mode::Starting)
        e.mode = EngineState::Mode::Off;
}

void A320Systems::injectFailure(FailKind k) {
    switch (k) {
        case FailKind::Eng1Fail: failed[0] = true; if (engines[0].mode != EngineState::Mode::Off) engines[0].mode = EngineState::Mode::Failed; break;
        case FailKind::Eng2Fail: failed[1] = true; if (engines[1].mode != EngineState::Mode::Off) engines[1].mode = EngineState::Mode::Failed; break;
        case FailKind::HydBlueFail: hydBlueFailed = true; break;
        case FailKind::GearStuck: gearStuck = true; break;
        case FailKind::ApuFail: apuFault = true; apuRunning = false; break;
        case FailKind::None: break;
    }
}

void A320Systems::clearFailures() {
    failed[0] = failed[1] = false; hydBlueFailed = false; gearStuck = false;
    for (int i = 0; i < 2; i++)
        if (!engines[i].running()) engines[i].mode = EngineState::Mode::Off;
}

void A320Systems::setAppMode(bool on) {
    ap.appMode = on;
    ap.appArmed = on;
    ap.locCaptured = false;
    ap.gsCaptured = false;
    if (on) { ap.master = true; ap.hdgMode = false; }
}

int A320Systems::flapConfigActual() const {
    // Aero config follows actual surface angle (nearest detent below).
    int cfg = 0;
    for (int i = 0; i < 5; i++)
        if (flapAngleDeg >= spec_.flapSurfaceDeg[i] - 1.5) cfg = i;
    return cfg;
}

void A320Systems::updateEngines(double dt, const Telemetry& tm, double rho) {
    double densF = std::pow(std::max(rho, 0.05) / 1.225, 0.85);
    for (int i = 0; i < 2; i++) {
        EngineState& e = engines[i];
        double fuelOk = fuelKg > 1.0 ? 1.0 : 0.0;
        switch (e.mode) {
            case EngineState::Mode::Off:
                e.n1 = approach(e.n1, 0, dt * 8.0);
                e.egt = approach(e.egt, 15, dt * 60);
                e.thrustN = 0; e.fuelFlow = 0;
                break;
            case EngineState::Mode::Failed:
                e.n1 = approach(e.n1, 0, dt * 22.0);
                e.egt = approach(e.egt, 120, dt * 80);
                e.thrustN = 0; e.fuelFlow = 0;
                break;
            case EngineState::Mode::Starting: {
                e.startT += dt;
                double target = e.startT < 2.2 ? 9.0 : spec_.idleN1;
                if (fuelOk < 0.5) target = 0;
                double tau = e.startT < 2.2 ? 1.2 : 4.2;
                e.n1 += (target - e.n1) * (1.0 - std::exp(-dt / tau));
                double egtTarget = e.startT < 2.2 ? 120 : 465;
                e.egt += (egtTarget - e.egt) * (1.0 - std::exp(-dt / 1.8));
                if (e.startT > 4.0 && e.n1 > spec_.idleN1 - 3)
                    e.mode = EngineState::Mode::Running;
                e.thrustN = 0; e.fuelFlow = 0.15;
                break;
            }
            case EngineState::Mode::Running: {
                double lever = (athActive ? athThrottle : throttleLever);
                double target = (spec_.idleN1 + lever * (102.0 - spec_.idleN1)) * fuelOk;
                double tau = target > e.n1 ? 2.6 : 4.0;
                e.n1 += (target - e.n1) * (1.0 - std::exp(-dt / tau));
                double egtTarget = 380 + std::pow(std::max(e.n1 - 20, 0.0), 1.55) * 1.35;
                e.egt += (std::min(egtTarget, 1050.0) - e.egt) * (1.0 - std::exp(-dt / 3.0));
                break;
            }
        }
        if (e.mode == EngineState::Mode::Running) {
            double frac;
            if (e.n1 >= spec_.idleN1)
                frac = 0.032 + 0.968 * std::pow(clampd((e.n1 - spec_.idleN1) / (102.0 - spec_.idleN1), 0, 1), 1.22);
            else
                frac = 0.032 * std::max(e.n1, 0.0) / spec_.idleN1;
            double lapse = std::max(0.45, 1.0 - 0.20 * tm.mach);
            e.thrustN = spec_.maxThrustPerEngine * frac * densF * lapse;
            e.fuelFlow = 0.028 * (e.thrustN / 1000.0) + 0.02;
            fuelKg = std::max(0.0, fuelKg - e.fuelFlow * dt);
        }
        thrustN[i] = e.thrustN;
    }
}

void A320Systems::updateActuators(double dt, const ControlInput& in, const Telemetry& tm) {
    throttleLever = clampd(in.throttle, 0, 1);
    brakePedal = clampd(in.brake, 0, 1);
    parkingBrake = in.parkingBrake;
    autobrakeArmed = in.autobrake;
    flapLever = std::max(0, std::min(4, in.flapLever));
    speedbrakeActual = approach(speedbrakeActual, clampd(in.speedbrake, 0, 1), dt * 0.7);

    double flapTarget = spec_.flapSurfaceDeg[flapLever];
    flapAngleDeg = approach(flapAngleDeg, flapTarget, dt * 3.2);
    double slatTarget = spec_.slatDeg[flapLever];
    slatAngleDeg = approach(slatAngleDeg, slatTarget, dt * 4.0);

    gearLeverDown = in.gearDownCmd;
    if (!gearStuck && gearDamage < 0.99) {
        double target = gearLeverDown ? 1.0 : 0.0;
        double rate = (target > gearPos ? 1.0 / 8.0 : 1.0 / 7.0);
        gearPos = approach(gearPos, target, dt * rate);
    }
    if (gearDamage >= 0.99) gearPos = std::max(gearPos, 0.85);

    // Ground spoilers: deploy after touchdown with throttles near idle, retract on take-off power.
    bool wantGs = tm.onGround && throttleLever < 0.25 && !athActive;
    if (wantGs) groundSpoilerLatch = 1;
    if (!tm.onGround) groundSpoilerLatch = 0;
    if (throttleLever > 0.4) groundSpoilerLatch = 0;
    double gsTarget = (tm.onGround && groundSpoilerLatch > 0.5) ? 1.0 : 0.0;
    surfaces.groundSpoiler = approach(surfaces.groundSpoiler, gsTarget, dt * 2.2);
}

void A320Systems::update(double dt, const ControlInput& in, const Telemetry& tm, const FlightState& st,
                         const WeatherState& wx, const World& world) {
    (void)wx;
    // --- Power state ---
    apuN = approach(apuN, apuRunning && !apuFault ? 100 : 0, dt * 14);
    bool engGen = engines[0].running() || engines[1].running();
    elecPowered = bat1 || bat2 || extPower || apuN > 60 || (engines[0].n1 > 55 && engines[0].running()) ||
                  (engines[1].n1 > 55 && engines[1].running());
    (void)engGen;

    // --- Hydraulics (first-order pressure build/decay) ---
    bool elecPump = elecPowered;
    double greenTarget = (engines[0].running() || apuN > 40 || elecPump) ? 1.0 : 0.0;
    double blueTarget = !hydBlueFailed && (engines[1].running() || elecPump ||
                        (!engines[0].running() && !engines[1].running() && !tm.onGround && tm.aglM > 50)) ? 1.0 : 0.0;
    double yellowTarget = (engines[1].running() || elecPump) ? 0.9 : 0.0;
    hydGreen = approach(hydGreen, greenTarget, dt * 0.5);
    hydBlue = approach(hydBlue, blueTarget, dt * 0.5);
    hydYellow = approach(hydYellow, yellowTarget, dt * 0.5);
    double hydBest = std::max(hydGreen, hydBlue);
    controlAuthority = elecPowered ? clampd(0.28 + 0.72 * hydBest, 0, 1) : clampd(0.18 + 0.5 * hydBest, 0, 1);
    if (!elecPowered && hydBest < 0.1) controlAuthority = approach(controlAuthority, 0.18, dt);

    updateEngines(dt, tm, tm.rho);
    updateActuators(dt, in, tm);

    // --- Hard landing / crash damage evaluation (uses flight-model touchdown data) ---
    // (Flight model stores lastTouchdownSinkMs; time check done in Aircraft via telemetry transition.)

    // --- Fly-by-wire control laws + SAS dampers ---
    double pitchCmd = clampd(in.pitch, -1, 1);
    double rollCmd = clampd(in.roll, -1, 1);
    double yawCmd = clampd(in.yaw, -1, 1);
    double pitchRate = st.omega.y;
    double rollRate = st.omega.x;
    double yawRate = st.omega.z;

    // SAS dampers (always active with electrics).
    double sasAuthority = elecPowered ? 1.0 : 0.35;
    pitchCmd += clampd(-pitchRate * 1.15, -0.55, 0.55) * sasAuthority;
    rollCmd += clampd(-rollRate * 0.55, -0.5, 0.5) * sasAuthority;
    yawCmd += clampd(-yawRate * 2.6, -0.85, 0.85) * sasAuthority;
    yawCmd += clampd(tm.betaDeg * 0.015, -0.4, 0.4) * sasAuthority;

    // --- Autopilot ---
    ap.bankCmdDeg = 0;
    ap.vsCmdFpm = 0;
    bool apActive = ap.master && elecPowered && hydBest > 0.5;
    if (apActive) {
        double altFt = st.pos.y / kFtToM;
        // Lateral channel.
        if (ap.appMode) {
            auto frame = world.runwayFrame(st.pos);
            const AirportDef* apt = frame.airport;
            if (apt) {
                double crsErr = -frame.cross;  // + = need bank right (cross>0 means right of CL -> bank left)
                // Facing runway 09 direction; cross-track error sign: if cross>0 (south/right), bank left (negative).
                double desiredBank = clampd(-frame.cross * 0.55, -22, 22);
                if (std::abs(frame.cross) < 120 && frame.along > -2000 && frame.along < apt->runwayLengthM) {
                    ap.locCaptured = true;
                    desiredBank = clampd(-frame.cross * 0.85, -18, 18);
                }
                ap.bankCmdDeg = desiredBank;
                (void)crsErr;
                // Vertical: glidepath 3 degrees from threshold1, glide slope capture.
                double thrElevFt = apt->elevationM / kFtToM;
                double distFt = std::max(0.0, -frame.along) / kFtToM;
                double gsAltFt = thrElevFt + std::tan(3.0 * kDeg2Rad) * distFt + 50;
                double gsErrFt = gsAltFt - altFt;
                if (frame.along < 300 && frame.along > -8000 && std::abs(gsErrFt) < 600) ap.gsCaptured = true;
                double descentLimit = lerp(1900.0, 1000.0, smoothstep(700.0, 150.0, tm.radioAltM));
                // Feedforward: sink rate of the 3-degree path itself + proportional closure.
                double pathVsFpm = -std::tan(3.0 * kDeg2Rad) * std::max(tm.groundSpeedMs, 35.0) / kFtToM * 60.0;
                double climbLimit = ap.gsCaptured ? 1200.0 : 2000.0;
                ap.vsCmdFpm = clampd(pathVsFpm + gsErrFt * 2.2, -descentLimit, climbLimit);
                // Flare: blend toward a gentle touchdown sink rate as radio altitude vanishes.
                double ra = tm.radioAltM;
                if (ra < 60) {
                    double w = smoothstep(60.0, 10.0, ra);
                    ap.vsCmdFpm = lerp(ap.vsCmdFpm, -130.0, w);
                }
                if (frame.along > 150 && ra < 60) ap.vsCmdFpm = std::min(ap.vsCmdFpm, -80.0);
            }
        } else {
            double hdgErr = wrapDeg180(ap.hdgSelDeg - tm.headingDeg);
            double bankMax = 18;
            ap.bankCmdDeg = clampd(hdgErr * 0.55, -bankMax, bankMax);
            if (std::abs(hdgErr) < 2) ap.bankCmdDeg = 0;
        }
        double bankErr = ap.bankCmdDeg - tm.rollDeg;
        apRollOut = clampd(bankErr * 0.020 - rollRate * 0.55, -1, 1);
        rollCmd = apRollOut;
        // Turn coordination feed: rudder into turn.
        yawCmd += clampd(ap.bankCmdDeg * 0.006, -0.2, 0.2);

        // Pitch channel.
        double vsFpm = tm.vspeedMs / kFtToM * 60.0;
        if (ap.appMode) {
            // vsCmd set above
        } else if (ap.vsMode) {
            ap.vsCmdFpm = ap.vsSelFpm;
        } else if (ap.altHold) {
            double altErrFt = ap.altSelFt - altFt;
            ap.vsCmdFpm = clampd(altErrFt * 0.9, -2000, 2000);
            if (std::abs(altErrFt) < 40) ap.vsCmdFpm *= 0.4;
        }
        // Attitude-command pitch law: theta_cmd = alpha_trim + gamma_cmd.
        // alpha_trim tracks the current operating alpha (slow filter); gamma_cmd
        // comes from the vertical-speed command. Inner loop damps pitch rate.
        apAlphaFilt += (tm.alphaDeg * kDeg2Rad - apAlphaFilt) * (1.0 - std::exp(-dt / 5.0));
        {
            int fcNow = flapConfigActual();
            double aLimRad = (spec_.stallAlphaDeg[fcNow] - 4.0) * kDeg2Rad;
            apAlphaFilt = std::min(apAlphaFilt, aLimRad);
        }
        double vsCmdMs = ap.vsCmdFpm * kFtToM / 60.0;
        double gammaCmd = std::asin(clampd(vsCmdMs / std::max(tm.tasMs, 30.0), -0.20, 0.20));
        double gammaAct = std::asin(clampd(tm.vspeedMs / std::max(tm.tasMs, 30.0), -0.4, 0.4));
        double thetaCmdRaw = apAlphaFilt + gammaCmd + (gammaCmd - gammaAct) * 0.7;
        double slew = (tm.radioAltM < 60) ? 0.11 : 0.05;
        double thetaCmd = prevThetaCmd + clampd(thetaCmdRaw - prevThetaCmd, -slew * dt, slew * dt);
        prevThetaCmd = thetaCmd;
        double thetaErr = thetaCmd - tm.pitchDeg * kDeg2Rad;
        apPitchInt = clampd(apPitchInt + thetaErr * dt * 0.30, -0.45, 0.45);
        bool flareZone = ap.appMode && tm.radioAltM < 60;
        double attGain = flareZone ? 3.4 : 1.8;
        double rateDamp = flareZone ? 0.85 : 1.25;
        apPitchOut = clampd(thetaErr * attGain - pitchRate * rateDamp + apPitchInt, -1, 1);
        pitchCmd = apPitchOut;
    } else {
        apPitchOut = 0; apRollOut = 0; apPitchInt = 0;
        if (ap.appMode) { /* keep armed */ }
    }

    // --- Autothrottle ---
    if (athActive && elecPowered) {
        double spdKt = tm.iasMs * kMsToKt;
        double err = ap.spdSelKt - spdKt;
        if (ap.appMode && tm.radioAltM < 25 && tm.onGround == false) {
            athThrottle = 0;  // flare retard
        } else if (ap.appMode && tm.radioAltM < 8) {
            athThrottle = 0;
        } else {
            athIntegrator = clampd(athIntegrator + err * dt * 0.010, -0.35, 1.0);
            athThrottle = clampd(0.32 + err * 0.012 + athIntegrator, 0, 1);
            if (err > 25) athThrottle = std::max(athThrottle, 0.75);
        }
    } else {
        athIntegrator = 0;
    }

    // Autoland drag management: if fast on approach, ATH alone cannot slow the
    // aircraft (idle thrust floor), so deploy speedbrakes like a real autoland.
    if (athActive && ap.appMode && !tm.onGround && tm.radioAltM > 120) {
        double spdKtNow = tm.iasMs * kMsToKt;
        double spdErrKt = spdKtNow - ap.spdSelKt;
        if (spdErrKt > 7) {
            double tgt = clampd((spdErrKt - 7) * 0.05, 0.0, 0.65);
            speedbrakeActual = approach(speedbrakeActual, std::max(speedbrakeActual, tgt), dt * 0.8);
        }
    }

    // --- Alpha protection (FBW): limit angle of attack near stall ---
    int fc = flapConfigActual();
    double alphaLim = (spec_.stallAlphaDeg[fc] - 3.0) * kDeg2Rad;
    double alphaRad = tm.alphaDeg * kDeg2Rad;
    stallWarning = tm.tasMs > 30 && alphaRad > alphaLim - 1.0 * kDeg2Rad;
    if (alphaRad > alphaLim && tm.aglM > 3) {
        double push = -0.15 - (alphaRad - alphaLim) * 2.2;
        pitchCmd = std::min(pitchCmd, push);
    }

    // --- Compose surface commands ---
    surfaces.elevator = clampd(pitchCmd, -1, 1) * controlAuthority;
    surfaces.aileron = clampd(rollCmd, -1, 1) * controlAuthority;
    surfaces.rudder = clampd(yawCmd, -1, 1) * controlAuthority;
    surfaces.spoilers = speedbrakeActual;
    surfaces.flapConfig = fc;
    surfaces.flapDeg = flapAngleDeg;
    surfaces.slatDeg = slatAngleDeg;
    surfaces.gearDown = gearPos > 0.95;
    surfaces.gearTransit = gearPos;
    surfaces.parkingBrake = parkingBrake;
    double brake = brakePedal;
    if (autobrakeArmed && tm.onGround && surfaces.groundSpoiler > 0.5) brake = std::max(brake, 0.38);
    if (parkingBrake) brake = 1.0;
    surfaces.brake = clampd(brake, 0, 1) * (gearDamage > 0.5 ? 0.3 : 1.0);
    surfaces.noseSteer = clampd(in.yaw, -1, 1);

    updateWarnings(tm, st);
}

void A320Systems::updateWarnings(const Telemetry& tm, const FlightState& st) {
    ecam.clear();
    hints.clear();
    masterWarning = false;
    fireWarning = false;

    bool parked = tm.onGround && tm.tasMs < 1;
    // Contextual startup hints (cold & dark checklist).
    if (parked && !engines[0].running() && !engines[1].running()) {
        if (!bat1 && !bat2) hints.push_back("BAT 1 + BAT 2 .... ON");
        else if (!extPower && !apuRunning) hints.push_back("EXT PWR connected  or  APU START");
        else if (engines[0].mode != EngineState::Mode::Running) hints.push_back("ENGINE 1 START .... ON");
        else if (engines[1].mode != EngineState::Mode::Running) hints.push_back("ENGINE 2 START .... ON");
        else hints.push_back("Engines running - release parking brake, taxi");
    }
    if (parked && (engines[0].running() || engines[1].running()) && hints.empty())
        hints.push_back("Taxi: rudder steers nose wheel below 20 kt");

    if (!elecPowered && !parked) { ecam.push_back("ELEC FAULT"); masterWarning = true; }
    for (int i = 0; i < 2; i++) {
        if (failed[i]) {
            ecam.push_back(std::string("ENG ") + char('1' + i) + " FAILED");
            masterWarning = true;
            if (engines[i].n1 > 5) fireWarning = true;
        } else if (engines[i].mode == EngineState::Mode::Starting) {
            ecam.push_back(std::string("ENG ") + char('1' + i) + " START");
        }
    }
    if (hydBlueFailed) { ecam.push_back("HYD BLUE LO PRESS"); }
    else if (hydBlue < 0.25 && elecPowered && (engines[1].running() || engines[0].running()))
        ecam.push_back("HYD BLUE LO PRESS");
    if (hydGreen < 0.25 && elecPowered && engines[0].running()) ecam.push_back("HYD GREEN LO PRESS");
    if (stallWarning) { ecam.push_back("STALL"); masterWarning = true; }
    if (gearStuck) ecam.push_back("GEAR STUCK");
    if (!gearLeverDown && gearPos > 0.05 && gearPos < 0.95) ecam.push_back("GEAR TRANSIT");
    if (gearPos > 0.05 && gearPos < 0.95 && gearPos >= 0.05) ecam.push_back("GEAR IN TRANSIT");
    if (fuelKg < 1200 && (engines[0].running() || engines[1].running())) ecam.push_back("FUEL LOW");
    if (fuelKg <= 1.0 && (engines[0].n1 > 1 || engines[1].n1 > 1)) ecam.push_back("FUEL EXHAUSTED");

    // GPWS-style: high sink close to ground, gear up, not on final at low speed.
    gpwsPullUp = false;
    if (!tm.onGround && tm.radioAltM < 450 && tm.vspeedMs < -9.0 && tm.tasMs > 55 && gearPos < 0.9) {
        gpwsTimer += 1.0;
        if (gpwsTimer > 20) { gpwsPullUp = true; ecam.push_back("PULL UP"); masterWarning = true; }
    } else gpwsTimer = 0;

    if (tm.crashed) { ecam.push_back("AIRCRAFT CRASHED"); masterWarning = true; }
    if (airframeDamage > 0.05) ecam.push_back("AIRFRAME DAMAGE");
    if (gearDamage > 0.05 && gearDamage < 0.99) ecam.push_back("GEAR DAMAGE");
    if (parked && !elecPowered) ecam.push_back("COLD & DARK");
    (void)st;
}

}  // namespace arifs
