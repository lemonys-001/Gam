// ariFS headless simulation test harness.
// Runs scripted flight scenarios against the real flight model + A320 systems and
// checks physical outcomes (rotation, liftoff, AP hold, touchdown quality, damage...).
// Exit code 0 = all pass. Used locally and in CI (ctest / container smoke test).
#include "../src/sim/aircraft.hpp"
#include "../src/sim/savegame.hpp"
#include <cmath>
#include <cstdio>
#include <string>

using namespace arifs;

static int g_fail = 0;
static void check(const char* scen, bool ok, const std::string& detail) {
    std::printf("[%s] %-28s %s\n", ok ? "PASS" : "FAIL", scen, detail.c_str());
    if (!ok) g_fail++;
}
template <typename... Args>
static std::string fmt(const char* f, Args... args) { char b[512]; std::snprintf(b, sizeof b, f, args...); return b; }

static const double DT = 1.0 / 60.0;
static void run(Aircraft& ac, const ControlInput& in, double seconds) {
    int n = (int)(seconds / DT);
    for (int i = 0; i < n; i++) ac.step(DT, in);
}

int main() {
    std::printf("ariFS simulation test harness (1/240 s physics substeps)\n");
    World world;
    const AirportDef& ap = world.defaultAirport();

    // ---------- World sanity ----------
    {
        double thr = world.terrainHeight(ap.threshold1().x, ap.threshold1().z);
        double mid = world.terrainHeight(ap.center.x, ap.center.z);
        check("world/runway-flat", std::abs(thr - ap.elevationM) < 0.05 && std::abs(mid - ap.elevationM) < 0.05,
              fmt("thr=%.2f mid=%.2f elev=%.1f", thr, ap.elevationM, mid));
        double mtn = 0;
        for (double x = -20000; x <= 20000; x += 2000)
            mtn = std::max(mtn, world.rawHeight(x, -18000));
        check("world/mountains", mtn > 250, fmt("maxNorth=%.0f m", mtn));
    }

    // ---------- Cold & dark engine start ----------
    {
        Aircraft ac(world);
        ac.weather = weatherPreset("Clear");
        ac.spawnColdDark(ap);
        check("cold/stationary", ac.model().tm.onGround && ac.systems().engines[0].n1 < 1,
              fmt("n1=%.1f", ac.systems().engines[0].n1));
        ac.systems().setBattery(1, true);
        ac.systems().setBattery(2, true);
        ac.systems().setExternalPower(true);
        ac.systems().startEngine(0);
        ControlInput in; in.parkingBrake = true;
        run(ac, in, 25);
        A320Systems& s = ac.systems();
        check("cold/engine1-start", s.engines[0].mode == EngineState::Mode::Running &&
                                        s.engines[0].n1 > 20 && s.engines[0].n1 < 30,
              fmt("mode=%d n1=%.1f egt=%.0f thr=%.0fN", (int)s.engines[0].mode, s.engines[0].n1, s.engines[0].egt, s.engines[0].thrustN));
        s.startEngine(1);
        run(ac, in, 25);
        check("cold/engine2-start", s.engines[1].mode == EngineState::Mode::Running && s.engines[1].n1 > 20,
              fmt("n1=%.1f", s.engines[1].n1));
        check("cold/no-move-parked", ac.model().tm.groundSpeedMs < 0.2,
              fmt("gs=%.2f m/s", ac.model().tm.groundSpeedMs));
    }

    // ---------- Takeoff, climb, autopilot hold ----------
    {
        Aircraft ac(world);
        ac.spawnTakeoff(ap, /*flap*/ 1, 14000);
        ControlInput in;
        in.flapLever = 1; in.gearDownCmd = true; in.parkingBrake = false; in.throttle = 1.0;
        bool liftoff = false, rotated = false;
        double liftoffAlong = -1, maxPitch = 0;
        auto frame = world.runwayFrame(ac.model().state.pos);
        for (int i = 0; i < 60 * 90 && !liftoff; i++) {
            in.pitch = 0;
            if (ac.model().tm.iasMs > 66) { in.pitch = 0.85; rotated = true; }
            if (rotated && ac.model().tm.pitchDeg > 9) in.pitch = 0.45;
            ac.step(DT, in);
            maxPitch = std::max(maxPitch, ac.model().tm.pitchDeg);
            frame = world.runwayFrame(ac.model().state.pos);
            if (!ac.model().tm.onGround && ac.model().tm.aglM > 4.5) { liftoff = true; liftoffAlong = frame.along; }
        }
        check("takeoff/rotation", rotated && maxPitch > 6, fmt("maxPitch=%.1f deg", maxPitch, 0));
        check("takeoff/liftoff", liftoff && liftoffAlong > 0 && liftoffAlong < ap.runwayLengthM,
              fmt("liftoff along=%.0f m (rwy %.0f) spd=%.0f kt", liftoffAlong, ap.runwayLengthM, ac.model().tm.iasMs * kMsToKt));
        // Gear up + flaps up after positive climb (hold ~8 deg pitch with a PD loop).
        in.gearDownCmd = false;
        for (int i = 0; i < 60 * 12; i++) {
            in.pitch = clampd((8.0 - ac.model().tm.pitchDeg) * 0.09 - ac.model().tm.pitchRateDegS * 0.010, -0.5, 1.0);
            ac.step(DT, in);
        }
        in.flapLever = 0;
        // Pitch PD to 10 deg until 900 ft AGL.
        for (int i = 0; i < 60 * 120; i++) {
            in.pitch = clampd((10.0 - ac.model().tm.pitchDeg) * 0.10 - ac.model().tm.pitchRateDegS * 0.012, -0.6, 1.0);
            in.throttle = 0.92;
            ac.step(DT, in);
            if (ac.model().tm.aglM > 280) break;
        }
        // Engage AP + ATH: hold 5000 ft, hdg 90 (already), 250 kt.
        A320Systems& s = ac.systems();
        s.setApMaster(true);
        s.ap.hdgSelDeg = 90; s.ap.altSelFt = 5000; s.ap.altHold = true; s.ap.hdgMode = true;
        s.athActive = true; s.ap.spdSelKt = 250;
        double altMin = 1e9, altMax = -1e9, hdgErrMax = 0;
        bool captured = false;
        for (int i = 0; i < 60 * 300; i++) {
            ControlInput ain = in;
            ain.throttle = 0.4;
            ac.step(DT, ain);
            double altFt = ac.model().state.pos.y / kFtToM;
            if (ac.simTime > 0) {
                altMin = std::min(altMin, altFt); altMax = std::max(altMax, altFt);
                hdgErrMax = std::max(hdgErrMax, std::abs(wrapDeg180(ac.model().tm.headingDeg - 90)));
            }
            if (std::abs(altFt - 5000) < 60 && ac.model().tm.vspeedMs < 2.5 && ac.model().tm.vspeedMs > -2.5) captured = true;
            if (captured && altFt > 4400 && altFt < 5600) break;
        }
        check("ap/alt-hold", captured, fmt("alt=%.0f ft vs=%.1f m/s hdgErrMax=%.1f (min %.0f max %.0f)",
                                            ac.model().state.pos.y / kFtToM, ac.model().tm.vspeedMs, hdgErrMax, altMin, altMax));
        // move-assign replaced world ref? Aircraft holds const World&; assignment copies ref binding issue avoided by construction below in scenario reuse guard.
    }

    // ---------- Autopilot approach & landing ----------
    {
        Aircraft ac(world);
        ac.weather = weatherPreset("Clear");
        ac.spawnAirborne(ap, /*alt AGL*/ 300, /*speed*/ 74, /*hdg*/ 90, 12000, /*distBeforeThr*/ 4600);
        ac.systems().flapLever = 2;
        ac.systems().flapAngleDeg = 15; ac.systems().slatAngleDeg = 18;
        ac.systems().setApMaster(true);
        ac.systems().athActive = true;
        ac.systems().ap.spdSelKt = 138;
        ac.systems().setAppMode(true);
        ControlInput in; in.flapLever = 2; in.gearDownCmd = true;
        bool touched = false, onRunway = false;
        double sink = 0, touchAlong = -1, touchCross = 1e9;
        bool wasAir = false;
        for (int i = 0; i < 60 * 300 && !touched; i++) {
            ac.step(DT, in);
            if (!ac.model().tm.onGround) wasAir = true;
            if (wasAir && ac.model().tm.onGround) {
                touched = true;
                sink = ac.model().lastTouchdownSinkMs;
                auto f = world.runwayFrame(ac.model().state.pos);
                onRunway = f.overRunway; touchAlong = f.along; touchCross = f.cross;
            }
        }
        check("app/touchdown", touched && onRunway,
              fmt("sink=%.2f m/s along=%.0f cross=%.1f", sink, touchAlong, touchCross));
        check("app/gentle", touched && sink < 2.6 && ac.systems().gearDamage < 0.05,
              fmt("sink=%.2f gearDmg=%.2f airframeDmg=%.2f", sink, ac.systems().gearDamage, ac.systems().airframeDamage));
        // Rollout & stop.
        ac.systems().athActive = false;
        in.throttle = 0; in.brake = 0.55; in.pitch = -0.35; in.flapLever = 2;
        double stopAlong = -1;
        for (int i = 0; i < 60 * 90; i++) {
            ac.step(DT, in);
            if (ac.model().tm.groundSpeedMs < 0.5 && ac.model().tm.onGround) {
                stopAlong = world.runwayFrame(ac.model().state.pos).along;
                break;
            }
        }
        check("app/stop-on-runway", stopAlong > touchAlong && stopAlong < ap.runwayLengthM + 400,
              fmt("stop along=%.0f (touch %.0f)", stopAlong, touchAlong));
    }

    // ---------- Stall & recovery ----------
    {
        Aircraft ac(world);
        ac.spawnAirborne(ap, 3000, 85, 90, 12000, 0);
        ac.systems().flapLever = 0; ac.systems().gearPos = 0; ac.systems().gearLeverDown = false;
        ControlInput in; in.throttle = 0.0; in.gearDownCmd = false; in.flapLever = 0;
        bool stalled = false;
        double maxAlpha = 0;
        for (int i = 0; i < 60 * 25; i++) {
            in.pitch = 1.0;
            ac.step(DT, in);
            maxAlpha = std::max(maxAlpha, ac.model().tm.alphaDeg);
            if (ac.systems().stallWarning) stalled = true;
            if (stalled && ac.model().tm.alphaDeg > 16) break;
        }
        check("stall/stall-warning", stalled && maxAlpha > 14,
              fmt("maxAlpha=%.1f deg stallWarn=%d", maxAlpha, (int)stalled));
        for (int i = 0; i < 60 * 8; i++) { in.pitch = -0.85; ac.step(DT, in); }
        check("stall/recovery", ac.model().tm.alphaDeg < 11 && !ac.model().tm.crashed &&
                 ac.model().state.pos.y > ap.elevationM + 1500,
              fmt("alpha=%.1f alt=%.0f m vs=%.1f", ac.model().tm.alphaDeg, ac.model().state.pos.y, ac.model().tm.vspeedMs));
    }

    // ---------- Engine failure in flight ----------
    {
        Aircraft ac(world);
        ac.spawnAirborne(ap, 3000, 135, 90, 12000, 0);
        ac.systems().setApMaster(true);
        ac.systems().ap.hdgSelDeg = 90; ac.systems().ap.altSelFt = 3000 / kFtToM + 60; ac.systems().ap.altHold = true;
        ac.systems().athActive = true; ac.systems().ap.spdSelKt = 262;
        ControlInput in; in.throttle = 0.75; in.gearDownCmd = false;
        ac.systems().gearPos = 0;
        run(ac, in, 10);
        ac.systems().injectFailure(FailKind::Eng1Fail);
        double minAlt = 1e18, maxHdgErr = 0;
        for (int i = 0; i < 60 * 60; i++) {
            ac.step(DT, in);
            minAlt = std::min(minAlt, ac.model().state.pos.y);
            maxHdgErr = std::max(maxHdgErr, std::abs(wrapDeg180(ac.model().tm.headingDeg - 90)));
        }
        check("fail/engine-out-flyable", minAlt > ap.elevationM + 2200 && !ac.model().tm.crashed,
              fmt("minAlt=%.0f m maxHdgErr=%.1f deg beta=%.1f", minAlt, maxHdgErr, ac.model().tm.betaDeg));
    }

    // ---------- Hard landing damage ----------
    {
        Aircraft ac(world);
        ac.spawnAirborne(ap, 70, 76, 90, 12000, 1400);
        ac.systems().flapLever = 2; ac.systems().flapAngleDeg = 15; ac.systems().slatAngleDeg = 18;
        ac.model().state.vel.y = -11.0;  // ~2150 fpm at touchdown if uncorrected
        ControlInput in; in.throttle = 0; in.flapLever = 2; in.pitch = -0.25;
        for (int i = 0; i < 60 * 20 && !ac.model().tm.onGround; i++) ac.step(DT, in);
        check("damage/hard-landing", ac.systems().gearDamage > 0.3 || ac.systems().airframeDamage > 0.2,
              fmt("sink=%.1f gearDmg=%.2f airDmg=%.2f", ac.model().lastTouchdownSinkMs,
                   ac.systems().gearDamage, ac.systems().airframeDamage));
    }

    // ---------- Ground steering ----------
    {
        Aircraft ac(world);
        ac.spawnTakeoff(ap, 0, 10000);
        ControlInput in; in.throttle = 0.27; in.parkingBrake = false; in.yaw = 0.7; in.flapLever = 0;
        double hdg0 = ac.model().tm.headingDeg;
        bool moved = false;
        for (int i = 0; i < 60 * 14; i++) {
            ac.step(DT, in);
            if (ac.model().tm.groundSpeedMs > 1.2) moved = true;
        }
        double dh = wrapDeg180(ac.model().tm.headingDeg - hdg0);
        check("ground/nose-steer", moved && std::abs(dh) > 6,
              fmt("dh=%.1f deg gs=%.1f m/s spd=%.0f kt", dh, ac.model().tm.groundSpeedMs, ac.model().tm.iasMs * kMsToKt));
    }

    // ---------- Save / load round-trip ----------
    {
        Aircraft ac(world);
        ac.spawnAirborne(ap, 2500, 150, 135, 11000, 0);
        ControlInput in; in.throttle = 0.6; in.gearDownCmd = false;
        ac.systems().gearPos = 0;
        run(ac, in, 15);
        Vec3 p0 = ac.model().state.pos, v0 = ac.model().state.vel;
        Quat q0 = ac.model().state.quat;
        double n10 = ac.systems().engines[0].n1, fuel0 = ac.model().fuelKg;
        std::string path = ".arifs-test-save.txt";
        bool saved = saveFlightFile(path, ac, "test-flight");
        Aircraft ac2(world);
        bool loaded = loadFlightFile(path, ac2);
        double dp = (ac2.model().state.pos - p0).length();
        double dq = std::abs(ac2.model().state.quat.w * q0.w + ac2.model().state.quat.x * q0.x +
                             ac2.model().state.quat.y * q0.y + ac2.model().state.quat.z * q0.z);
        std::remove(path.c_str());
        check("save/roundtrip", saved && loaded && dp < 1e-3 && dq > 0.9999 &&
                  std::abs(ac2.systems().engines[0].n1 - n10) < 0.01 &&
                  std::abs(ac2.model().fuelKg - fuel0) < 0.01,
              fmt("dp=%.4f dq=%.5f n1=%.2f->%.2f fuel=%.1f->%.1f", dp, dq, n10, ac2.systems().engines[0].n1, fuel0, ac2.model().fuelKg));
        // Settings round-trip.
        Settings s; s.graphicsPreset = 4; s.volume = 0.33; s.lastAirportIcao = "KBLU"; s.invertY = true;
        saveSettingsFile(".arifs-test-settings.txt", s);
        Settings s2; loadSettingsFile(".arifs-test-settings.txt", s2);
        std::remove(".arifs-test-settings.txt");
        check("save/settings", s2.graphicsPreset == 4 && std::abs(s2.volume - 0.33) < 1e-6 &&
                  s2.lastAirportIcao == "KBLU" && s2.invertY,
              fmt("preset=%d vol=%.2f apt=%s", s2.graphicsPreset, s2.volume, s2.lastAirportIcao.c_str()));
    }

    // ---------- Weather gusts ----------
    {
        WeatherSim calmW(42), stormW(42);
        WeatherState calm = weatherPreset("Clear");
        WeatherState storm = weatherPreset("Storm");
        double calmSum = 0, stormSum = 0;
        int n = 3600;
        for (int i = 0; i < n; i++) {
            calmSum += calmW.update(DT, calm).length();
            stormSum += stormW.update(DT, storm).length();
        }
        check("weather/storm-gusts", stormSum / n > calm.gustAmp + storm.gustAmp * 0.5 && stormSum > calmSum * 1.8,
              fmt("calmWind=%.2f stormWind=%.2f (m/s mean)", calmSum / n, stormSum / n));
    }


    // ---------- Hydraulics / electrical telemetry ----------
    {
        Aircraft ac(world);
        ac.weather = weatherPreset("Clear");
        ac.spawnColdDark(ap);
        ControlInput in; in.parkingBrake = true;
        A320Systems& s0 = ac.systems();
        check("elec/cold-dark-dead", s0.dcVolts < 1 && s0.acVolts < 1 && s0.hydBlue < 0.05,
              fmt("dc=%.0f ac=%.0f blue=%.2f", s0.dcVolts, s0.acVolts, s0.hydBlue));
        s0.setBattery(1, true);
        run(ac, in, 6);
        check("elec/battery-only", s0.dcVolts > 18 && s0.dcVolts < 29 && s0.acVolts < 1,
              fmt("dc=%.1f ac=%.0f", s0.dcVolts, s0.acVolts));
        check("hyd/blue-pump-on-battery", s0.hydBlue > 0.7,
              fmt("blue=%.2f green=%.2f yellow=%.2f", s0.hydBlue, s0.hydGreen, s0.hydYellow));
        s0.startAPU();
        run(ac, in, 10);
        check("elec/apu-gen-ac", s0.apuGenOn && s0.acVolts > 100 && s0.dcVolts > 26,
              fmt("apuN=%.0f ac=%.0f dc=%.0f", s0.apuN, s0.acVolts, s0.dcVolts));
    }

    // ---------- Fuel tank sequencing ----------
    {
        Aircraft ac(world);
        ac.weather = weatherPreset("Clear");
        ac.spawnColdDark(ap);
        A320Systems& s0 = ac.systems();
        s0.fuelKg = 19046;
        double L, C, R;
        s0.fuelTanks(L, C, R);
        check("fuel/center-first-full", std::abs(L + C + R - 19046) < 1 && C > 1000,
              fmt("L=%.0f C=%.0f R=%.0f", L, C, R));
        s0.fuelKg = 10000;
        s0.fuelTanks(L, C, R);
        check("fuel/center-burned-first", C < 1 && std::abs(L - R) < 1 && L > 4500,
              fmt("L=%.0f C=%.0f R=%.0f", L, C, R));
        s0.fuelKg = 0;
        s0.fuelTanks(L, C, R);
        check("fuel/empty", L < 1 && C < 1 && R < 1, fmt("L=%.0f C=%.0f R=%.0f", L, C, R));
    }

    // ---------- Thrust reverser ----------
    {
        Aircraft ac(world);
        ac.weather = weatherPreset("Clear");
        ac.spawnTakeoff(ap);
        ControlInput in;
        in.parkingBrake = false;
        in.gearDownCmd = true;
        in.flapLever = 1;
        in.throttle = 0.0;
        run(ac, in, 3);  // settle at idle on the runway
        in.reverser = true;
        run(ac, in, 4);
        A320Systems& s0 = ac.systems();
        check("reverser/deploys-ground", s0.engines[0].reverser > 0.9 && s0.thrustN[0] < -500,
              fmt("rev=%.2f thr=%.0fN", s0.engines[0].reverser, s0.thrustN[0]));
        in.reverser = false;
        run(ac, in, 3);
        check("reverser/stows", s0.engines[0].reverser < 0.15 && s0.thrustN[0] > 0,
              fmt("rev=%.2f thr=%.0fN", s0.engines[0].reverser, s0.thrustN[0]));
    }

    // ---------- FMS / MCDU ----------
    {
        Aircraft ac(world);
        ac.weather = weatherPreset("Clear");
        ac.spawnAirborne(ap, 3000, 85, 90, 12000, 0);
        A320Systems& s0 = ac.systems();
        s0.fms.scratch = "TIDOR";
        bool okW = s0.fmsExec(world);
        check("fms/route-entry", okW && s0.fms.route.size() == 1 && s0.fms.activeWpt == 0,
              fmt("route=%zu active=%d", s0.fms.route.size(), s0.fms.activeWpt));
        s0.fms.scratch = "FUEL 14500";
        bool okF = s0.fmsExec(world);
        check("fms/fuel-entry", okF && std::abs(s0.fms.initFuelKg - 14500) < 1,
              fmt("init=%.0f", s0.fms.initFuelKg));
        s0.fms.scratch = "FLAP2";
        s0.fmsExec(world);
        check("fms/perf-speeds", s0.fms.vrKt > s0.fms.v1Kt && s0.fms.v2Kt > s0.fms.vrKt &&
                                  s0.fms.v1Kt > 90 && s0.fms.v2Kt < 220,
              fmt("v1=%.0f vr=%.0f v2=%.0f", s0.fms.v1Kt, s0.fms.vrKt, s0.fms.v2Kt));
        // Managed guidance: AP + HDG should turn toward TIDOR (NE of spawn).
        s0.fms.scratch = "EXEC";
        s0.fmsExec(world);
        ControlInput in;
        in.gearDownCmd = false;
        in.flapLever = 0;
        in.throttle = 0.55;
        s0.ap.master = true;
        s0.ap.hdgMode = true;
        s0.ap.altHold = false;
        s0.ap.vsMode = false;
        auto bearingTo = [&]() {
            const auto* w = world.findWaypoint("TIDOR");
            double dx = w->pos.x - ac.model().state.pos.x;
            double dz = w->pos.z - ac.model().state.pos.z;
            double b = std::atan2(dx, -dz) * 180.0 / 3.14159265;
            return std::fmod(b + 360.0, 360.0);
        };
        auto angErr = [&](double a, double b) {
            double d = std::fmod(std::abs(a - b), 360.0);
            return d > 180 ? 360 - d : d;
        };
        double err0 = angErr(ac.model().tm.headingDeg, bearingTo());
        run(ac, in, 25);
        double err1 = angErr(ac.model().tm.headingDeg, bearingTo());
        check("fms/managed-turn", s0.fms.managedHdg && err1 < err0 - 8,
              fmt("err %.0f -> %.0f deg, hdg=%.0f sel=%.0f", err0, err1, ac.model().tm.headingDeg, s0.ap.hdgSelDeg));
    }


    // ================= full-flight QA: cold & dark -> takeoff -> climb ->
    // cruise -> descent -> landing, driven only by real controls =================
    {
        Aircraft ac(world);
        ac.weather = weatherPreset("Clear");
        const AirportDef& ap0 = world.airports()[0];
        ac.spawnColdDark(ap0, 9000);
        ControlInput in;  // everything off
        A320Systems& sy = ac.systems();
        auto runQ = [&](double secs) {
            for (double t = 0; t < secs; t += 1.0 / 120.0)
                ac.step(1.0 / 120.0, in);
        };
        auto altQ = [&]() { return ac.model().state.pos.y; };
        runQ(3);
        check("qa/cold-dark-dead", sy.thrustN[0] == 0 && sy.thrustN[1] == 0 && !sy.elecPowered,
              "thr=" + std::to_string(sy.thrustN[0]));
        sy.setBattery(0, true); sy.setBattery(1, true);
        runQ(1);
        check("qa/batteries-on", std::abs(sy.dcVolts - 24.0) < 1.0, "dc=" + std::to_string(sy.dcVolts));
        sy.fms.page = A320Systems::FmsState::Page::Init;
        sy.fms.scratch = "FUEL12000"; sy.fmsExec(world);  // engines off: applies now
        sy.startAPU();
        runQ(8);
        check("qa/apu-running", sy.apuRunning && sy.acVolts > 100.0, "ac=" + std::to_string(sy.acVolts));
        sy.startEngine(0); sy.startEngine(1);
        runQ(12);
        check("qa/engines-running", sy.engines[0].running() && sy.engines[1].running(),
              "n1=" + std::to_string(sy.engines[0].n1));
        check("qa/hyd-pressurized", sy.hydGreen > 0.7 && sy.hydBlue > 0.7 && sy.hydYellow > 0.7,
              "g=" + std::to_string(sy.hydGreen) + " b=" + std::to_string(sy.hydBlue));
        check("qa/fms-fuel-entry", std::abs(sy.fuelKg - 12000.0) < 60.0, "fuel=" + std::to_string(sy.fuelKg));
        check("qa/fms-route", [&] {
            sy.fms.page = A320Systems::FmsState::Page::FPln;
            sy.fms.scratch = "KBLU"; sy.fmsExec(world);
            sy.fms.scratch = "TIDOR"; sy.fmsExec(world);
            return sy.fms.route.size() >= 2;
        }(), "route=" + std::to_string(sy.fms.route.size()));
        in.parkingBrake = false;
        in.flapLever = 2;
        in.throttle = 1.0;  // TOGA roll
        runQ(3);
        double spdMax = 0;
        bool airborneSeen = false, rotated = false;
        for (int i = 0; i < 120 * 60 && !airborneSeen; i++) {
            in.pitch = 0;
            if (ac.model().tm.iasMs > 66) { in.pitch = 0.85; rotated = true; }
            if (rotated && ac.model().tm.pitchDeg > 9) in.pitch = 0.45;
            ac.step(1.0 / 120.0, in);
            const auto& tm = ac.model().tm;
            spdMax = std::max(spdMax, tm.groundSpeedMs);
            if (!tm.onGround && tm.aglM > 4.5) airborneSeen = true;
        }
        check("qa/takeoff-roll", airborneSeen, "spdMax=" + std::to_string(spdMax));
        // PD pitch hold ~10 deg (proven baseline technique), gear up en route;
        // climb until 900 m absolute (config 1 then 0 as speed allows)
        for (int i = 0; i < 120 * 90; i++) {
            in.pitch = std::max(-0.6, std::min(1.0, (10.0 - ac.model().tm.pitchDeg) * 0.10
                                                     - ac.model().tm.pitchRateDegS * 0.012));
            in.throttle = 0.92;
            if (ac.model().tm.aglM > 60) in.gearDownCmd = false;
            if (ac.model().tm.iasMs > 95) in.flapLever = 0;
            ac.step(1.0 / 120.0, in);
            if (altQ() > 900) break;
        }
        const auto& tm1 = ac.model().tm;
        check("qa/climb", altQ() > 600 && tm1.vspeedMs > 2,
              "alt=" + std::to_string(altQ()) + " vs=" + std::to_string(tm1.vspeedMs));
        check("qa/gear-up", sy.gearPos < 0.05, "gear=" + std::to_string(sy.gearPos));
        in.throttle = 0.58; in.pitch = 0; in.flapLever = 0;
        // level cruise: pitch PD to a gentle 1.5 deg hold
        for (int i = 0; i < 120 * 25; i++) {
            in.pitch = std::max(-1.0, std::min(1.0, (0.026 - ac.model().tm.pitchDeg * 0.017453) * 8.0));
            ac.step(1.0 / 120.0, in);
        }
        const auto& tm2 = ac.model().tm;
        check("qa/cruise", altQ() > 800 && tm2.groundSpeedMs > 100,
              "alt=" + std::to_string(altQ()) + " gs=" + std::to_string(tm2.groundSpeedMs));
        in.throttle = 0.15; in.pitch = -0.30; in.speedbrake = 0.6;
        for (int i = 0; i < 120 * 45; i++) {
            const auto& t = ac.model().tm;
            double tgtRad = -std::asin(std::max(-0.9, std::min(0.9, 2.5 / std::max(30.0, t.groundSpeedMs))));
            in.pitch = std::max(-1.0, std::min(1.0, (tgtRad - t.pitchDeg * 0.017453) * 8.0));
            ac.step(1.0 / 120.0, in);
        }
        double altDescent = altQ();
        in.gearDownCmd = true; in.flapLever = 3;
        runQ(5);
        in.pitch = -0.12; in.speedbrake = 0.25;
        for (int i = 0; i < 120 * 30; i++) {
            const auto& t = ac.model().tm;
            double tgtRad = -std::asin(std::max(-0.9, std::min(0.9, 5.0 / std::max(30.0, t.groundSpeedMs))));
            in.pitch = std::max(-1.0, std::min(1.0, (tgtRad - t.pitchDeg * 0.017453) * 8.0));
            ac.step(1.0 / 120.0, in);
        }
        in.flapLever = 4; in.throttle = 0.22;
        for (int i = 0; i < 120 * 240; i++) {
            const auto& t0 = ac.model().tm;
            double tgtF = 0.06;
            if (t0.aglM > 25) tgtF = -std::asin(std::max(-0.9, std::min(0.9, 2.5 / std::max(30.0, t0.groundSpeedMs))));
            in.pitch = std::max(-1.0, std::min(1.0, (tgtF - t0.pitchDeg * 0.017453) * 8.0));
            ac.step(1.0 / 120.0, in);
            const auto& t = ac.model().tm;
            if (t.onGround) break;
        }
        const auto& tm4 = ac.model().tm;
        check("qa/descent-landing", tm4.onGround && altQ() < altDescent + 50,
              "altPD=" + std::to_string(altDescent) + " finalAlt=" + std::to_string(altQ()));
        in.brake = 1.0; in.throttle = 0; in.pitch = -0.3; in.reverser = true;
        runQ(45);
        check("qa/stopped-or-slow", ac.model().tm.groundSpeedMs < 15,
              "gs=" + std::to_string(ac.model().tm.groundSpeedMs));
        check("qa/fuel-burned", sy.fuelKg < 12000 && sy.fuelKg > 0, "fuel=" + std::to_string(sy.fuelKg));
        check("qa/flaps-extended", std::abs(sy.flapAngleDeg) > 10, "flapDeg=" + std::to_string(sy.flapAngleDeg));
    }

    std::printf("%s (%d failures)\n", g_fail == 0 ? "ALL TESTS PASSED" : "TESTS FAILED", g_fail);
    return g_fail == 0 ? 0 : 1;
}
