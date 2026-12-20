// ariFS A320 aircraft systems: engines, electrics, hydraulics, FBW control laws,
// autopilot + autothrottle, flap/gear actuation, warnings and failure modelling.
// This layer translates pilot input into surface commands + engine thrust for the
// pure flight model. Everything here affects the simulation (no decorative gauges).
#pragma once
#include "airframe.hpp"
#include <string>
#include <utility>
#include <vector>

namespace arifs {

enum class FailKind { None, Eng1Fail, Eng2Fail, HydBlueFail, GearStuck, ApuFail };

struct EngineState {
    enum class Mode { Off, Starting, Running, Failed };
    Mode mode = Mode::Off;
    double n1 = 0;        // %
    double egt = 15;      // deg C
    double startT = 0;    // s since start initiated
    double fuelFlow = 0;  // kg/s
    double thrustN = 0;   // current thrust output (filled by systems)
    double reverser = 0;  // 0 stowed .. 1 fully deployed
    bool running() const { return mode == Mode::Running; }
};

struct ApState {
    bool master = false;
    bool hdgMode = true;
    bool altHold = true;
    bool vsMode = false;
    bool appMode = false;
    bool appArmed = false;
    bool locCaptured = false;
    bool gsCaptured = false;
    double hdgSelDeg = 90;
    double altSelFt = 5000;
    double vsSelFpm = 0;
    double spdSelKt = 250;
    // outputs for display
    double bankCmdDeg = 0;
    double vsCmdFpm = 0;
};

class A320Systems {
public:
    explicit A320Systems(AircraftSpec spec = a320Spec()) : spec_(std::move(spec)) {}

    // --- electrical / pneumatic state ---
    bool bat1 = false, bat2 = false;
    bool extPower = false;
    bool apuRunning = false, apuFault = false;
    double apuN = 0;
    EngineState engines[2];

    // --- hydraulics (normalized pressure 0..1) ---
    double hydGreen = 0, hydYellow = 0, hydBlue = 0;

    // --- fuel (total is canonical; 3-tank split derives from it) ---
    double fuelKg = 10000;
    static constexpr double kWingTankCapKg = 8800, kCtrTankCapKg = 6260;
    // A320-style sequencing: center tank burns first, then both wings.
    void fuelTanks(double& L, double& C, double& R) const;

    // --- actuation state ---
    int flapLever = 0;
    double flapAngleDeg = 0, slatAngleDeg = 0;
    double speedbrakeActual = 0;
    bool gearLeverDown = true;
    double gearPos = 1;  // 1=down locked, 0=up (visual/aero fraction)
    bool parkingBrake = true;
    double brakePedal = 0;
    bool autobrakeArmed = false;
    double throttleLever = 0;  // 0 idle .. 1 TOGA (or ATH-managed)

    bool elecPowered = false;
    double controlAuthority = 0;  // 0..1 surface effectiveness

    // --- electrical / hydraulic telemetry (ECAM pages) ---
    double dcVolts = 0, acVolts = 0;
    bool gen1On = false, gen2On = false, apuGenOn = false;
    bool pumpGreenEng = false, pumpBlueElec = false, pumpYellowElec = false;
    bool reverserCmd = false;

    ApState ap;
    bool athActive = false;
    double athThrottle = 0;

    // --- failures / damage ---
    bool failed[2] = {false, false};
    bool hydBlueFailed = false;
    bool gearStuck = false;
    double gearDamage = 0;      // 0..1 (1 = collapsed)
    double airframeDamage = 0;  // 0..1
    bool fireWarning = false;
    bool masterWarning = false;
    bool stallWarning = false;
    bool gpwsPullUp = false;
    int ecamLowerPage = 0;  // 0=FUEL 1=ELEC 2=HYD 3=GEAR (auto-shown in transit)
    std::vector<std::string> ecam;    // current ECAM messages/warnings
    std::vector<std::string> hints;   // contextual next-step hints (HUD checklist)

    SurfaceCmd surfaces;
    std::array<double, 2> thrustN{0, 0};

    // --- Flight management system (MCDU) ---
    struct FmsState {
        enum class Page { Ident, Init, FPln, Perf, Nav };
        Page page = Page::Ident;
        std::string scratch;
        bool scratchError = false;
        double zfwKg = 58500;      // entered zero-fuel weight
        double initFuelKg = -1;    // entered fuel (applied on ground, engines off)
        int perfFlap = 1;
        double flexTemp = 0;
        double v1Kt = 0, vrKt = 0, v2Kt = 0;
        std::vector<std::string> route;   // F-PLN waypoint ids
        int activeWpt = -1;               // index being steered to (-1 = none)
        Vec3 activeWptPos{0, 0, 0};
        bool managedHdg = false;          // EXEC: AP steers to active waypoint
    };
    FmsState fms;
    void fmsReset();
    bool fmsExec(const World& world);     // validate + apply scratchpad entry
    void fmsComputePerf();                // V-speeds from weight/config
    std::vector<std::pair<std::string, std::string>> mcduLines(const Telemetry& tm) const;

    void resetColdDark(double fuel);
    void resetReadyForTakeoff(double fuel, int flapConfig);

    // Commands (called from UI / key bindings / tests).
    void setBattery(int which, bool on);
    void setExternalPower(bool on) { extPower = on; }
    void startAPU();
    void stopAPU() { apuRunning = false; }
    void startEngine(int i);
    void stopEngine(int i);
    void injectFailure(FailKind k);
    void clearFailures();
    void setApMaster(bool on) { ap.master = on && elecPowered; }
    void setAppMode(bool on);

    // Main per-step update: reads telemetry/state, writes surfaces + thrustN.
    void update(double dt, const ControlInput& in, const Telemetry& tm, const FlightState& st,
                const WeatherState& wx, const World& world);

    int flapConfigActual() const;
    double machForDisplay(const Telemetry& tm) const { return tm.mach; }
    bool anyEngineRunning() const { return engines[0].running() || engines[1].running(); }
    bool apEngaged() const { return ap.master && elecPowered && controlAuthority > 0.55; }

private:
    AircraftSpec spec_;
    double apPitchOut = 0, apRollOut = 0;
    double apPitchInt = 0;
    double apAlphaFilt = 0.05;
    double prevThetaCmd = 0;
    double athIntegrator = 0;
    double groundSpoilerLatch = 0;
    double gpwsTimer = 0;
    void fmsUpdate(const FlightState& st, const World& world);
    void updateEngines(double dt, const Telemetry& tm, double rho);
    void updateActuators(double dt, const ControlInput& in, const Telemetry& tm);
    void updateWarnings(const Telemetry& tm, const FlightState& st);
};

}  // namespace arifs
