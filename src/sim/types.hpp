// Shared simulation types for ariFS: pilot input, aircraft spec, weather, airports.
#pragma once
#include "../core/math.hpp"
#include <array>
#include <string>
#include <vector>

namespace arifs {

// Continuous + discrete pilot/autopilot inputs fed into the aircraft systems each step.
// pitch: +1 = stick full back (nose up) ... -1 = stick full forward
// roll : +1 = stick full right ... -1 = left
// yaw  : +1 = right rudder pedal ... -1 = left
struct ControlInput {
    double pitch = 0;
    double roll = 0;
    double yaw = 0;
    double throttle = 0;      // 0..1 lever position (0 = idle detent on A320, 1 = TOGA)
    double brake = 0;         // 0..1 pedal braking (ignored while parking brake set: parking wins)
    double speedbrake = 0;    // commanded speedbrake lever 0..1 (systems rate-limits)
    int flapLever = 0;        // 0=UP 1=1 2=2 3=3 4=FULL
    bool gearDownCmd = true;
    bool parkingBrake = false;
    bool autobrake = false;   // MED autobrake armed
    bool reverser = false;    // thrust reverser commanded (effective on ground only)
};

// Surface commands produced by the aircraft systems (FBW) for the flight model.
struct SurfaceCmd {
    double elevator = 0;   // -1..1 (+ = nose-up moment)
    double aileron = 0;    // -1..1 (+ = roll right)
    double rudder = 0;     // -1..1 (+ = yaw right)
    double spoilers = 0;   // 0..1 speedbrake panels
    double groundSpoiler = 0;  // 0..1 lift dump on ground
    int flapConfig = 0;        // actual config 0..4
    double flapDeg = 0;        // actual flap surface angle (for visuals)
    double slatDeg = 0;
    bool gearDown = true;
    double gearTransit = 1;    // 1 = down locked, 0 = up, in between = transit
    double brake = 0;
    bool parkingBrake = false;
    double noseSteer = 0;      // -1..1 steering angle fraction
};

// Physical aircraft definition (A320neo-class defaults, tuned from public data).
struct AircraftSpec {
    std::string name = "Airbus A320";
    std::string id = "a320";
    double emptyMass = 42600;       // kg
    double maxFuel = 19046;         // kg
    double wingArea = 122.6;        // m^2
    double span = 34.1;             // m
    double meanChord = 4.19;        // m
    double aspect = 9.49;
    double oswald = 0.80;
    double cd0Clean = 0.0185;
    double clAlpha = 4.9;           // per rad
    double alpha0Deg = 3.0;         // incidence+cambber offset
    double cm0 = 0.030;
    double cmAlpha = -0.85;
    double cmElevator = 0.80;
    double cmQ = -3.5;
    double clBeta = -0.09;   // beta>0 (vel. right of nose) -> wind from left -> roll right is +Mx... sign per beta def
    double clAileron = 0.16;
    double clP = -0.45;
    double cnBeta = 0.14;    // weathervane: beta<0 (vel left of nose) -> yaw left (Mz<0)
    double cnRudder = 0.085;
    double cnR = -0.18;
    double maxThrustPerEngine = 118000;  // N, CFM56-5B class at takeoff rating
    double idleN1 = 24.0;                // %
    Vec3 inertiaBase{1.15e6, 3.85e6, 4.30e6};  // @ ~65 t
    double refMassForInertia = 65000;
    // flap aerodynamics per config index 0..4 (0,1,2,3,FULL)
    double flapCL[5] = {0.0, 0.30, 0.52, 0.76, 1.02};
    double flapCD[5] = {0.0, 0.010, 0.024, 0.044, 0.068};
    double flapCm[5] = {0.0, -0.03, -0.06, -0.10, -0.14};
    double stallAlphaDeg[5] = {15.0, 17.0, 19.0, 21.0, 23.0};
    double flapSurfaceDeg[5] = {0.0, 10.0, 15.0, 22.0, 32.0};
    double slatDeg[5] = {0.0, 13.0, 18.0, 23.0, 27.0};
    double gearCD = 0.012;
    // CG-relative gear attach points (body frame, meters). Origin = CG.
    // x fwd, y right, z down. Wheel bottoms when fully extended:
    Vec3 noseGearAttach{13.5, 0.0, 3.15};
    double noseWheelRadius = 0.40;
    Vec3 mainGearL{-0.8, -3.6, 2.65};
    Vec3 mainGearR{-0.8, 3.6, 2.65};
    double mainWheelRadius = 0.50;
    Vec3 tailPoint{-16.2, 0.0, 1.10};
    Vec3 bellyPoint{0.0, 0.0, 1.95};
    Vec3 enginePosL{5.5, -5.75, 1.95};
    Vec3 enginePosR{5.5, 5.75, 1.95};
    double fuselageHalfLen = 18.8;
};

inline AircraftSpec a320Spec() { return AircraftSpec{}; }

// Telemetry produced by the flight model each step (drives instruments, UI, audio, tests).
struct Telemetry {
    double iasMs = 0;        // indicated airspeed-ish (calibrated = TAS at low mach approx)
    double tasMs = 0;
    double mach = 0;
    double alphaDeg = 0;
    double betaDeg = 0;
    double pitchDeg = 0;
    double rollDeg = 0;
    double headingDeg = 0;
    double vspeedMs = 0;     // inertial vertical speed
    double groundSpeedMs = 0;
    double gLoad = 1.0;
    double aglM = 0;         // above ground level at CG
    double radioAltM = 1e6;
    double rho = 1.225;
    bool onGround = false;
    bool crashed = false;
    bool tailstrike = false;
    double touchdownSinkMs = 0;
    double maxGearLoadRatio = 0;
    double pitchRateDegS = 0, rollRateDegS = 0, yawRateDegS = 0;
};

struct WeatherState {
    std::string name = "Clear";
    Vec3 windMps{0, 0, 0};        // prevailing wind vector (direction wind blows toward), world frame
    double gustAmp = 0;           // m/s gust amplitude scale
    double turbulence = 0;        // 0..1
    double visibilityM = 60000;   // prevailing visibility (fog)
    double rain = 0;              // 0..1
    double tempC = 15;
    double qnh = 1013.25;         // hPa
    double cloudCover = 0.15;     // 0..1
    double cloudBaseM = 900;      // above ground
    double timeOfDay = 10.0;      // hours 0..24
    bool storm = false;
};

inline WeatherState weatherPreset(const std::string& id) {
    WeatherState w;
    if (id == "Windy") {
        w.name = "Windy"; w.windMps = {-14, 0, 5}; w.gustAmp = 4; w.turbulence = 0.45;
        w.visibilityM = 40000; w.cloudCover = 0.4; w.cloudBaseM = 1100; w.tempC = 12;
    } else if (id == "Rain") {
        w.name = "Rain"; w.windMps = {-7, 0, 2}; w.gustAmp = 2.5; w.turbulence = 0.55;
        w.visibilityM = 7000; w.rain = 0.8; w.cloudCover = 0.9; w.cloudBaseM = 450; w.tempC = 11;
    } else if (id == "Fog") {
        w.name = "Fog"; w.windMps = {-2, 0, 0}; w.gustAmp = 0.5; w.turbulence = 0.05;
        w.visibilityM = 900; w.rain = 0.15; w.cloudCover = 1.0; w.cloudBaseM = 120; w.tempC = 8;
    } else if (id == "Storm") {
        w.name = "Thunderstorm"; w.windMps = {-18, 0, -6}; w.gustAmp = 9; w.turbulence = 1.0;
        w.visibilityM = 5000; w.rain = 1.0; w.cloudCover = 1.0; w.cloudBaseM = 600; w.tempC = 24;
        w.storm = true;
    } else if (id == "GoldenHour") {
        w.name = "Golden Hour"; w.windMps = {-4, 0, 1}; w.gustAmp = 1; w.turbulence = 0.15;
        w.visibilityM = 50000; w.cloudCover = 0.35; w.cloudBaseM = 1400; w.tempC = 18; w.timeOfDay = 18.6;
    } else if (id == "Night") {
        w.name = "Clear Night"; w.windMps = {-3, 0, 0}; w.gustAmp = 0.8; w.turbulence = 0.1;
        w.visibilityM = 60000; w.cloudCover = 0.1; w.cloudBaseM = 1500; w.tempC = 10; w.timeOfDay = 22.5;
    }
    return w;
}
inline std::vector<std::string> weatherPresetIds() {
    return {"Clear", "GoldenHour", "Windy", "Rain", "Fog", "Storm", "Night"};
}

struct AirportDef {
    std::string icao = "KARI";
    std::string name = "Ari International";
    Vec3 center{0, 0, 0};          // world position of runway midpoint (surface level)
    double elevationM = 18;
    double runwayHeadingDeg = 90;  // direction of runway 09 (toward +X/east when 90)
    double runwayLengthM = 3200;
    double runwayWidthM = 45;
    int runwayNumber = 9;          // e.g. 9 -> "09", opposite end is 27
    bool grassStrip = false;

    // Along-runway unit vector (direction of the numbered runway, e.g. east for 09).
    Vec3 alongDir() const {
        double h = runwayHeadingDeg * kDeg2Rad;
        return {std::sin(h), 0, -std::cos(h)};
    }
    // Right-of-centerline unit vector when facing alongDir (along x up).
    Vec3 crossDir() const { return alongDir().cross(Vec3{0, 1, 0}); }
    Vec3 threshold1() const { return center - alongDir() * (runwayLengthM * 0.5); }  // numbers end
    Vec3 threshold2() const { return center + alongDir() * (runwayLengthM * 0.5); }

    // Position in runway frame: along = meters from threshold1 (0..L on runway),
    // cross = meters right of centerline facing runwayNumber direction.
    void toRunwayFrame(const Vec3& p, double& along, double& cross) const {
        Vec3 rel = p - threshold1();
        Vec3 a = alongDir();
        // crossDir defined so that cross>0 is to the right when facing alongDir:
        // right vector = along x up? right = (along) cross (up)?? For along=+X(east), right is +Z(south): (1,0,0)x(0,1,0)=(0,0,1) OK.
        Vec3 r = a.cross(Vec3{0, 1, 0});
        along = rel.dot(a);
        cross = rel.dot(r);
    }
    // Approach gate: distance nm before threshold1 on final (heading = runwayHeading), at given altitude AGL.
    Vec3 finalApproachPos(double distBeforeM, double aglM) const {
        Vec3 t = threshold1();
        Vec3 a = alongDir();
        return t - a * distBeforeM + Vec3{0, aglM, 0};
    }
};

}  // namespace arifs
