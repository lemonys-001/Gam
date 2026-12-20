// ariFS audio: fully synthesized engine / wind / warning / UI sounds played
// through an SDL audio stream. No audio assets required; everything is
// generated from simulation state (N1, airspeed, gear/flap transit).
#pragma once
#include "../sim/systems.hpp"
#include "../sim/types.hpp"
#include <cstdint>

namespace arifs {

class Audio {
public:
    bool init();
    void shutdown();
    void setVolume(float v) { volume_ = v < 0 ? 0 : (v > 1 ? 1 : v); }
    float volume() const { return volume_; }
    bool ready() const { return stream_ != nullptr; }

    // Mix `dt` seconds of audio driven by current sim state.
    void update(double dt, const Telemetry& tm, const A320Systems& sys, double throttle);
    void click();
    void starter();  // APU / engine starter motor sound
    void beepWarn();
    void beepInfo();

private:
    void pushSamples(int count);
    void* stream_ = nullptr;  // SDL_AudioStream*
    float volume_ = 0.8f;
    // synth state kept across blocks
    double phase1_ = 0, phase2_ = 0;
    float lp1_ = 0, lp2_ = 0, windLp_ = 0, noiseLp_ = 0;
    uint32_t rng_ = 22222;
    double starterT_ = 0, starterPhase_ = 0, thumpT_ = 0;
    double prevGearPos_ = -1, prevFlapDeg_ = -1, warnRepT_ = 0;
    double beepT_ = 0;      // remaining beep time (s)
    double beepFreq_ = 880;
    double clickT_ = 0;
    float nextRand() {
        rng_ = rng_ * 1664525u + 1013904223u;
        return (float)((rng_ >> 8) & 0xFFFF) / 32767.5f - 1.0f;
    }
};

}  // namespace arifs
