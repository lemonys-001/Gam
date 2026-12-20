// ariFS audio implementation: procedural synthesis into an SDL3 audio stream.
#include "audio.hpp"
#include <SDL3/SDL.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace arifs {

bool Audio::init() {
    SDL_AudioSpec spec;
    spec.format = SDL_AUDIO_F32;
    spec.channels = 2;
    spec.freq = 44100;
    stream_ = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, nullptr, nullptr);
    if (!stream_) {
        SDL_Log("[ariFS] audio stream unavailable: %s", SDL_GetError());
        return false;
    }
    SDL_ResumeAudioStreamDevice((SDL_AudioStream*)stream_);
    return true;
}

void Audio::shutdown() {
    if (stream_) {
        SDL_DestroyAudioStream((SDL_AudioStream*)stream_);
        stream_ = nullptr;
    }
}

void Audio::click() { clickT_ = 0.05; }
void Audio::starter() { starterT_ = 2.6; }
void Audio::beepWarn() { beepT_ = 0.45; beepFreq_ = 880; }
void Audio::beepInfo() { beepT_ = 0.16; beepFreq_ = 1320; }

void Audio::update(double dt, const Telemetry& tm, const A320Systems& sys, double /*throttle*/) {
    if (!stream_ || dt <= 0) return;
    // drop overly-buffered audio to stay in sync
    int queued = SDL_GetAudioStreamQueued((SDL_AudioStream*)stream_);
    if ((double)queued / (44100 * 2 * 4) > 0.6) {
        SDL_ClearAudioStream((SDL_AudioStream*)stream_);
    }
    int count = std::max(1, std::min(8192, (int)(dt * 44100)));
    std::vector<float> buf((size_t)count * 2);
    double n1a = sys.engines[0].n1, n1b = sys.engines[1].n1;
    double f1 = 24.0 + n1a * 0.62;
    double f2 = 24.0 + n1b * 0.62;
    double g1 = std::min(1.0, n1a / 100.0) * 0.30 + (n1a > 1 ? 0.05 : 0.0);
    double g2 = std::min(1.0, n1b / 100.0) * 0.30 + (n1b > 1 ? 0.05 : 0.0);
    double tas = tm.tasMs;
    double windGain = std::min(0.55, tas / 260.0 * 0.5);
    // gear/flap transit whine
    double transit = 0;
    if (sys.surfaces.gearTransit > 0.02 && sys.surfaces.gearTransit < 0.98) transit = 0.05;
    // gear lock clunk at the end of a transit
    if (prevGearPos_ >= 0) {
        bool wasT = prevGearPos_ > 0.02 && prevGearPos_ < 0.98;
        bool nowT = sys.gearPos > 0.02 && sys.gearPos < 0.98;
        if (wasT && !nowT) thumpT_ = 0.18;
    }
    prevGearPos_ = sys.gearPos;
    double flapMoving = (prevFlapDeg_ >= 0 && std::abs(sys.flapAngleDeg - prevFlapDeg_) > 0.01) ? 1.0 : 0.0;
    prevFlapDeg_ = sys.flapAngleDeg;
    warnRepT_ -= dt;
    if (sys.masterWarning && warnRepT_ <= 0) { beepWarn(); warnRepT_ = 1.4; }
    for (int i = 0; i < count; i++) {
        double tt = (double)i / 44100.0;
        phase1_ += f1 / 44100.0;
        phase2_ += f2 / 44100.0;
        double s1 = 2.0 * (phase1_ - std::floor(phase1_)) - 1.0;
        double s2 = 2.0 * (phase2_ - std::floor(phase2_)) - 1.0;
        if (phase1_ > 1e6) phase1_ = std::fmod(phase1_, 1.0);
        if (phase2_ > 1e6) phase2_ = std::fmod(phase2_, 1.0);
        // one-pole lowpass (engine tone is dark)
        double a1 = 0.18 + std::min(0.35, n1a / 300.0);
        double a2 = 0.18 + std::min(0.35, n1b / 300.0);
        lp1_ += (float)(a1 * (s1 - lp1_));
        lp2_ += (float)(a2 * (s2 - lp2_));
        // harmonics
        double h1 = std::sin(phase1_ * 2 * 3.14159265 * 2.0) * 0.25;
        double h2 = std::sin(phase2_ * 2 * 3.14159265 * 2.0) * 0.25;
        // fan rush noise tied to N1
        float nz = nextRand();
        noiseLp_ += 0.25f * (nz - noiseLp_);
        double fan = noiseLp_ * (0.10 * (n1a + n1b) / 200.0);
        // wind noise (band-ish lowpassed white)
        float wn = nextRand();
        windLp_ += 0.12f * (wn - windLp_);
        double wind = windLp_ * windGain * 1.6;
        double left = (lp1_ * g1 + h1 * g1 * 0.6) * 0.7 + lp2_ * g2 * 0.3 + fan * 0.7 + wind;
        double right = (lp2_ * g2 + h2 * g2 * 0.6) * 0.7 + lp1_ * g1 * 0.3 + fan * 0.7 + wind;
        // transit whine
        if (transit > 0) {
            double w = std::sin(2 * 3.14159265 * 720.0 * tt + phase1_ * 6.28) * transit;
            left += w; right += w;
        }
        // APU whine
        if (sys.apuN > 3) {
            double ag = std::min(1.0, sys.apuN / 100.0) * 0.04;
            double awn = std::sin(2 * 3.14159265 * (500.0 + sys.apuN * 4.0) * tt + phase1_) * ag;
            left += awn; right += awn;
        }
        // starter motor (APU / engine start)
        if (starterT_ > 0) {
            double frac = 1.0 - starterT_ / 2.6;
            starterPhase_ += (35.0 + frac * 55.0) / 44100.0;
            double saw = 2.0 * (starterPhase_ - std::floor(starterPhase_)) - 1.0;
            double env = std::min(1.0, starterT_ * 1.5);
            double ss = (saw * 0.09 + nextRand() * 0.04) * env;
            left += ss; right += ss;
        }
        // gear clunk thump
        if (thumpT_ > 0) {
            double th = std::sin(2 * 3.14159265 * 65.0 * tt) * 0.28 * (thumpT_ / 0.18);
            left += th; right += th;
        }
        // flap servo whine
        if (flapMoving > 0) {
            double fw = std::sin(2 * 3.14159265 * 280.0 * tt) * 0.022;
            left += fw; right += fw;
        }
        // beeps
        if (beepT_ > 0) {
            double env = std::min(1.0, beepT_ * 6.0);
            double b = std::sin(2 * 3.14159265 * beepFreq_ * tt) * 0.16 * env;
            // second pulse for warn
            if (beepFreq_ < 1000) b *= (std::fmod(2 * 3.14159265 * beepFreq_ * tt, 6.283) > 0.2) ? 1.0 : 0.3;
            left += b; right += b;
        }
        // ui click (short filtered burst)
        if (clickT_ > 0) {
            double e = clickT_ / 0.05;
            double c = nextRand() * 0.22 * e;
            left += c; right += c;
        }
        buf[i * 2 + 0] = (float)std::max(-1.0, std::min(1.0, left * volume_));
        buf[i * 2 + 1] = (float)std::max(-1.0, std::min(1.0, right * volume_));
    }
    starterT_ = std::max(0.0, starterT_ - dt);
    thumpT_ = std::max(0.0, thumpT_ - dt);
    beepT_ = std::max(0.0, beepT_ - dt);
    clickT_ = std::max(0.0, clickT_ - dt);
    SDL_PutAudioStreamData((SDL_AudioStream*)stream_, buf.data(), (int)(buf.size() * sizeof(float)));
}

}  // namespace arifs
