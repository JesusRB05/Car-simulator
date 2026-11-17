// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "audio/Dsp.hpp"

namespace sim::audio {

// What the simulation tells the sound, once per frame. Plain data: the audio
// layer only ever reads the simulation, it never writes back into it.
struct VehicleSoundInput {
    float rpm = 0.0f;
    float revLimitRpm = 7000.0f;
    float idleRpm = 900.0f;
    int cylinders = 4;
    float throttle = 0.0f; // [0, 1] what the engine gets
    float load = 0.0f;     // [0, 1] engine torque as a fraction of the peak
    bool shifting = false;
    bool limiter = false; // rev limiter cutting fuel
    float boost = 0.0f;   // [0, 1] turbo boost (zero when the car has none)
    // Per axle slip, normalised so 1 = the tyre is at its limit.
    float frontSlip = 0.0f;
    float rearSlip = 0.0f;
    float speed = 0.0f;       // m/s, absolute
    float brake = 0.0f;       // [0, 1]
    float absActivity = 0.0f; // [0, 1] brake modulation by ABS
    float kerb = 0.0f;        // [0, 1] share of the wheels on a kerb
    float rough = 0.0f;       // [0, 1] share of the wheels on grass / gravel
    float airborne = 0.0f;    // [0, 1] share of the wheels off the ground
};

// Mapping helpers (pure functions, unit tested).
namespace mapping {
// Normalised slip (1 = at the grip limit) to squeal loudness: silent well below
// the limit, rising smoothly beyond it, bounded to [0, 1].
float squealGain(float normalisedSlip);
// Wind loudness from speed (m/s), roughly with the dynamic pressure, in [0, 1].
float windGain(float speed);
// Kerb rumble rate (Hz) from speed: one bump per stripe of `stripeLength` metres.
float kerbRumbleRate(float speed, float stripeLength = 0.5f);
// Squeal pitch (Hz) rises a little with speed and slip.
float squealPitch(float speed, float normalisedSlip, bool rear);
// Turbo whistle pitch (Hz) from boost in [0, 1].
float whistlePitch(float boost);
} // namespace mapping

// Procedural vehicle sound: engine (layered firing-order harmonics, intake and
// mechanical noise), turbo whistle and blow-off, tyre squeal, rolling and
// rumble noise, kerb thumps, wind, brake / ABS chatter and one-shot impacts.
//
// Thread model: the simulation thread calls setInput() / triggerImpact(); the
// audio thread calls render(). Parameters travel through relaxed atomics (a torn
// read between two fields is inaudible), so the audio thread never locks.
class VehicleSynth {
public:
    explicit VehicleSynth(float sampleRate = 48000.0f);

    void setSampleRate(float sampleRate);
    void setInput(const VehicleSoundInput& input);
    // Impact thump: intensity in [0, 1]; may be called from any thread.
    void triggerImpact(float intensity);
    void setVolume(float volume) { volume_.store(dsp::clamp01(volume), std::memory_order_relaxed); }

    // Renders `frames` interleaved stereo frames (overwrites `out`).
    void render(float* out, std::uint32_t frames);

private:
    enum Param {
        kRpm,
        kRevLimit,
        kIdle,
        kCylinders,
        kThrottle,
        kLoad,
        kShifting,
        kLimiter,
        kBoost,
        kFrontSlip,
        kRearSlip,
        kSpeed,
        kBrake,
        kAbs,
        kKerb,
        kRough,
        kAir,
        kParamCount
    };

    float param(Param p) const { return params_[p].load(std::memory_order_relaxed); }
    void configureFilters();

    float sampleRate_;
    std::array<std::atomic<float>, kParamCount> params_{};
    std::atomic<float> impact_{0.0f};
    std::atomic<float> volume_{1.0f};

    // Engine.
    float crankPhase_ = 0.0f; // turns of the firing frequency
    float halfPhase_ = 0.0f;  // turns of the crank
    dsp::Smoother rpmSmooth_{900.0f};
    dsp::Smoother loadSmooth_;
    dsp::Smoother shiftDuck_{1.0f};
    dsp::Smoother limiterCut_;
    dsp::Noise intakeNoise_{0x1234567u};
    dsp::BandPass intakeFilter_;
    dsp::OnePole mechanicalFilter_;
    float limiterPhase_ = 0.0f;
    // Turbo.
    float whistlePhase_ = 0.0f;
    dsp::Smoother boostSmooth_;
    dsp::Noise blowNoise_{0xB10Bu};
    dsp::BandPass blowFilter_;
    float blowEnvelope_ = 0.0f;
    float previousBoost_ = 0.0f;
    float previousThrottle_ = 0.0f;
    // Tyres.
    float squealPhaseFront_ = 0.0f;
    float squealPhaseRear_ = 0.0f;
    dsp::Smoother squealFront_;
    dsp::Smoother squealRear_;
    dsp::Noise squealNoise_{0x5EA1u};
    dsp::BandPass squealFilterFront_;
    dsp::BandPass squealFilterRear_;
    dsp::Noise rollNoise_{0x401u};
    dsp::OnePole rollFilter_;
    dsp::Smoother rollSmooth_;
    // Surface rumble.
    float kerbPhase_ = 0.0f;
    dsp::Smoother kerbSmooth_;
    dsp::Smoother roughSmooth_;
    dsp::Noise roughNoise_{0x6A57u};
    dsp::OnePole roughFilter_;
    dsp::BandPass roughBand_;
    // Wind.
    dsp::Noise windNoise_{0x71Du};
    dsp::OnePole windLow_;
    dsp::BandPass windBand_;
    dsp::Smoother windSmooth_;
    // Brakes.
    float absPhase_ = 0.0f;
    dsp::Smoother absSmooth_;
    dsp::Smoother brakeSmooth_;
    dsp::Noise brakeNoise_{0xBA4Eu};
    dsp::BandPass brakeFilter_;
    float brakeSquealPhase_ = 0.0f;
    // Impact.
    float impactEnvelope_ = 0.0f;
    float impactPhase_ = 0.0f;
    dsp::Noise impactNoise_{0x1A9Cu};
    dsp::OnePole impactFilter_;
    // Output stage.
    dsp::OnePole dcBlock_;
    dsp::Smoother volumeSmooth_{1.0f};
    float lastSpeed_ = 0.0f;
    float lastRpmTarget_ = 900.0f;
    float lastBrake_ = 0.0f;
};

} // namespace sim::audio
