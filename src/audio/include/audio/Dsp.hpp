// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// Small, allocation-free DSP building blocks used by the procedural vehicle
// sounds. Everything here runs on the audio thread and is deliberately
// independent of the physics (audio never feeds back into the simulation), so
// plain `float` is fine; the determinism rules apply to the physics engine only.
namespace sim::audio::dsp {

inline constexpr float kPi = 3.14159265358979f;
inline constexpr float kTwoPi = 6.28318530717959f;

// Replaces NaN / infinity with zero; the last line of defence in the mixer.
inline float sanitize(float v) {
    return std::isfinite(v) ? v : 0.0f;
}

inline float clamp01(float v) {
    return std::clamp(sanitize(v), 0.0f, 1.0f);
}

// Smooth-step in [0, 1] between `edge0` and `edge1`.
inline float smoothstep(float edge0, float edge1, float x) {
    const float t = clamp01((x - edge0) / (edge1 - edge0));
    return t * t * (3.0f - 2.0f * t);
}

// Cheap saturating soft clipper: bounded to (-1, 1) for any finite input.
inline float softClip(float x) {
    x = sanitize(x);
    return x / (1.0f + std::fabs(x));
}

// Engine order frequency (Hz): firing frequency of a four-stroke engine with
// `cylinders` cylinders at `rpm`. One firing per cylinder every two crank turns.
inline float firingFrequency(float rpm, int cylinders) {
    return std::max(sanitize(rpm), 0.0f) / 60.0f * static_cast<float>(std::max(cylinders, 1)) * 0.5f;
}

// Fast white noise (xorshift32), output in [-1, 1).
class Noise {
public:
    explicit Noise(std::uint32_t seed = 0x9E3779B9u) : state_(seed != 0u ? seed : 1u) {}
    float next() {
        state_ ^= state_ << 13;
        state_ ^= state_ >> 17;
        state_ ^= state_ << 5;
        return static_cast<float>(static_cast<std::int32_t>(state_)) * (1.0f / 2147483648.0f);
    }

private:
    std::uint32_t state_;
};

// One-pole low-pass.
class OnePole {
public:
    void setCutoff(float hz, float sampleRate) {
        hz = std::clamp(hz, 1.0f, sampleRate * 0.45f);
        a_ = 1.0f - std::exp(-kTwoPi * hz / sampleRate);
    }
    float process(float x) {
        y_ += a_ * (x - y_);
        return y_;
    }
    void reset() { y_ = 0.0f; }

private:
    float a_ = 0.1f;
    float y_ = 0.0f;
};

// State-variable band-pass (Chamberlin), stable for cutoffs up to ~sampleRate/6.
class BandPass {
public:
    void set(float hz, float q, float sampleRate) {
        hz = std::clamp(hz, 20.0f, sampleRate / 6.0f);
        f_ = 2.0f * std::sin(kPi * hz / sampleRate);
        damp_ = 1.0f / std::max(q, 0.5f);
    }
    float process(float x) {
        low_ += f_ * band_;
        const float high = x - low_ - damp_ * band_;
        band_ += f_ * high;
        low_ = sanitize(low_);
        band_ = sanitize(band_);
        return band_;
    }
    void reset() { low_ = band_ = 0.0f; }

private:
    float f_ = 0.1f;
    float damp_ = 1.0f;
    float low_ = 0.0f;
    float band_ = 0.0f;
};

// Exponential smoothing toward a target with a time constant in seconds.
class Smoother {
public:
    explicit Smoother(float initial = 0.0f) : value_(initial) {}
    float process(float target, float timeConstant, float sampleRate) {
        const float a = 1.0f - std::exp(-1.0f / (std::max(timeConstant, 1.0e-4f) * sampleRate));
        value_ += a * (sanitize(target) - value_);
        return value_;
    }
    float value() const { return value_; }
    void set(float v) { value_ = v; }

private:
    float value_;
};

// Phase accumulator in turns [0, 1).
inline float advancePhase(float& phase, float hz, float sampleRate) {
    phase += sanitize(hz) / sampleRate;
    phase -= std::floor(phase);
    return phase;
}

} // namespace sim::audio::dsp
