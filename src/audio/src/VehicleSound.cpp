// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "audio/VehicleSound.hpp"

#include <algorithm>
#include <cmath>

namespace sim::audio {

namespace mapping {

float squealGain(float normalisedSlip) {
    // Silent up to 70 % of the limit, full from 160 %.
    return dsp::smoothstep(0.7f, 1.6f, std::fabs(dsp::sanitize(normalisedSlip)));
}

float windGain(float speed) {
    const float v = std::max(dsp::sanitize(speed), 0.0f);
    // Dynamic pressure ~ v^2, normalised to 70 m/s (about 250 km/h).
    return dsp::clamp01((v * v) / (70.0f * 70.0f));
}

float kerbRumbleRate(float speed, float stripeLength) {
    return std::max(dsp::sanitize(speed), 0.0f) / std::max(stripeLength, 0.05f);
}

float squealPitch(float speed, float normalisedSlip, bool rear) {
    const float v = dsp::clamp01(dsp::sanitize(speed) / 60.0f);
    const float s = dsp::clamp01((std::fabs(dsp::sanitize(normalisedSlip)) - 0.7f) / 1.5f);
    const float base = rear ? 780.0f : 930.0f;
    return base * (1.0f + 0.25f * v + 0.18f * s);
}

float whistlePitch(float boost) {
    return 1800.0f + 5200.0f * dsp::clamp01(boost);
}

} // namespace mapping

namespace {

constexpr int kHarmonics = 14;
// Fixed phase offsets per harmonic: avoids the "all sines start in phase" buzz.
constexpr std::array<float, kHarmonics> kHarmonicPhase = {0.00f, 0.37f, 0.81f, 0.12f, 0.58f, 0.93f, 0.26f,
                                                          0.71f, 0.05f, 0.49f, 0.88f, 0.33f, 0.64f, 0.19f};

float cyclesToRadians(float turns) {
    return dsp::kTwoPi * turns;
}

} // namespace

VehicleSynth::VehicleSynth(float sampleRate) : sampleRate_(sampleRate > 8000.0f ? sampleRate : 48000.0f) {
    for (auto& p : params_) {
        p.store(0.0f, std::memory_order_relaxed);
    }
    VehicleSoundInput defaults;
    setInput(defaults);
    configureFilters();
}

void VehicleSynth::setSampleRate(float sampleRate) {
    if (sampleRate > 8000.0f) {
        sampleRate_ = sampleRate;
        configureFilters();
    }
}

void VehicleSynth::configureFilters() {
    mechanicalFilter_.setCutoff(1400.0f, sampleRate_);
    impactFilter_.setCutoff(900.0f, sampleRate_);
    roughFilter_.setCutoff(1800.0f, sampleRate_);
    roughBand_.set(550.0f, 1.2f, sampleRate_);
    dcBlock_.setCutoff(18.0f, sampleRate_);
    blowFilter_.set(3200.0f, 1.0f, sampleRate_);
    brakeFilter_.set(2600.0f, 6.0f, sampleRate_);
    windLow_.setCutoff(1500.0f, sampleRate_);
    windBand_.set(900.0f, 0.7f, sampleRate_);
    rollFilter_.setCutoff(500.0f, sampleRate_);
}

void VehicleSynth::setInput(const VehicleSoundInput& in) {
    using dsp::clamp01;
    using dsp::sanitize;
    const auto store = [this](Param p, float v) { params_[p].store(sanitize(v), std::memory_order_relaxed); };
    store(kRpm, std::max(in.rpm, 0.0f));
    store(kRevLimit, std::max(in.revLimitRpm, 1000.0f));
    store(kIdle, std::max(in.idleRpm, 300.0f));
    store(kCylinders, static_cast<float>(std::clamp(in.cylinders, 1, 16)));
    store(kThrottle, clamp01(in.throttle));
    store(kLoad, clamp01(in.load));
    store(kShifting, in.shifting ? 1.0f : 0.0f);
    store(kLimiter, in.limiter ? 1.0f : 0.0f);
    store(kBoost, clamp01(in.boost));
    store(kFrontSlip, std::max(in.frontSlip, 0.0f));
    store(kRearSlip, std::max(in.rearSlip, 0.0f));
    store(kSpeed, std::max(in.speed, 0.0f));
    store(kBrake, clamp01(in.brake));
    store(kAbs, clamp01(in.absActivity));
    store(kKerb, clamp01(in.kerb));
    store(kRough, clamp01(in.rough));
    store(kAir, clamp01(in.airborne));
}

void VehicleSynth::triggerImpact(float intensity) {
    const float v = dsp::clamp01(intensity);
    float current = impact_.load(std::memory_order_relaxed);
    while (v > current && !impact_.compare_exchange_weak(current, v, std::memory_order_relaxed)) {
    }
}

void VehicleSynth::render(float* out, std::uint32_t frames) {
    using namespace dsp;
    if (out == nullptr || frames == 0) {
        return;
    }
    const float sr = sampleRate_;

    // Block-rate parameters.
    const float rpmTarget = param(kRpm);
    const float revLimit = param(kRevLimit);
    const float idle = param(kIdle);
    const int cylinders = static_cast<int>(param(kCylinders) + 0.5f);
    const float throttle = param(kThrottle);
    const float loadTarget = param(kLoad);
    const bool shifting = param(kShifting) > 0.5f;
    const bool limiter = param(kLimiter) > 0.5f;
    const float boost = param(kBoost);
    const float frontSlip = param(kFrontSlip);
    const float rearSlip = param(kRearSlip);
    const float speed = param(kSpeed);
    const float brake = param(kBrake);
    const float absTarget = param(kAbs);
    const float kerbTarget = param(kKerb);
    const float roughTarget = param(kRough);
    const float grounded = 1.0f - param(kAir);
    const float volumeTarget = volume_.load(std::memory_order_relaxed);

    // One-shots detected at block rate.
    const float impact = impact_.exchange(0.0f, std::memory_order_relaxed);
    if (impact > 0.0f) {
        impactEnvelope_ = std::max(impactEnvelope_, impact);
        impactPhase_ = 0.0f;
    }
    // Blow-off valve: throttle slammed shut while the turbo is spooled.
    if (previousThrottle_ > 0.5f && throttle < 0.25f && previousBoost_ > 0.25f) {
        blowEnvelope_ = std::max(blowEnvelope_, previousBoost_);
    }
    previousThrottle_ = throttle;
    previousBoost_ = boost;

    const float rpmFraction = clamp01((rpmTarget - idle) / std::max(revLimit - idle, 1.0f));
    const float squealTargetFront = mapping::squealGain(frontSlip) * grounded;
    const float squealTargetRear = mapping::squealGain(rearSlip) * grounded;
    const float pitchFront = mapping::squealPitch(speed, frontSlip, false);
    const float pitchRear = mapping::squealPitch(speed, rearSlip, true);
    squealFilterFront_.set(pitchFront, 14.0f, sr);
    squealFilterRear_.set(pitchRear, 14.0f, sr);
    intakeFilter_.set(std::clamp(300.0f + 2.0f * firingFrequency(rpmTarget, cylinders), 200.0f, 2500.0f), 1.5f, sr);
    const float windCutoff = 350.0f + speed * 28.0f;
    windLow_.setCutoff(windCutoff, sr);
    rollFilter_.setCutoff(260.0f + speed * 16.0f, sr);
    const float kerbRate = mapping::kerbRumbleRate(speed);
    const float whistleHz = mapping::whistlePitch(boost);
    const float rollTarget = clamp01(speed / 50.0f) * 0.11f * grounded;
    const float windTarget = mapping::windGain(speed);
    const float brakeSquealTarget =
        brake * smoothstep(1.0f, 3.0f, speed) * (1.0f - smoothstep(4.0f, 14.0f, speed)) * grounded;
    const float rumbleSpeed = clamp01(speed / 12.0f);

    for (std::uint32_t i = 0; i < frames; ++i) {
        // ---- Engine ------------------------------------------------------
        const float rpm = rpmSmooth_.process(rpmTarget, 0.025f, sr);
        const float load = loadSmooth_.process(std::max(loadTarget, 0.8f * throttle), 0.06f, sr);
        const float duck = shiftDuck_.process(shifting ? 0.22f : 1.0f, shifting ? 0.02f : 0.07f, sr);
        const float cut = limiterCut_.process(limiter ? 1.0f : 0.0f, 0.01f, sr);

        const float f0 = firingFrequency(rpm, cylinders);
        advancePhase(crankPhase_, f0, sr);
        advancePhase(halfPhase_, f0 / static_cast<float>(std::max(cylinders, 1)) * 2.0f, sr);

        const float brightness = 0.3f + 0.7f * load;
        float harmonics = 0.0f;
        for (int k = 1; k <= kHarmonics; ++k) {
            const float hz = f0 * static_cast<float>(k);
            if (hz > sr * 0.42f) {
                break;
            }
            float a = std::pow(static_cast<float>(k), -0.75f) *
                      std::exp(-static_cast<float>(k - 1) * 0.28f * (1.25f - brightness));
            // Exhaust / intake resonances: a moving formant gives the RPM-dependent timbre.
            const float r1 = (hz - 280.0f) / 160.0f;
            const float r2 = (hz - 950.0f) / 380.0f;
            a *= 1.0f + 1.6f * std::exp(-r1 * r1) + 0.9f * brightness * std::exp(-r2 * r2);
            const float phase = crankPhase_ * static_cast<float>(k) + kHarmonicPhase[static_cast<std::size_t>(k - 1)];
            harmonics += a * std::sin(cyclesToRadians(phase));
        }
        // Sub-orders: the crank rotation frequency and its 1.5 order give the lumpy idle.
        const float lumps =
            0.30f * std::sin(cyclesToRadians(halfPhase_)) + 0.18f * std::sin(cyclesToRadians(halfPhase_ * 1.5f + 0.3f));
        const float engineTone = (harmonics * 0.34f + lumps * (1.0f - 0.5f * rpmFraction)) * 0.55f;

        const float intake =
            intakeFilter_.process(intakeNoise_.next()) * (0.9f * throttle * (0.4f + rpmFraction) + 0.05f);
        const float mechanical = mechanicalFilter_.process(intakeNoise_.next()) * (0.03f + 0.07f * rpmFraction);

        limiterPhase_ += 17.0f / sr;
        limiterPhase_ -= std::floor(limiterPhase_);
        const float limiterGate = 1.0f - 0.75f * cut * (limiterPhase_ < 0.5f ? 1.0f : 0.0f);

        const float engineGain = (0.32f + 0.68f * load) * duck * limiterGate;
        float mix = (engineTone + intake + mechanical) * engineGain;

        // ---- Turbo -------------------------------------------------------
        const float boostS = boostSmooth_.process(boost, 0.12f, sr);
        if (boostS > 0.01f) {
            advancePhase(whistlePhase_, mapping::whistlePitch(boostS), sr);
            const float whistle =
                std::sin(cyclesToRadians(whistlePhase_)) + 0.2f * std::sin(cyclesToRadians(whistlePhase_ * 2.0f));
            mix += whistle * 0.030f * boostS * boostS * (0.3f + 0.7f * throttle);
        }
        if (blowEnvelope_ > 0.001f) {
            blowEnvelope_ *= std::exp(-1.0f / (0.28f * sr));
            mix += blowFilter_.process(blowNoise_.next()) * blowEnvelope_ * 0.45f;
        }
        (void)whistleHz;

        // ---- Tyres -------------------------------------------------------
        const float sqF = squealFront_.process(squealTargetFront, 0.05f, sr);
        const float sqR = squealRear_.process(squealTargetRear, 0.05f, sr);
        float tyres = 0.0f;
        if (sqF > 0.002f) {
            advancePhase(squealPhaseFront_, pitchFront, sr);
            const float tone = std::sin(cyclesToRadians(squealPhaseFront_)) +
                               0.35f * std::sin(cyclesToRadians(squealPhaseFront_ * 2.0f + 0.2f));
            tyres += sqF * (0.12f * tone + 1.1f * squealFilterFront_.process(squealNoise_.next()));
        }
        if (sqR > 0.002f) {
            advancePhase(squealPhaseRear_, pitchRear, sr);
            const float tone = std::sin(cyclesToRadians(squealPhaseRear_)) +
                               0.35f * std::sin(cyclesToRadians(squealPhaseRear_ * 2.0f + 0.7f));
            tyres += sqR * (0.12f * tone + 1.1f * squealFilterRear_.process(squealNoise_.next()));
        }
        const float roll = rollSmooth_.process(rollTarget, 0.1f, sr);
        tyres += rollFilter_.process(rollNoise_.next()) * roll * 2.4f;

        // Grass / gravel rumble and kerb thumps.
        const float rough = roughSmooth_.process(roughTarget * rumbleSpeed * grounded, 0.08f, sr);
        if (rough > 0.002f) {
            const float n = roughNoise_.next();
            tyres += (roughFilter_.process(n) * 0.9f + roughBand_.process(n) * 1.4f) * rough * 0.55f;
        }
        const float kerb = kerbSmooth_.process(kerbTarget * clamp01(speed / 4.0f) * grounded, 0.03f, sr);
        if (kerb > 0.002f && kerbRate > 0.5f) {
            advancePhase(kerbPhase_, kerbRate, sr);
            const float env = std::exp(-kerbPhase_ * 9.0f);
            const float tone = std::sin(cyclesToRadians(kerbPhase_ * 80.0f / kerbRate));
            tyres += kerb * env * (0.75f * tone + 0.5f * roughFilter_.process(roughNoise_.next()));
        }
        mix += tyres * 0.7f;

        // ---- Wind ----------------------------------------------------------
        const float wind = windSmooth_.process(windTarget, 0.15f, sr);
        const float w = windNoise_.next();
        mix += (windLow_.process(w) * 0.8f + windBand_.process(w) * 0.5f) * wind * 0.45f;

        // ---- Brakes --------------------------------------------------------
        const float absS = absSmooth_.process(absTarget, 0.03f, sr);
        const float brakeSqueal = brakeSmooth_.process(brakeSquealTarget, 0.1f, sr);
        if (absS > 0.003f) {
            absPhase_ += 14.0f / sr;
            absPhase_ -= std::floor(absPhase_);
            const float gate = absPhase_ < 0.5f ? 1.0f : 0.0f;
            const float click = std::exp(-absPhase_ * 40.0f);
            mix += absS * (gate * 0.07f * brakeFilter_.process(brakeNoise_.next()) +
                           0.12f * click * std::sin(cyclesToRadians(absPhase_ * 90.0f)));
        }
        if (brakeSqueal > 0.003f) {
            advancePhase(brakeSquealPhase_, 2900.0f + 400.0f * brakeSqueal, sr);
            mix += brakeSqueal * 0.03f * std::sin(cyclesToRadians(brakeSquealPhase_));
        }

        // ---- Impact --------------------------------------------------------
        if (impactEnvelope_ > 0.0005f) {
            impactEnvelope_ *= std::exp(-1.0f / (0.22f * sr));
            advancePhase(impactPhase_, 38.0f + 70.0f * impactEnvelope_, sr);
            mix += impactEnvelope_ * (0.85f * std::sin(cyclesToRadians(impactPhase_)) +
                                      0.6f * impactFilter_.process(impactNoise_.next()));
        }

        // ---- Output --------------------------------------------------------
        mix -= dcBlock_.process(mix);
        const float volume = volumeSmooth_.process(volumeTarget, 0.02f, sr);
        const float sample = softClip(mix * 1.1f) * 0.9f * volume;
        out[2 * i] = sample;
        out[2 * i + 1] = sample;
    }
    lastSpeed_ = speed;
    lastRpmTarget_ = rpmTarget;
    lastBrake_ = brake;
}

} // namespace sim::audio
