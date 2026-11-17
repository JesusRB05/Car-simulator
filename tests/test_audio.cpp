// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include "audio/AudioEngine.hpp"
#include "audio/Dsp.hpp"
#include "audio/VehicleSound.hpp"
#include "drive/CarAudio.hpp"

using namespace sim::audio;

namespace {

constexpr float kRate = 48000.0f;

// Renders `seconds` of the synth (after `warmup` seconds that are discarded) and
// returns the mono samples.
std::vector<float> renderMono(VehicleSynth& synth, float seconds, float warmup = 0.3f) {
    const auto block = [&](std::uint32_t frames, std::vector<float>* sink) {
        std::vector<float> buffer(frames * 2);
        synth.render(buffer.data(), frames);
        if (sink != nullptr) {
            for (std::uint32_t i = 0; i < frames; ++i) {
                CHECK(buffer[2 * i] == buffer[2 * i + 1]);
                sink->push_back(buffer[2 * i]);
            }
        }
    };
    for (int i = 0; i < static_cast<int>(warmup * kRate / 480.0f); ++i) {
        block(480, nullptr);
    }
    std::vector<float> samples;
    for (int i = 0; i < static_cast<int>(seconds * kRate / 480.0f); ++i) {
        block(480, &samples);
    }
    return samples;
}

// Goertzel power at one frequency.
double tonePower(const std::vector<float>& x, double hz) {
    const double w = 2.0 * 3.14159265358979 * hz / kRate;
    const double c = 2.0 * std::cos(w);
    double s1 = 0.0;
    double s2 = 0.0;
    for (const float v : x) {
        const double s = v + c * s1 - s2;
        s2 = s1;
        s1 = s;
    }
    return (s1 * s1 + s2 * s2 - c * s1 * s2) / static_cast<double>(x.size());
}

double energy(const std::vector<float>& x) {
    double e = 0.0;
    for (const float v : x) {
        e += static_cast<double>(v) * v;
    }
    return e / static_cast<double>(x.size());
}

VehicleSoundInput engineInput(float rpm, float throttle) {
    VehicleSoundInput in;
    in.rpm = rpm;
    in.cylinders = 4;
    in.throttle = throttle;
    in.load = throttle;
    return in;
}

} // namespace

TEST_CASE("audio: engine order frequency follows rpm and cylinder count") {
    CHECK(dsp::firingFrequency(6000.0f, 4) == doctest::Approx(200.0f));
    CHECK(dsp::firingFrequency(3000.0f, 6) == doctest::Approx(150.0f));
    CHECK(dsp::firingFrequency(0.0f, 4) == 0.0f);
    CHECK(dsp::firingFrequency(-100.0f, 4) == 0.0f);
    CHECK(dsp::firingFrequency(std::nanf(""), 4) == 0.0f);
}

TEST_CASE("audio: mapping functions are bounded and monotonic") {
    CHECK(mapping::squealGain(0.0f) == 0.0f);
    CHECK(mapping::squealGain(0.5f) == 0.0f);
    CHECK(mapping::squealGain(5.0f) == doctest::Approx(1.0f));
    float previous = 0.0f;
    for (float slip = 0.0f; slip < 3.0f; slip += 0.05f) {
        const float g = mapping::squealGain(slip);
        CHECK(g >= previous);
        CHECK(g <= 1.0f);
        previous = g;
    }
    CHECK(mapping::windGain(0.0f) == 0.0f);
    CHECK(mapping::windGain(35.0f) < mapping::windGain(70.0f));
    CHECK(mapping::windGain(1000.0f) == doctest::Approx(1.0f));
    CHECK(mapping::windGain(-5.0f) == 0.0f);
    CHECK(mapping::kerbRumbleRate(10.0f, 0.5f) == doctest::Approx(20.0f));
    CHECK(mapping::whistlePitch(1.0f) > mapping::whistlePitch(0.0f));
}

TEST_CASE("audio: engine pitch tracks rpm") {
    // Firing frequency of a 4-cylinder is rpm/30 Hz: 2400 rpm -> 80 Hz, 4800 -> 160 Hz.
    VehicleSynth low(kRate);
    low.setInput(engineInput(2400.0f, 0.6f));
    const auto lowSamples = renderMono(low, 1.0f);
    VehicleSynth high(kRate);
    high.setInput(engineInput(4800.0f, 0.6f));
    const auto highSamples = renderMono(high, 1.0f);

    CHECK(tonePower(lowSamples, 80.0) > 4.0 * tonePower(lowSamples, 160.0 * 1.31));
    CHECK(tonePower(lowSamples, 80.0) > 5.0 * tonePower(highSamples, 80.0));
    CHECK(tonePower(highSamples, 160.0) > 5.0 * tonePower(lowSamples, 160.0));
    // Layered harmonics: the second and third orders are present too.
    CHECK(tonePower(highSamples, 320.0) > 1.0e-6);
    CHECK(tonePower(highSamples, 480.0) > 1.0e-6);
}

TEST_CASE("audio: engine is louder and brighter under load") {
    VehicleSynth coast(kRate);
    coast.setInput(engineInput(4000.0f, 0.0f));
    VehicleSynth loaded(kRate);
    loaded.setInput(engineInput(4000.0f, 1.0f));
    CHECK(energy(renderMono(loaded, 0.5f)) > 1.5 * energy(renderMono(coast, 0.5f)));
}

TEST_CASE("audio: output stays finite and bounded for any input") {
    VehicleSynth synth(kRate);
    std::vector<float> buffer(2 * 480);
    const float nasty[] = {0.0f, 1.0f, -1.0f, 1.0e9f, -1.0e9f, std::nanf(""), INFINITY, -INFINITY};
    int round = 0;
    for (const float a : nasty) {
        for (const float b : nasty) {
            VehicleSoundInput in;
            in.rpm = a;
            in.revLimitRpm = b;
            in.idleRpm = b;
            in.cylinders = round % 20 - 2;
            in.throttle = a;
            in.load = b;
            in.shifting = (round & 1) != 0;
            in.limiter = (round & 2) != 0;
            in.boost = a;
            in.frontSlip = b;
            in.rearSlip = a;
            in.speed = b;
            in.brake = a;
            in.absActivity = b;
            in.kerb = a;
            in.rough = b;
            in.airborne = a;
            synth.setInput(in);
            synth.triggerImpact(b);
            ++round;
            for (int block = 0; block < 4; ++block) {
                synth.render(buffer.data(), 480);
                for (const float v : buffer) {
                    REQUIRE(std::isfinite(v));
                    REQUIRE(std::fabs(v) <= 1.0f);
                }
            }
        }
    }
}

TEST_CASE("audio: a flat-out stress run stays below full scale") {
    VehicleSynth synth(kRate);
    VehicleSoundInput in = engineInput(7000.0f, 1.0f);
    in.cylinders = 8;
    in.boost = 1.0f;
    in.frontSlip = 2.0f;
    in.rearSlip = 2.0f;
    in.speed = 80.0f;
    in.kerb = 1.0f;
    in.rough = 1.0f;
    in.brake = 1.0f;
    in.absActivity = 1.0f;
    synth.setInput(in);
    synth.triggerImpact(1.0f);
    float peak = 0.0f;
    for (const float v : renderMono(synth, 1.0f, 0.0f)) {
        peak = std::max(peak, std::fabs(v));
    }
    CHECK(peak < 1.0f);
    CHECK(peak > 0.1f);
}

TEST_CASE("audio: tyre squeal appears with slip and surface noise with speed") {
    VehicleSoundInput grip = engineInput(3000.0f, 0.3f);
    grip.speed = 25.0f;
    VehicleSoundInput slide = grip;
    slide.frontSlip = 2.0f;
    slide.rearSlip = 2.0f;
    VehicleSynth a(kRate);
    a.setInput(grip);
    VehicleSynth b(kRate);
    b.setInput(slide);
    const double pitch = mapping::squealPitch(25.0f, 2.0f, false);
    CHECK(tonePower(renderMono(b, 0.5f), pitch) > 10.0 * tonePower(renderMono(a, 0.5f), pitch));

    VehicleSoundInput grass = grip;
    grass.rough = 1.0f;
    VehicleSynth c(kRate);
    c.setInput(grass);
    VehicleSynth d(kRate);
    d.setInput(grip);
    CHECK(energy(renderMono(c, 0.5f)) > energy(renderMono(d, 0.5f)));
}

TEST_CASE("audio: turbo whistle and impact thump") {
    VehicleSoundInput noBoost = engineInput(4000.0f, 1.0f);
    VehicleSoundInput boosted = noBoost;
    boosted.boost = 1.0f;
    VehicleSynth a(kRate);
    a.setInput(noBoost);
    VehicleSynth b(kRate);
    b.setInput(boosted);
    const double whistle = mapping::whistlePitch(1.0f);
    CHECK(tonePower(renderMono(b, 0.5f, 1.0f), whistle) > 20.0 * tonePower(renderMono(a, 0.5f, 1.0f), whistle));

    VehicleSynth quiet(kRate);
    quiet.setInput(VehicleSoundInput{});
    const double before = energy(renderMono(quiet, 0.2f));
    quiet.triggerImpact(1.0f);
    std::vector<float> hit = renderMono(quiet, 0.2f, 0.0f);
    CHECK(energy(hit) > 20.0 * before);
    // The thump decays.
    const auto late = renderMono(quiet, 0.2f, 1.5f);
    CHECK(energy(late) < 0.1 * energy(hit));
}

TEST_CASE("audio: blow-off valve fires when the throttle closes under boost") {
    VehicleSynth synth(kRate);
    VehicleSoundInput in = engineInput(5000.0f, 1.0f);
    in.boost = 0.9f;
    synth.setInput(in);
    renderMono(synth, 0.1f, 0.5f);
    in.throttle = 0.0f;
    in.load = 0.0f;
    synth.setInput(in);
    const double burst = energy(renderMono(synth, 0.15f, 0.0f));
    // Compare with the same engine state without the valve event.
    VehicleSynth steady(kRate);
    steady.setInput(in);
    CHECK(burst > energy(renderMono(steady, 0.15f, 0.5f)));
}

TEST_CASE("audio: engine wrapper degrades to silence without a device") {
    AudioEngine engine(false);
    CHECK_FALSE(engine.isRunning());
    engine.setMasterVolume(2.0f);
    CHECK(engine.masterVolume() == 1.0f);
    engine.setSfxVolume(-1.0f);
    CHECK(engine.sfxVolume() == 0.0f);
    engine.setMasterVolume(std::nanf(""));
    CHECK(engine.masterVolume() == 1.0f);

    VehicleSynth synth;
    struct Source final : ISynthSource {
        VehicleSynth* synth;
        void render(float* out, std::uint32_t frames) override { synth->render(out, frames); }
    } source;
    source.synth = &synth;
    const auto handle = engine.addSource(source);
    CHECK(handle == AudioEngine::kInvalidSound);
    engine.removeSource(handle);
    engine.play(handle);
    engine.stop(handle);
    engine.stopAll();
    engine.update();
}

TEST_CASE("audio: CarAudio slip normalisation") {
    using sim::app::drive::CarAudio;
    CHECK(CarAudio::normalisedSlip(0.0, 0.0) == 0.0f);
    CHECK(CarAudio::normalisedSlip(0.12, 0.0) == doctest::Approx(1.0f));
    CHECK(CarAudio::normalisedSlip(0.0, -0.10) == doctest::Approx(1.0f));
    CHECK(CarAudio::normalisedSlip(0.12, 0.10) == doctest::Approx(std::sqrt(2.0f)));
    CHECK(CarAudio::normalisedSlip(std::nan(""), 0.0) == 0.0f);
}

TEST_CASE("audio: CarAudio without an engine is inert") {
    using namespace sim::app::drive;
    const auto setup = sim::vehicle::makeDefaultVehicleSetup();
    CarAudio audio(nullptr, setup);
    audio.triggerImpact(1.0f);
}
