// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include "audio/AudioEngine.hpp"
#include "audio/VehicleSound.hpp"
#include "drive/Track.hpp"
#include "physics/PhysicsTypes.hpp"
#include "vehicle/Electronics.hpp"
#include "vehicle/VehicleModel.hpp"

namespace sim::app::drive {

// Plays the procedural vehicle sound for one car. It only *reads* the vehicle
// (telemetry getters) once per frame and hands a plain struct to the synth, so
// audio can never feed back into the physics and determinism is untouched.
// Without an audio device (or with `engine == nullptr`) every call is a no-op.
class CarAudio final : public audio::ISynthSource {
public:
    CarAudio(audio::AudioEngine* engine, const vehicle::VehicleSetup& setup);
    ~CarAudio() override;

    CarAudio(const CarAudio&) = delete;
    CarAudio& operator=(const CarAudio&) = delete;

    // Call once per rendered frame with the wall-clock frame time. `surface` is
    // what the car is driving on; `boost` in [0, 1] is the turbo boost for cars
    // that have one (the vehicle model has no turbo yet, so scenes pass 0).
    void update(const vehicle::VehicleModel& car, const vehicle::ElectronicControlUnit& aids, Surface surface,
                double frameDelta, float boost = 0.0f);

    // Collision thump: other code (barrier / obstacle contacts) may call this
    // with an intensity in [0, 1]. Safe from any thread.
    void triggerImpact(float intensity) { synth_.triggerImpact(intensity); }

    // Pure mapping from telemetry to the synth input (unit-testable in isolation).
    static float normalisedSlip(double slipRatio, double slipAngle);

    // ISynthSource (audio thread).
    void render(float* interleavedStereo, std::uint32_t frames) override { synth_.render(interleavedStereo, frames); }

private:
    audio::AudioEngine* engine_ = nullptr;
    audio::AudioEngine::SoundHandle handle_ = audio::AudioEngine::kInvalidSound;
    audio::VehicleSynth synth_;
    double peakTorque_ = 1.0;
    int cylinders_ = 4;

    // Impact detection from the chassis velocity change between two updates.
    bool havePrevious_ = false;
    physics::Vec3 previousVelocity_{0.0};
    physics::Vec3 previousPosition_{0.0};
    double impactCooldown_ = 0.0;
};

} // namespace sim::app::drive
