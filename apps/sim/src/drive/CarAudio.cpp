// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "drive/CarAudio.hpp"

#include <algorithm>
#include <cmath>

namespace sim::app::drive {

namespace {

constexpr double kTwoPi = 6.283185307179586;
// Slip values at which the tyre is at its grip limit (typical peaks of the
// Magic Formula): ratio ~0.12, angle ~0.10 rad (about 6 degrees).
constexpr double kPeakSlipRatio = 0.12;
constexpr double kPeakSlipAngle = 0.10;

} // namespace

CarAudio::CarAudio(audio::AudioEngine* engine, const vehicle::VehicleSetup& setup) : engine_(engine) {
    for (std::size_t i = 0; i < setup.engine.map.speed.size(); ++i) {
        peakTorque_ = std::max(peakTorque_, setup.engine.map.torqueAt(setup.engine.map.speed[i], 1.0));
    }
    // The setup does not describe the cylinder count; a six-cylinder rasp is a
    // good middle ground for a sports car and only shapes the timbre.
    cylinders_ = 6;
    if (engine_ != nullptr && engine_->isRunning()) {
        synth_.setSampleRate(engine_->sampleRate());
        handle_ = engine_->addSource(*this);
    }
}

CarAudio::~CarAudio() {
    if (engine_ != nullptr && handle_ != audio::AudioEngine::kInvalidSound) {
        engine_->removeSource(handle_);
    }
}

float CarAudio::normalisedSlip(double slipRatio, double slipAngle) {
    const double r = std::isfinite(slipRatio) ? slipRatio / kPeakSlipRatio : 0.0;
    const double a = std::isfinite(slipAngle) ? slipAngle / kPeakSlipAngle : 0.0;
    return static_cast<float>(std::sqrt(r * r + a * a));
}

void CarAudio::update(const vehicle::VehicleModel& car, const vehicle::ElectronicControlUnit& aids, Surface surface,
                      double frameDelta, float boost) {
    if (handle_ == audio::AudioEngine::kInvalidSound) {
        return;
    }
    const auto& cfg = car.setup().engine.config;
    audio::VehicleSoundInput in;
    in.rpm = static_cast<float>(car.engineSpeed() * 60.0 / kTwoPi);
    in.revLimitRpm = static_cast<float>(cfg.revLimit * 60.0 / kTwoPi);
    in.idleRpm = static_cast<float>(cfg.idleSpeed * 60.0 / kTwoPi);
    in.cylinders = cylinders_;
    in.throttle = static_cast<float>(car.throttle());
    in.load = static_cast<float>(std::clamp(car.engineTorque() / peakTorque_, 0.0, 1.0));
    in.shifting = car.shifting();
    in.limiter = car.throttle() > 0.5 && car.engineSpeed() >= cfg.revLimit - cfg.revLimitHysteresis;
    in.boost = boost;
    in.speed = static_cast<float>(std::abs(car.forwardSpeed()));
    in.brake = static_cast<float>(car.brake());
    in.absActivity = aids.absActive() ? 1.0f : 0.0f;

    // Per axle: the worse of the two wheels, only counting wheels with grip contact.
    float front = 0.0f;
    float rear = 0.0f;
    int airborne = 0;
    for (const vehicle::VehicleCorner& corner : car.corners()) {
        if (!corner.contact) {
            ++airborne;
            continue;
        }
        const float slip = normalisedSlip(corner.slipRatio, corner.slipAngle);
        float& axle = corner.front ? front : rear;
        axle = std::max(axle, slip);
    }
    // No lateral/longitudinal squeal at a crawl: slip angle is ill-defined below walking pace.
    const float crawl = std::clamp((in.speed - 1.0f) / 3.0f, 0.0f, 1.0f);
    in.frontSlip = front * crawl;
    in.rearSlip = rear * crawl;
    in.airborne = static_cast<float>(airborne) / 4.0f;
    in.kerb = surface == Surface::Kerb ? 1.0f : 0.0f;
    in.rough = surface == Surface::Grass ? 1.0f : 0.0f;
    synth_.setInput(in);

    // Impact: a sudden chassis velocity change that braking and gravity cannot
    // explain. A teleport (reset) moves the position by far more than the car
    // could travel, and is ignored.
    const physics::Vec3 velocity = car.linearVelocity();
    const physics::Vec3 position = car.position();
    impactCooldown_ = std::max(0.0, impactCooldown_ - frameDelta);
    if (havePrevious_) {
        const physics::Vec3 jump = position - previousPosition_;
        const double jumped = std::sqrt(jump.x * jump.x + jump.y * jump.y + jump.z * jump.z);
        const physics::Vec3 dv = velocity - previousVelocity_;
        const double change = std::sqrt(dv.x * dv.x + dv.y * dv.y + dv.z * dv.z);
        const double allowed = 2.5 + 12.0 * std::max(frameDelta, 0.0); // braking / bumps
        if (jumped < 20.0 + 80.0 * frameDelta && change > allowed && impactCooldown_ <= 0.0) {
            synth_.triggerImpact(static_cast<float>(std::clamp((change - allowed) / 10.0, 0.05, 1.0)));
            impactCooldown_ = 0.15;
        }
    }
    previousVelocity_ = velocity;
    previousPosition_ = position;
    havePrevious_ = true;
}

} // namespace sim::app::drive
