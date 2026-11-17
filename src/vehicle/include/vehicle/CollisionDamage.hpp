// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

// Collision damage bookkeeping for a car. The model reads the contact impulses
// the physics world resolved for the chassis each fixed step, converts them to
// the kinetic energy the impact dissipated, and records it per body zone. It is
// telemetry first (a HUD damage diagram, crash audio and a replay marker can all
// read `CollisionDamage::state()`), with a deliberately mild mechanical effect:
// a hard hit can leave the steering slightly out of line and cost some
// downforce. Nothing here feeds back into the contact solve, and a car that
// never touches anything keeps `effects()` at exactly the identity, so scenarios
// without walls are bit-for-bit unchanged.
//
// SI units. Zones follow the vehicle frame (-Z forward, +X right).

#include <array>
#include <cstddef>

#include "physics/PhysicsTypes.hpp"
#include "physics/PhysicsWorld.hpp"
#include "physics/RigidBody.hpp"

namespace sim::vehicle {

using physics::Quat;
using physics::Real;
using physics::Vec3;

enum class DamageZone : int {
    Front = 0,
    Rear = 1,
    Left = 2,
    Right = 3,
};

inline constexpr std::size_t kDamageZoneCount = 4;

// The small public struct the HUD and audio read.
struct DamageState {
    // Cumulative energy dissipated by impacts in each zone, J.
    std::array<Real, kDamageZoneCount> energy{};
    // Cumulative damage per zone in [0, 1) (1 - exp(-energy / reference)).
    std::array<Real, kDamageZoneCount> severity{};
    Real totalEnergy = 0.0; // J, all zones
    int impactCount = 0;    // distinct impacts since the last reset

    // The most recent impact (valid when `impactCount > 0`).
    DamageZone lastZone = DamageZone::Front;
    Real lastEnergy = 0.0;    // J dissipated by that impact
    Real lastSpeed = 0.0;     // closing speed along the contact normal, m/s
    Vec3 lastDirection{0.0};  // unit, chassis frame: from the centre towards where it was hit
    double lastTime = -1.0;   // world time of that impact, s
    Real peakEnergy = 0.0;    // largest single impact so far, J
};

// The mild mechanical consequences of the damage so far.
struct DamageEffects {
    Real steerBias = 0.0;       // rad added to the steering angle (+ = left)
    Real downforceScale = 1.0;  // multiplies the aerodynamic lift coefficient
    Real dragScale = 1.0;       // multiplies the drag coefficient
};

class CollisionDamage {
public:
    // Energy at which a zone reaches ~63 % severity (about a 10 m/s wall hit
    // for a 1250 kg car).
    static constexpr Real kReferenceEnergy = 60000.0;
    // Per-step energies below this are resting contact, not an impact.
    static constexpr Real kImpactThreshold = 50.0;
    // Impacts closer than this in time are one impact (a car rattling along a wall).
    static constexpr double kImpactSeparation = 0.25;

    void reset();

    // Call once after each world step. `preVelocity`/`preAngular` are the
    // chassis velocities from before that step, `mass` its mass and
    // `chassisIndex` its body index in the world. The world must have
    // `recordContactReports` set.
    void accumulate(const physics::PhysicsWorld& world, std::size_t chassisIndex, const Vec3& preVelocity,
                    const Vec3& preAngular, const Vec3& prePosition, Real mass);

    const DamageState& state() const { return state_; }
    const DamageEffects& effects() const { return effects_; }

private:
    void updateEffects();

    DamageState state_{};
    DamageEffects effects_{};
};

} // namespace sim::vehicle
