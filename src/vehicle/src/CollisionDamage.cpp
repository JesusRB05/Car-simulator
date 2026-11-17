// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "vehicle/CollisionDamage.hpp"

#include <algorithm>
#include <cmath>

namespace sim::vehicle {
namespace {

constexpr Real kMaxSteerBias = 0.03;     // rad, about 1.7 degrees of toe
constexpr Real kMaxDownforceLoss = 0.30; // fraction of the lift coefficient
constexpr Real kMaxDragGain = 0.12;      // fraction of the drag coefficient

// The zone a chassis-frame offset from the centre falls in, judged against the
// chassis half extents so a long, narrow car still counts a front-corner hit as
// a front hit.
DamageZone zoneOf(const Vec3& local, const Vec3& half) {
    const Real along = std::abs(local.z) / std::max(half.z, 1e-6);
    const Real across = std::abs(local.x) / std::max(half.x, 1e-6);
    if (along >= across) {
        return local.z < 0.0 ? DamageZone::Front : DamageZone::Rear; // -Z is forward
    }
    return local.x < 0.0 ? DamageZone::Left : DamageZone::Right; // +X is right
}

} // namespace

void CollisionDamage::reset() {
    state_ = DamageState{};
    effects_ = DamageEffects{};
}

void CollisionDamage::accumulate(const physics::PhysicsWorld& world, std::size_t chassisIndex,
                                 const Vec3& preVelocity, const Vec3& preAngular, const Vec3& prePosition,
                                 Real mass) {
    const std::vector<physics::ContactReport>& reports = world.contactReports();
    if (reports.empty() || mass <= 0.0) {
        return;
    }
    const physics::RigidBody& chassis = world.body(chassisIndex);

    for (const physics::ContactReport& report : reports) {
        const bool chassisIsA = report.bodyA == chassisIndex;
        if (!chassisIsA && report.bodyB != chassisIndex) {
            continue;
        }
        const Real impulse = report.normalImpulse;
        if (impulse <= 0.0) {
            continue;
        }
        // Closing speed at the contact point along the normal (A -> B), before
        // the step. The contact resolved it to a (smaller) separating speed; the
        // impulse is what did it, so the energy lost is J*vIn - J^2/(2m).
        const Vec3 velocity = preVelocity + glm::cross(preAngular, report.point - prePosition);
        const Real along = glm::dot(velocity, report.normal);
        const Real closing = std::max(0.0, chassisIsA ? along : -along);
        const Real energy = std::max(0.0, impulse * closing - impulse * impulse / (2.0 * mass));
        if (energy < kImpactThreshold) {
            continue;
        }

        const Vec3 local = chassis.worldToLocalPoint(report.point);
        const DamageZone zone = zoneOf(local, chassis.shape.halfExtents);
        const std::size_t index = static_cast<std::size_t>(zone);
        state_.energy[index] += energy;
        state_.totalEnergy += energy;
        state_.severity[index] = 1.0 - std::exp(-state_.energy[index] / kReferenceEnergy);

        const bool newImpact = state_.impactCount == 0 || world.time() - state_.lastTime > kImpactSeparation;
        if (newImpact) {
            ++state_.impactCount;
            state_.lastEnergy = 0.0;
            state_.lastSpeed = 0.0;
        }
        state_.lastEnergy += energy;
        state_.lastSpeed = std::max(state_.lastSpeed, closing);
        state_.lastZone = zone;
        const Real length = glm::length(local);
        state_.lastDirection = length > 1e-9 ? local / length : Vec3(0.0, 0.0, -1.0);
        state_.lastTime = world.time();
        state_.peakEnergy = std::max(state_.peakEnergy, state_.lastEnergy);
    }
    updateEffects();
}

void CollisionDamage::updateEffects() {
    const Real front = state_.severity[static_cast<std::size_t>(DamageZone::Front)];
    const Real rear = state_.severity[static_cast<std::size_t>(DamageZone::Rear)];
    const Real left = state_.severity[static_cast<std::size_t>(DamageZone::Left)];
    const Real right = state_.severity[static_cast<std::size_t>(DamageZone::Right)];

    // A bent steering arm pulls the car toward the side that took the beating;
    // a front hit on the nose adds a little scatter in whichever side was worse.
    effects_.steerBias = kMaxSteerBias * (left - right);
    // The splitter and wing are in the nose and the tail.
    effects_.downforceScale = 1.0 - kMaxDownforceLoss * std::min(1.0, front + 0.5 * rear);
    effects_.dragScale = 1.0 + kMaxDragGain * std::min(1.0, std::max(front, rear) + 0.5 * (left + right));
}

} // namespace sim::vehicle
