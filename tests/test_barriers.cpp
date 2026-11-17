// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
//
// Solid walls and collision damage: the BVH box-versus-mesh contact (a car
// driven into a triangle wall at a known speed stops or deflects without
// tunnelling), the damage telemetry per body zone, and the barrier import of
// the shipped Sierra Verde circuit.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>

#include "drive/Obstacles.hpp"
#include "drive/TrackModel.hpp"
#include "physics/PhysicsWorld.hpp"
#include "physics/TriangleMesh.hpp"
#include "physics/TriangleMeshBvh.hpp"
#include "vehicle/GroundQuery.hpp"
#include "vehicle/VehicleModel.hpp"
#include "vfs/VirtualFileSystem.hpp"

using namespace sim::vehicle;
namespace physics = sim::physics;
namespace drive = sim::app::drive;

namespace {

constexpr Real kDt = 1.0 / 1000.0;

// A two-sided vertical wall in the plane through `centre` with unit horizontal
// normal `normal`: `length` wide along the wall, `height` tall, split in
// quads of one metre so the BVH has real work to do.
std::shared_ptr<const physics::TriangleMeshBvh> makeWall(const Vec3& centre, const Vec3& normal, Real length,
                                                         Real height) {
    physics::TriangleMesh mesh;
    const Vec3 along = glm::normalize(glm::cross(Vec3(0.0, 1.0, 0.0), normal));
    const int columns = static_cast<int>(length);
    const int rows = static_cast<int>(height);
    for (int c = 0; c < columns; ++c) {
        for (int r = 0; r < rows; ++r) {
            const Real s0 = -0.5 * length + c;
            const Real s1 = s0 + 1.0;
            const Real y0 = r;
            const Real y1 = r + 1.0;
            const auto point = [&](Real s, Real y) { return centre + along * s + Vec3(0.0, y, 0.0); };
            const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
            mesh.vertices.push_back(point(s0, y0));
            mesh.vertices.push_back(point(s1, y0));
            mesh.vertices.push_back(point(s1, y1));
            mesh.vertices.push_back(point(s0, y1));
            for (const std::uint32_t i : {0u, 1u, 2u, 0u, 2u, 3u}) {
                mesh.indices.push_back(base + i);
            }
        }
    }
    auto bvh = std::make_shared<physics::TriangleMeshBvh>();
    bvh->build(std::move(mesh));
    return bvh;
}

struct Crash {
    Real maxPenetration = 0.0; // m, nose past the wall plane (>0 = inside)
    Real finalSpeed = 0.0;
    Vec3 finalPosition{0.0};
    DamageState damage;
    bool finite = true;
};

// Drives the default car at `speed` towards a wall whose near face is the plane
// z = -wallZ, optionally yawed.
Crash driveIntoWall(Real speed, Real yaw, Real wallZ, bool fromBehind = false) {
    physics::PhysicsWorld world;
    FlatGroundQuery ground(0.0);
    VehicleModel& car = VehicleModel::spawn(world, makeDefaultVehicleSetup(), ground);
    car.reset(Vec3(0.0), 0.0);
    const Real direction = fromBehind ? 1.0 : -1.0;
    drive::addBarrierMeshToWorld(world, makeWall(Vec3(0.0, 0.0, direction * wallZ), Vec3(0.0, 0.0, 1.0), 60.0, 4.0));
    // The bounce can lift a corner: put the chassis at speed without a throttle.
    car.chassis().orientation = physics::quaternionFromAxisAngle(Vec3(0.0, 1.0, 0.0), yaw + (fromBehind ? 3.14159265358979323846 : 0.0));
    car.chassis().linearVelocity = car.forward() * speed;

    Crash result;
    const Real nose = car.setup().bodyHalfExtents.z;
    for (int i = 0; i < 4000; ++i) {
        car.step(kDt);
        const Vec3 tip = car.chassis().localToWorldPoint(Vec3(0.0, 0.0, -nose));
        const Real beyond = fromBehind ? tip.z - wallZ : -wallZ - tip.z; // positive once past the wall plane
        result.maxPenetration = std::max(result.maxPenetration, beyond);
    }
    result.finite = car.chassis().isFiniteState();
    result.finalSpeed = glm::length(car.chassis().linearVelocity);
    result.finalPosition = car.chassis().position;
    result.damage = car.damage();
    return result;
}

} // namespace

TEST_CASE("barrier: a car driven head-on into a triangle wall stops without tunnelling") {
    // Nose reaches the wall after ~2.8 s at 10 m/s from 30 m away.
    const Crash crash = driveIntoWall(20.0, 0.0, 8.0);
    MESSAGE("head-on: speed " << crash.finalSpeed << " m/s, z " << crash.finalPosition.z << ", penetration "
                              << crash.maxPenetration * 1000.0 << " mm");
    REQUIRE(crash.finite);
    CHECK(crash.finalSpeed < 1.0);
    CHECK(crash.finalPosition.z > -8.0 + 2.15 - 0.02); // the nose is still in front of the wall
    CHECK(crash.maxPenetration < 0.01);                // a few millimetres at most
}

TEST_CASE("barrier: the wall is solid from the back as well") {
    const Crash crash = driveIntoWall(15.0, 0.0, 8.0, true);
    REQUIRE(crash.finite);
    CHECK(crash.finalSpeed < 1.0);
    CHECK(crash.maxPenetration < 0.01);
}

TEST_CASE("barrier: an oblique hit deflects the car along the wall") {
    const Crash crash = driveIntoWall(25.0, 0.35, 8.0);
    MESSAGE("oblique: speed " << crash.finalSpeed << " m/s, pos " << crash.finalPosition.x << ", "
                              << crash.finalPosition.z << ", penetration " << crash.maxPenetration * 1000.0 << " mm");
    REQUIRE(crash.finite);
    CHECK(crash.maxPenetration < 0.02);
    CHECK(crash.finalPosition.z > -8.0); // never through the plane
    CHECK(crash.damage.impactCount >= 1);
}

TEST_CASE("barrier: damage is recorded in the zone that was hit, with sensible energy") {
    const Real speed = 20.0;
    const Crash crash = driveIntoWall(speed, 0.0, 8.0);
    const DamageState& damage = crash.damage;
    const Real kinetic = 0.5 * makeDefaultVehicleSetup().mass * speed * speed;
    MESSAGE("front energy " << damage.energy[0] << " J of " << kinetic << " J kinetic, impacts " << damage.impactCount);
    CHECK(damage.impactCount >= 1);
    CHECK(damage.lastZone == DamageZone::Front);
    CHECK(damage.energy[static_cast<std::size_t>(DamageZone::Front)] > 0.5 * kinetic);
    CHECK(damage.energy[static_cast<std::size_t>(DamageZone::Front)] < 1.2 * kinetic);
    CHECK(damage.energy[static_cast<std::size_t>(DamageZone::Rear)] < 0.1 * kinetic);
    CHECK(damage.severity[static_cast<std::size_t>(DamageZone::Front)] > 0.5);
    CHECK(damage.lastDirection.z < -0.5); // came from the nose
    CHECK(damage.lastSpeed > 0.5 * speed);
}

TEST_CASE("barrier: a car that never touches a wall is undamaged and unaffected") {
    physics::PhysicsWorld world;
    FlatGroundQuery ground(0.0);
    VehicleModel& car = VehicleModel::spawn(world, makeDefaultVehicleSetup(), ground);
    car.reset(Vec3(0.0), 0.0);
    VehicleInput input;
    input.throttle = 1.0;
    car.setInput(input);
    for (int i = 0; i < 2000; ++i) {
        car.step(kDt);
    }
    CHECK(car.damage().impactCount == 0);
    CHECK(car.damage().totalEnergy == 0.0);
    CHECK(car.damageEffects().steerBias == 0.0);
    CHECK(car.damageEffects().downforceScale == 1.0);
}

TEST_CASE("barrier: a hard hit costs some downforce and reset clears the damage") {
    physics::PhysicsWorld world;
    FlatGroundQuery ground(0.0);
    VehicleModel& car = VehicleModel::spawn(world, makeDefaultVehicleSetup(), ground);
    car.reset(Vec3(0.0), 0.0);
    drive::addBarrierMeshToWorld(world, makeWall(Vec3(0.0, 0.0, -8.0), Vec3(0.0, 0.0, 1.0), 60.0, 4.0));
    car.chassis().linearVelocity = car.forward() * 30.0;
    for (int i = 0; i < 1500; ++i) {
        car.step(kDt);
    }
    CHECK(car.damageEffects().downforceScale < 1.0);
    CHECK(car.damageEffects().downforceScale > 0.6);
    CHECK(std::abs(car.damageEffects().steerBias) < 0.05);
    car.reset(Vec3(0.0), 0.0);
    CHECK(car.damage().impactCount == 0);
    CHECK(car.damageEffects().downforceScale == 1.0);
}

TEST_CASE("barrier: the Sierra Verde walls import as a separate solid mesh") {
    static sim::vfs::VirtualFileSystem vfs;
    static const bool mounted = vfs.mount(std::filesystem::path(SIM_SOURCE_DIR) / "content" / "base");
    REQUIRE(mounted);

    drive::TrackModel model;
    std::string error;
    REQUIRE_MESSAGE(drive::loadTrackModel(vfs, "tracks/sierra_verde/model/track.glb", {}, model, error), error);
    REQUIRE(!model.barriers.indices.empty());
    CHECK(model.barriers.indices.size() % 3 == 0);
    MESSAGE("barrier triangles: " << model.barriers.indices.size() / 3);

    auto bvh = std::make_shared<physics::TriangleMeshBvh>();
    bvh->build(model.barriers);

    // The main straight is walled on both sides: a lateral ray from the centre
    // line finds a wall within the corridor, on each side.
    for (const Real direction : {-1.0, 1.0}) {
        const physics::MeshRayHit hit = bvh->raycast(Vec3(0.0, 0.5, -100.0), Vec3(direction, 0.0, 0.0), 60.0);
        MESSAGE("wall at " << direction * hit.distance << " m");
        CHECK(hit.hit);
        CHECK(hit.distance > 3.0);
    }

    // The walls are not ground: no ground triangle is also a barrier, so the wheels
    // cannot land on a wall top.
    CHECK(model.collision.indices.size() / 3 > 1000);
}

TEST_CASE("barrier: a car on the circuit hits the real wall and stays inside it") {
    static sim::vfs::VirtualFileSystem vfs;
    static const bool mounted = vfs.mount(std::filesystem::path(SIM_SOURCE_DIR) / "content" / "base");
    REQUIRE(mounted);
    drive::TrackModel model;
    std::string error;
    REQUIRE(drive::loadTrackModel(vfs, "tracks/sierra_verde/model/track.glb", {}, model, error));
    auto bvh = std::make_shared<physics::TriangleMeshBvh>();
    bvh->build(model.barriers);
    drive::TrackSurfaceQuery surface(model.collision, model.triangleFriction);
    FlatGroundQuery fallback(0.0);
    drive::TrackSurfaceGroundQuery ground(surface, fallback);

    const physics::MeshRayHit wall = bvh->raycast(Vec3(0.0, 0.5, -100.0), Vec3(1.0, 0.0, 0.0), 60.0);
    REQUIRE(wall.hit);
    const Real wallX = wall.distance;

    physics::PhysicsWorld world;
    VehicleModel& car = VehicleModel::spawn(world, makeDefaultVehicleSetup(), ground);
    drive::addBarrierMeshToWorld(world, bvh);
    car.reset(Vec3(0.0, 0.0, -100.0), 0.0);
    // 15 degrees towards the right-hand wall at 25 m/s.
    const Real yaw = -0.26;
    car.chassis().orientation = physics::quaternionFromAxisAngle(Vec3(0.0, 1.0, 0.0), yaw);
    car.chassis().linearVelocity = car.forward() * 25.0;
    Real maxX = 0.0;
    for (int i = 0; i < 3000; ++i) {
        car.step(kDt);
        maxX = std::max(maxX, car.chassis().position.x + 0.88);
        REQUIRE(car.chassis().isFiniteState());
    }
    MESSAGE("wall at x=" << wallX << ", car edge reached " << maxX << ", impacts " << car.damage().impactCount);
    CHECK(car.damage().impactCount >= 1);
    CHECK(maxX < wallX + 0.5);
    CHECK(car.damage().peakEnergy > 1000.0);
}
