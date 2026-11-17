// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <string>

#include "session/CarLoader.hpp"
#include "session/CarSetup.hpp"
#include "session/SetupManager.hpp"
#include "vehicle/GroundQuery.hpp"
#include "vehicle/VehicleModel.hpp"
#include "vfs/VirtualFileSystem.hpp"

using namespace sim::app;
namespace vehicle = sim::vehicle;
namespace physics = sim::physics;
namespace fs = std::filesystem;

namespace {

CarSpec loadGt3() {
    sim::vfs::VirtualFileSystem vfs;
    REQUIRE(vfs.mount(fs::path(SIM_SOURCE_DIR) / "content" / "base"));
    CarLoadResult result = loadCars(vfs, [](std::string_view) { return std::string("base.core"); });
    for (CarSpec& car : result.cars) {
        if (car.id == "halvard_gt3") {
            return car;
        }
    }
    FAIL("halvard_gt3 not found");
    return {};
}

CarSetup with(const CarSpec& car, const char* key, double value) {
    CarSetup setup;
    setup.car = car.ref();
    const SetupParam* param = nullptr;
    for (const SetupParam& p : car.setupParams) {
        if (p.key == key) {
            param = &p;
        }
    }
    REQUIRE(param != nullptr);
    setup.set(*param, value);
    return setup;
}

const SetupParam& paramOf(const CarSpec& car, const char* key) {
    for (const SetupParam& p : car.setupParams) {
        if (p.key == key) {
            return p;
        }
    }
    FAIL("missing parameter");
    return car.setupParams.front();
}

fs::path tempRoot(const char* name) {
    const fs::path path = fs::temp_directory_path() / name;
    fs::remove_all(path);
    return path;
}

} // namespace

TEST_CASE("setup: every car declares limits that contain its own values") {
    const CarSpec car = loadGt3();
    REQUIRE(!car.setupParams.empty());
    for (const SetupParam& p : car.setupParams) {
        CHECK(p.min < p.max);
        CHECK(p.step > 0.0);
        CHECK(p.defaultValue >= p.min);
        CHECK(p.defaultValue <= p.max);
    }
}

TEST_CASE("setup: an empty setup leaves the car exactly as described") {
    const CarSpec car = loadGt3();
    const vehicle::VehicleSetup built = applyCarSetup(car.setup, car.setupParams, CarSetup{});
    CHECK(built.mass == car.setup.mass);
    CHECK(built.finalDrive == car.setup.finalDrive);
    CHECK(built.frontSpring.stiffness == car.setup.frontSpring.stiffness);
    CHECK(built.brakeBias.frontFraction == car.setup.brakeBias.frontFraction);
    CHECK(built.liftCoefficient == car.setup.liftCoefficient);
    CHECK(built.centreOfPressure.z == car.setup.centreOfPressure.z);
    CHECK_FALSE(built.separateRearTyre);
}

TEST_CASE("setup: more rear wing puts more downforce on the rear axle") {
    const CarSpec car = loadGt3();
    const SetupParam& wing = paramOf(car, "aero.rear_wing_angle");
    const vehicle::VehicleSetup low = applyCarSetup(car.setup, car.setupParams, with(car, wing.key.c_str(), wing.min));
    const vehicle::VehicleSetup high =
        applyCarSetup(car.setup, car.setupParams, with(car, wing.key.c_str(), wing.max));

    CHECK(high.liftCoefficient > low.liftCoefficient);
    CHECK(high.dragCoefficient > low.dragCoefficient);
    CHECK(aeroRearShare(high) > aeroRearShare(low));
    // The rear axle carries more downforce in absolute terms, too.
    const double rearLow = aeroRearShare(low) * low.liftCoefficient;
    const double rearHigh = aeroRearShare(high) * high.liftCoefficient;
    CHECK(rearHigh > rearLow);
    // The wing costs top speed.
    CHECK(computeSetupReadout(high).topSpeed <= computeSetupReadout(low).topSpeed);
}

TEST_CASE("setup: brake bias moves the braking torque between the axles") {
    const CarSpec car = loadGt3();
    const SetupParam& bias = paramOf(car, "brakes.brake_bias");

    auto frontShare = [&](double value) {
        const vehicle::VehicleSetup setup =
            applyCarSetup(car.setup, car.setupParams, with(car, bias.key.c_str(), value));
        physics::PhysicsWorld world;
        vehicle::FlatGroundQuery ground(0.0, 1.0);
        vehicle::VehicleModel& model = vehicle::VehicleModel::spawn(world, setup, ground);
        vehicle::VehicleInput input;
        input.brake = 1.0;
        model.setInput(input);
        for (int i = 0; i < 500; ++i) {
            model.step(world.fixedStep);
        }
        const double front = model.corner(0).brakeTorque + model.corner(1).brakeTorque;
        const double rear = model.corner(2).brakeTorque + model.corner(3).brakeTorque;
        return front / (front + rear);
    };
    const double forward = frontShare(bias.max);
    const double rearward = frontShare(bias.min);
    CHECK(forward > rearward + 0.2);
    CHECK(forward == doctest::Approx(bias.max).epsilon(0.02));
    CHECK(rearward == doctest::Approx(bias.min).epsilon(0.02));
}

TEST_CASE("setup: tyre pressure changes the carcass stiffness and the grip") {
    const CarSpec car = loadGt3();
    const SetupParam& front = paramOf(car, "tyres.pressure_front");
    const SetupParam& rear = paramOf(car, "tyres.pressure_rear");

    CHECK(tyreGripScale(kReferenceTyrePressure) == doctest::Approx(1.0));
    CHECK(tyreGripScale(front.max) < 1.0);
    CHECK(tyreGripScale(front.min) < 1.0);
    CHECK(tyreStiffnessScale(front.max) > tyreStiffnessScale(front.min));

    CarSetup setup;
    setup.values[front.key] = front.max;
    setup.values[rear.key] = rear.min;
    const vehicle::VehicleSetup built = applyCarSetup(car.setup, car.setupParams, setup);
    REQUIRE(built.separateRearTyre);
    CHECK(built.tyre.pKy1 > car.setup.tyre.pKy1);
    CHECK(built.tyreRear.pKy1 < car.setup.tyre.pKy1);

    // The model reacts: at a small slip angle the stiffer front tyre pushes harder.
    physics::PhysicsWorld world;
    vehicle::FlatGroundQuery ground(0.0, 1.0);
    vehicle::VehicleModel& model = vehicle::VehicleModel::spawn(world, built, ground);
    vehicle::TireState state;
    state.slipAngle = 0.02;
    state.normalLoad = 3500.0;
    state.frictionCoefficient = 1.0;
    const double frontForce = std::fabs(model.tyre().computeForces(state).lateral);
    const double rearForce = std::fabs(model.tyreRear().computeForces(state).lateral);
    CHECK(frontForce > rearForce);
}

TEST_CASE("setup: fuel adds mass, springs and ride height reach the vehicle") {
    const CarSpec car = loadGt3();
    const SetupParam& fuel = paramOf(car, "chassis.fuel_load");
    const vehicle::VehicleSetup heavy = applyCarSetup(car.setup, car.setupParams, with(car, fuel.key.c_str(), fuel.max));
    CHECK(heavy.mass > car.setup.mass);
    CHECK(heavy.principalInertia.y > car.setup.principalInertia.y);

    const SetupParam& spring = paramOf(car, "suspension.spring_stiffness_front");
    const vehicle::VehicleSetup stiff =
        applyCarSetup(car.setup, car.setupParams, with(car, spring.key.c_str(), spring.max));
    CHECK(stiff.frontSpring.stiffness > car.setup.frontSpring.stiffness);
    CHECK(computeSetupReadout(stiff).rollStiffnessFront > computeSetupReadout(car.setup).rollStiffnessFront);

    const SetupParam& ride = paramOf(car, "suspension.ride_height_offset");
    const vehicle::VehicleSetup tall =
        applyCarSetup(car.setup, car.setupParams, with(car, ride.key.c_str(), ride.max));
    CHECK(computeSetupReadout(tall).rideHeight > computeSetupReadout(car.setup).rideHeight);
}

TEST_CASE("setup: an anti-roll bar stiffens the roll of its axle") {
    const CarSpec car = loadGt3();
    const SetupParam& bar = paramOf(car, "suspension.anti_roll_front");

    auto frontCompressionSpread = [&](double value) {
        const vehicle::VehicleSetup setup =
            applyCarSetup(car.setup, car.setupParams, with(car, bar.key.c_str(), value));
        physics::PhysicsWorld world;
        vehicle::FlatGroundQuery ground(0.0, 1.0);
        vehicle::VehicleModel& model = vehicle::VehicleModel::spawn(world, setup, ground);
        vehicle::VehicleInput input;
        input.throttle = 0.6;
        model.setInput(input);
        for (int i = 0; i < 6000; ++i) {
            model.step(world.fixedStep);
        }
        input.steer = 0.5;
        model.setInput(input);
        double spread = 0.0;
        for (int i = 0; i < 2000; ++i) {
            model.step(world.fixedStep);
            spread = std::max(spread, std::fabs(model.corner(0).compression - model.corner(1).compression));
        }
        return spread;
    };
    CHECK(frontCompressionSpread(bar.max) < frontCompressionSpread(0.0));
}

TEST_CASE("setup: building the same setup twice drives identically") {
    const CarSpec car = loadGt3();
    CarSetup setup = with(car, "aero.rear_wing_angle", 0.3);
    setup.values["tyres.pressure_front"] = 200.0e3;

    auto run = [&]() {
        physics::PhysicsWorld world;
        vehicle::FlatGroundQuery ground(0.0, 1.0);
        vehicle::VehicleModel& model =
            vehicle::VehicleModel::spawn(world, applyCarSetup(car.setup, car.setupParams, setup), ground);
        vehicle::VehicleInput input;
        input.throttle = 1.0;
        input.steer = 0.2;
        model.setInput(input);
        for (int i = 0; i < 2000; ++i) {
            model.step(world.fixedStep);
        }
        return model.position();
    };
    const physics::Vec3 a = run();
    const physics::Vec3 b = run();
    CHECK(a.x == b.x);
    CHECK(a.z == b.z);
}

TEST_CASE("setup: presets differ from each other and stay inside the limits") {
    const CarSpec car = loadGt3();
    const std::vector<CarSetup> presets = builtinSetupPresets(car.setupParams, car.ref());
    REQUIRE(presets.size() == 3);
    CHECK(presets[1].values.empty()); // Balanced is the car's own setup
    for (const CarSetup& preset : presets) {
        for (const auto& [key, value] : preset.values) {
            const SetupParam& p = paramOf(car, key.c_str());
            CHECK(value >= p.min - 1e-9);
            CHECK(value <= p.max + 1e-9);
        }
    }
    const vehicle::VehicleSetup stable = applyCarSetup(car.setup, car.setupParams, presets[0]);
    const vehicle::VehicleSetup loose = applyCarSetup(car.setup, car.setupParams, presets[2]);
    CHECK(aeroRearShare(stable) > aeroRearShare(loose));
    CHECK(stable.brakeBias.frontFraction > loose.brakeBias.frontFraction);
}

TEST_CASE("setup: files round-trip through the user directory") {
    const CarSpec car = loadGt3();
    const fs::path root = tempRoot("sim_setup_test");

    SetupManager manager;
    manager.setDirectory(root);
    CarSetup setup = with(car, "brakes.brake_bias", 0.7);
    setup.values["tyres.pressure_rear"] = 170.0e3;
    manager.setActive(car, setup);

    std::string error;
    const std::string id = manager.saveActiveAs(car, "Wet Qualy!", error);
    CHECK(id == "wet-qualy");
    CHECK(error.empty());
    REQUIRE(manager.saved(car).size() == 1);
    CHECK(manager.saved(car)[0].values.at("brakes.brake_bias") == doctest::Approx(0.7));

    // A fresh manager (a restart) finds the tuning where it was left.
    SetupManager restarted;
    restarted.setDirectory(root);
    CHECK(restarted.active(car).values.at("tyres.pressure_rear") == doctest::Approx(170.0e3));
    CHECK(restarted.vehicleSetup(car).brakeBias.frontFraction == doctest::Approx(0.7));

    CHECK(restarted.removeSaved(car, "wet-qualy"));
    CHECK(restarted.saved(car).empty());
    fs::remove_all(root);
}

TEST_CASE("setup: bad files and out-of-range values are rejected or clamped") {
    std::string error;
    CHECK_FALSE(parseSetup("id = \"Bad Id\"\ncar = \"a/b\"\n", "t.toml", error));
    CHECK_FALSE(parseSetup("id = \"ok\"\n", "t.toml", error)); // no car
    CHECK_FALSE(parseSetup("id = \"ok\"\ncar = \"a/b\"\n[values]\nx = \"s\"\n", "t.toml", error));

    const CarSpec car = loadGt3();
    CarSetup wild;
    wild.values["brakes.brake_bias"] = 5.0;
    wild.values["no.such_key"] = 1.0;
    SetupManager manager;
    manager.setActive(car, wild);
    CHECK(manager.active(car).values.at("brakes.brake_bias") <= paramOf(car, "brakes.brake_bias").max);
    CHECK(manager.active(car).values.count("no.such_key") == 0);
}
