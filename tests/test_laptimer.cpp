// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include <doctest/doctest.h>

#include <cmath>
#include <functional>

#include "drive/GhostLap.hpp"
#include "drive/LapTimer.hpp"

using namespace sim::app::drive;

namespace {

// A loop of 260 m along +X: the start line at x = 0, sector gates at x = 100 and
// x = 200 and a checkpoint at x = 150 (so three sectors). The car wraps from
// x = 250 back to x = -10, so a lap is exactly 260 m of travel.
constexpr double kLoop = 260.0;
constexpr double kWrapAt = 250.0;
// 260 m in exactly six seconds.
constexpr double kSpeed = 260.0 / 6.0;

TimingGate gateAt(double x, bool sector) {
    TimingGate gate;
    gate.x = x;
    gate.dirX = 1.0;
    gate.dirZ = 0.0;
    gate.halfWidth = 8.0;
    gate.sector = sector;
    return gate;
}

LapTimer::Config course() {
    LapTimer::Config config;
    config.start = gateAt(0.0, true);
    config.gates = {gateAt(100.0, true), gateAt(150.0, false), gateAt(200.0, true)};
    config.minLapTime = 1.0;
    return config;
}

struct Car {
    double time = 0.0;
    double x = -4.0;
    double z = 0.0;
};

// Steps the car with Euler steps of `dt` until `until` seconds, feeding the
// timer every step. `speedAt(x)` is the speed at the lap position.
void drive(LapTimer& timer, Car& car, double until, double dt, const std::function<double(double)>& speedAt) {
    timer.update(car.time, car.x, car.z);
    while (car.time < until - 1e-12) {
        const double step = std::min(dt, until - car.time);
        car.x += speedAt(car.x) * step;
        car.time += step;
        if (car.x >= kWrapAt) {
            car.x -= kLoop;
        }
        timer.update(car.time, car.x, car.z);
    }
}

double constant(double speed, double) {
    return speed;
}

} // namespace

TEST_CASE("laptimer: the first crossing starts a lap, the next one finishes it") {
    LapTimer timer;
    timer.configure(course());
    Car car;
    drive(timer, car, 0.05, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK_FALSE(timer.lapRunning()); // still 2 m behind the line
    drive(timer, car, 1.0, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK(timer.lapRunning());
    CHECK(timer.completedLaps() == 0);
    CHECK(timer.lapNumber() == 1);
    drive(timer, car, 7.5, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK(timer.completedLaps() == 1);
    CHECK(timer.lapNumber() == 2);
    CHECK(timer.lastLap() == doctest::Approx(6.0).epsilon(1e-6));
    CHECK(timer.lastLapValid());
    CHECK(timer.bestLap() == doctest::Approx(6.0).epsilon(1e-6));
}

TEST_CASE("laptimer: the crossing time is interpolated inside the step") {
    // A 50 ms step at 40 m/s moves the car 2 m; the line sits 0.7 m past a step
    // boundary, so only interpolation can give the exact time.
    LapTimer::Config config = course();
    config.start = gateAt(0.7, true);
    LapTimer timer;
    timer.configure(config);
    timer.update(-0.05, -2.0, 0.0);
    timer.update(0.00, 0.0, 0.0);
    timer.update(0.05, 2.0, 0.0);
    REQUIRE(timer.lapRunning());
    // The car reached x = 0.7 at t = 0.0175 s, so the lap clock started there.
    CHECK(timer.currentLapTime(1.0175) == doctest::Approx(1.0).epsilon(1e-9));
}

TEST_CASE("laptimer: lap time does not depend on the step length") {
    for (const double dt : {0.001, 0.0137, 0.05, 0.1}) {
        LapTimer timer;
        timer.configure(course());
        Car car;
        drive(timer, car, 14.0, dt, [](double x) { return constant(kSpeed, x); });
        CHECK(timer.completedLaps() == 2);
        CHECK(timer.lastLap() == doctest::Approx(6.0).epsilon(1e-6));
    }
}

TEST_CASE("laptimer: a crossing outside the gate width does not count") {
    LapTimer timer;
    timer.configure(course());
    Car car;
    car.z = 20.0; // 20 m to the side of a 16 m wide line
    drive(timer, car, 1.0, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK_FALSE(timer.lapRunning());
    car = Car{};
    timer.reset();
    drive(timer, car, 1.0, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK(timer.lapRunning());
}

TEST_CASE("laptimer: driving backwards over the line does not start a lap") {
    LapTimer timer;
    timer.configure(course());
    Car car;
    car.x = 4.0;
    drive(timer, car, 0.2, 0.001, [](double x) { return constant(-kSpeed, x); });
    CHECK(car.x < 0.0);
    CHECK_FALSE(timer.lapRunning());
}

TEST_CASE("laptimer: sectors are timed and rated against the references") {
    LapTimer timer;
    timer.configure(course());
    REQUIRE(timer.sectorCount() == 3);
    Car car;
    // Lap 1 at kSpeed: sectors of 100 m, 100 m and 52 m.
    drive(timer, car, 4.0 / kSpeed + 6.0 + 0.02, 0.001, [](double x) { return constant(kSpeed, x); });
    REQUIRE(timer.completedLaps() == 1);
    CHECK(timer.sectors()[0].time == doctest::Approx(100.0 / kSpeed).epsilon(1e-4));
    CHECK(timer.sectors()[1].time == doctest::Approx(100.0 / kSpeed).epsilon(1e-4));
    CHECK(timer.sectors()[2].time == doctest::Approx(60.0 / kSpeed).epsilon(1e-4));
    // The first lap sets every sector: all purple.
    for (const LapTimer::Sector& sector : timer.sectors()) {
        CHECK(sector.rating == SectorRating::Purple);
    }

    // Lap 2: slower through sector 1 (30 m/s), faster through 2 (60 m/s), the
    // last one the same as before.
    const auto lapTwo = [](double x) { return x < 100.0 ? 30.0 : (x < 200.0 ? 60.0 : kSpeed); };
    // Run until the end of sector 2 (the gate at x = 200 is crossed).
    for (int i = 0; i < 20000 && timer.currentSector() < 2; ++i) {
        drive(timer, car, car.time + 0.01, 0.001, lapTwo);
    }
    REQUIRE(timer.currentSector() == 2);
    CHECK(timer.sectors()[0].rating == SectorRating::Yellow);
    CHECK(timer.sectors()[1].rating == SectorRating::Purple); // beats the best sector ever
    CHECK(timer.sectors()[1].time < 100.0 / kSpeed);

    // Lap 3: equals the best lap in sector 1 (42 m/s) but slower than the best
    // sector 2 of lap 2 (also slower than lap 1's sector 2 only if < 42): drive
    // sector 2 at 50 m/s: beats lap 1's sector 2 (green vs best lap) but not
    // lap 2's (the purple reference), so it rates green.
    for (int i = 0; i < 20000 && timer.completedLaps() < 2; ++i) {
        drive(timer, car, car.time + 0.01, 0.001, lapTwo);
    }
    REQUIRE(timer.completedLaps() == 2);
    const auto lapThree = [](double x) { return x < 100.0 ? kSpeed : (x < 200.0 ? 50.0 : kSpeed); };
    for (int i = 0; i < 20000 && timer.currentSector() < 2; ++i) {
        drive(timer, car, car.time + 0.01, 0.001, lapThree);
    }
    REQUIRE(timer.currentSector() == 2);
    // Lap 1 is still the best lap (6.0 s), so "green" means faster than its
    // sector 2 (2.381 s): 2.0 s is faster than that but slower than lap 2's 1.667.
    CHECK(timer.sectors()[1].time == doctest::Approx(2.0).epsilon(1e-3));
    CHECK(timer.sectors()[1].rating == SectorRating::Green);
}

TEST_CASE("laptimer: the delta follows the best lap at every gate") {
    LapTimer timer;
    timer.configure(course());
    Car car;
    // Lap 1 at kSpeed sets the best lap.
    for (int i = 0; i < 20000 && timer.completedLaps() < 1; ++i) {
        drive(timer, car, car.time + 0.01, 0.001, [](double x) { return constant(kSpeed, x); });
    }
    REQUIRE(timer.completedLaps() == 1);
    // No best lap existed before the first one: nothing to compare with.
    CHECK_FALSE(timer.hasDelta());
    // Lap 2 at 84 m/s: at the first gate it is (100/kSpeed - 100/84) s ahead.
    for (int i = 0; i < 20000 && timer.lastSectorIndex() != 0; ++i) {
        drive(timer, car, car.time + 0.01, 0.001, [](double x) { return constant(84.0, x); });
    }
    // The checkpoint at x = 150 updates it again.
    REQUIRE(timer.hasDelta());
    CHECK(timer.delta() == doctest::Approx(-(100.0 / kSpeed - 100.0 / 84.0)).epsilon(1e-2));
}

TEST_CASE("laptimer: an invalid lap does not set a best lap") {
    LapTimer timer;
    timer.configure(course());
    Car car;
    drive(timer, car, 1.0, 0.001, [](double x) { return constant(kSpeed, x); });
    REQUIRE(timer.lapRunning());
    timer.invalidate();
    CHECK_FALSE(timer.lapValid());
    drive(timer, car, 7.5, 0.001, [](double x) { return constant(kSpeed, x); });
    REQUIRE(timer.completedLaps() == 1);
    CHECK_FALSE(timer.lastLapValid());
    CHECK(timer.lastLap() == doctest::Approx(6.0).epsilon(1e-6));
    CHECK_FALSE(timer.records().hasBest());
    // The next lap starts valid again, and now counts.
    CHECK(timer.lapValid());
    drive(timer, car, 14.0, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK(timer.records().hasBest());
}

TEST_CASE("laptimer: invalidating outside a lap does nothing") {
    LapTimer timer;
    timer.configure(course());
    timer.invalidate();
    CHECK(timer.lapValid());
}

TEST_CASE("laptimer: skipping a gate restarts the lap instead of counting it") {
    LapTimer timer;
    timer.configure(course());
    Car car;
    drive(timer, car, 1.0, 0.001, [](double x) { return constant(kSpeed, x); });
    REQUIRE(timer.lapRunning());
    // Teleported behind the line before gate 1 and over it again.
    car.x = -3.0;
    drive(timer, car, car.time + 0.5, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK(timer.completedLaps() == 0);
    CHECK(timer.lapRunning());
}

TEST_CASE("laptimer: a lap shorter than the minimum is not a lap") {
    LapTimer::Config config = course();
    config.minLapTime = 60.0;
    LapTimer timer;
    timer.configure(config);
    Car car;
    drive(timer, car, 7.5, 0.001, [](double x) { return constant(kSpeed, x); });
    CHECK(timer.completedLaps() == 1);
    CHECK_FALSE(timer.lastLapValid());
    CHECK_FALSE(timer.records().hasBest());
}

TEST_CASE("laptimer: reset clears the lap but keeps the records") {
    LapTimer timer;
    timer.configure(course());
    Car car;
    drive(timer, car, 7.5, 0.001, [](double x) { return constant(kSpeed, x); });
    REQUIRE(timer.records().hasBest());
    const double best = timer.bestLap();
    timer.reset();
    CHECK_FALSE(timer.lapRunning());
    CHECK(timer.completedLaps() == 0);
    CHECK(timer.lastLap() == 0.0);
    CHECK(timer.bestLap() == best);
}

TEST_CASE("laptimer: records round-trip through text and reject garbage") {
    LapRecords records;
    records.bestLap = 83.123456;
    records.bestLapSplits = {20.5, 41.25, 60.0};
    records.bestSectors = {20.5, 19.0, 22.5};
    LapRecords back;
    REQUIRE(LapRecords::parse(records.serialize(), back));
    CHECK(back.bestLap == doctest::Approx(records.bestLap));
    CHECK(back.bestLapSplits.size() == 3);
    CHECK(back.bestSectors[2] == doctest::Approx(22.5));

    LapRecords bad;
    CHECK_FALSE(LapRecords::parse("hello", bad));
    CHECK_FALSE(LapRecords::parse("laprecords 1\nbest_lap nope\n", bad));
    CHECK_FALSE(LapRecords::parse("laprecords 1\nbest_splits 1 -2\n", bad));
    CHECK_FALSE(bad.hasBest());
}

TEST_CASE("laptimer: records from another course shape are trimmed") {
    LapRecords records;
    records.bestLap = 80.0;
    records.bestLapSplits = {1.0, 2.0}; // the course has three gates
    records.bestSectors = {1.0, 2.0};   // and three sectors
    LapTimer timer;
    timer.configure(course());
    timer.setRecords(records);
    CHECK(timer.bestLap() == 80.0);
    CHECK(timer.records().bestLapSplits.empty());
    CHECK(timer.records().bestSectors.empty());
}

TEST_CASE("laptimer: time formatting") {
    CHECK(formatLapTime(0.0) == "--:--.---");
    CHECK(formatLapTime(83.4567) == "1:23.457");
    CHECK(formatLapTime(59.9996) == "1:00.000");
    CHECK(formatDelta(0.1234) == "+0.123");
    CHECK(formatDelta(-1.5) == "-1.500");
}

TEST_CASE("GhostLap replays the kept lap by lap time") {
    sim::app::drive::GhostLap ghost;
    sim::app::drive::GhostLap::Pose pose;
    CHECK_FALSE(ghost.sample(0.0, pose));
    for (int step = 0; step <= 1000; ++step) {
        const double time = step * 0.001;
        pose.position.x = static_cast<float>(10.0 * time);
        ghost.record(time, pose);
    }
    ghost.keep();
    REQUIRE(ghost.sample(0.5, pose));
    CHECK(pose.position.x == doctest::Approx(5.0f).epsilon(0.02));
    CHECK_FALSE(ghost.sample(2.0, pose)); // past the end of the lap
    CHECK_FALSE(ghost.sample(-1.0, pose));
}
