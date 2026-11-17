// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

// Car setups: the values a player tunes in the garage (tyre pressures, springs,
// anti-roll bars, dampers, brake bias, differential, final drive, wing angle,
// fuel load), the limits each car declares for them, and how a setup turns into
// the `vehicle::VehicleSetup` the physics spawns.
//
// A setup is *data applied at build time*: applyCarSetup() returns a new
// VehicleSetup and the physics never reads the setup afterwards, so the fixed
// step stays allocation-free and deterministic. All stored values are SI (Pa, N/m,
// rad, kg, fractions); `displayScale`/`displayUnit` only change what the UI shows.
//
// On disk a setup is `setups/<car-mod>/<car>/<setup>.toml` (docs/MOD_FORMAT.md
// section 5.5, docs/schemas/setup.schema.json): `id`, `name`, `car` and a
// `[values]` table of dotted keys.

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <toml++/toml.hpp>

#include "vehicle/VehicleModel.hpp"

namespace sim::app {

// One tunable value of a car and the limits the car allows for it.
struct SetupParam {
    std::string key;   // dotted, e.g. "suspension.spring_stiffness_front"
    std::string label; // "Front spring rate"
    std::string group; // "Tyres", "Suspension", ...
    double min = 0.0;
    double max = 1.0;
    double step = 0.01;
    double defaultValue = 0.0; // the car's own value (what reset-to-default restores)
    double displayScale = 1.0; // shown = stored * displayScale
    std::string displayUnit;
    int decimals = 0;

    double clamp(double value) const;
    // Snaps to the nearest step from `min`, then clamps.
    double snap(double value) const;
};

// A named configuration of one car. Missing keys mean "the car's default".
struct CarSetup {
    std::string id = "current";
    std::string name = "Current";
    std::string car; // content reference of the car it is for
    std::map<std::string, double> values;

    double value(const SetupParam& param) const;
    void set(const SetupParam& param, double stored) { values[param.key] = param.snap(stored); }
    void reset(const SetupParam& param) { values.erase(param.key); }
};

// The parameter list of a car: the built-in tuning set derived from its base
// vehicle values, with any `[setup.<group>.<name>]` limits of its descriptor
// (`min`, `max`, `step`, `default`) applied on top. Unknown keys and incoherent
// limits are reported in `errors` (prefixed with `source`).
std::vector<SetupParam> makeSetupParams(const vehicle::VehicleSetup& base, const toml::table& descriptor,
                                        std::string_view source, std::vector<std::string>& errors);

// The parameters with no descriptor overrides.
std::vector<SetupParam> makeSetupParams(const vehicle::VehicleSetup& base);

// Tyre pressure model: the grip of a tyre peaks near its reference pressure and
// falls on both sides (a flat tyre and an over-inflated one both lose contact
// patch), while the carcass stiffens with pressure (sharper response).
constexpr double kReferenceTyrePressure = 180.0e3; // Pa
double tyreGripScale(double pressurePa);
double tyreStiffnessScale(double pressurePa);

// Builds the vehicle the physics spawns: `base` with the setup applied. Values
// are clamped to the parameter limits. With an empty setup the result equals
// `base` exactly.
vehicle::VehicleSetup applyCarSetup(const vehicle::VehicleSetup& base, const std::vector<SetupParam>& params,
                                    const CarSetup& setup);

// The three shipped starting points, expressed relative to the car's limits so
// they suit any car: Stable (understeer, planted rear), Balanced (the car's own
// values), Loose (rotates easily, free rear).
std::vector<CarSetup> builtinSetupPresets(const std::vector<SetupParam>& params, const std::string& carRef);

// Quantities derived from a (built) vehicle setup, shown live in the garage.
struct SetupReadout {
    double frontWeightFraction = 0.0;  // static, 0..1
    double rollStiffnessFront = 0.0;   // N*m/rad, springs plus anti-roll bar
    double rollStiffnessRear = 0.0;    // N*m/rad
    double rollStiffnessFrontShare = 0.0;
    double rideHeight = 0.0;           // m, centre of mass above the ground at rest
    double downforce200 = 0.0;         // N at 200 km/h
    double downforceRearShare200 = 0.0; // fraction of that downforce on the rear axle
    double dragForce200 = 0.0;         // N at 200 km/h
    double brakeFrontFraction = 0.0;
    double topSpeed = 0.0;             // m/s, power against drag, best gear
    double massKg = 0.0;
};
SetupReadout computeSetupReadout(const vehicle::VehicleSetup& setup);

// Rear share of the aerodynamic downforce, from the centre of pressure.
double aeroRearShare(const vehicle::VehicleSetup& setup);

// --- Persistence -----------------------------------------------------------

// `<root>/<car-mod>/<car>` for a content reference (`_` when it has no mod).
std::filesystem::path setupDirectory(const std::filesystem::path& root, const std::string& carRef);

// Serialises to the on-disk TOML text.
std::string serializeSetup(const CarSetup& setup);
// Parses a setup file. Unknown keys are ignored (forward compatibility);
// non-numeric values or a bad id are errors.
std::optional<CarSetup> parseSetup(std::string_view text, std::string_view source, std::string& error);

bool saveSetup(const std::filesystem::path& root, const CarSetup& setup, std::string& error);
// Every setup saved for the car, sorted by id. Unreadable files are skipped.
std::vector<CarSetup> listSavedSetups(const std::filesystem::path& root, const std::string& carRef);
bool deleteSavedSetup(const std::filesystem::path& root, const std::string& carRef, const std::string& id);

// A lower-case slug for a free-text setup name ("Wet qualy!" -> "wet-qualy").
std::string slugifySetupName(std::string_view name);

} // namespace sim::app
