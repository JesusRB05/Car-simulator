// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "session/CarSetup.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

#include "session/ContentToml.hpp"

namespace sim::app {
namespace {

namespace vehicle = sim::vehicle;
using vehicle::Real;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

// Wing model: the rear wing adds `kWingLiftPerRad` of Cl and `kWingDragPerRad`
// of Cd per radian away from the car's reference angle, acting behind the rear
// axle. The reference angle is the car's own aero (its car.toml lift/drag).
constexpr double kWingLiftPerRad = 3.4;  // ~0.06 Cl per degree
constexpr double kWingDragPerRad = 0.69; // ~0.012 Cd per degree
constexpr double kWingOverhang = 0.4;    // m behind the rear axle
constexpr double kMinWingLift = 0.0;
constexpr double kMinDrag = 0.05;

constexpr double kTyreGripCurvature = 0.8;
constexpr double kTyreStiffnessSlope = 0.8;

constexpr const char* kPressureFront = "tyres.pressure_front";
constexpr const char* kPressureRear = "tyres.pressure_rear";
constexpr const char* kSpringFront = "suspension.spring_stiffness_front";
constexpr const char* kSpringRear = "suspension.spring_stiffness_rear";
constexpr const char* kRideHeight = "suspension.ride_height_offset";
constexpr const char* kArbFront = "suspension.anti_roll_front";
constexpr const char* kArbRear = "suspension.anti_roll_rear";
constexpr const char* kDamperBump = "suspension.damper_bump";
constexpr const char* kDamperRebound = "suspension.damper_rebound";
constexpr const char* kBrakeBias = "brakes.brake_bias";
constexpr const char* kFinalDrive = "drivetrain.final_drive";
constexpr const char* kDiffPreload = "drivetrain.diff_preload";
constexpr const char* kDiffPower = "drivetrain.diff_power_lock";
constexpr const char* kDiffCoast = "drivetrain.diff_coast_lock";
constexpr const char* kRearWing = "aero.rear_wing_angle";
constexpr const char* kFuel = "chassis.fuel_load";

struct Builtin {
    const char* key;
    const char* label;
    const char* group;
    double displayScale;
    const char* displayUnit;
    int decimals;
    bool relative; // limits are factors of the base value instead of absolutes
    double lo;
    double hi;
    double step;
    double (*base)(const vehicle::VehicleSetup&);
};

const Builtin kBuiltins[] = {
    {kPressureFront, "Front tyre pressure", "Tyres", 1.0e-3, "kPa", 0, false, 120.0e3, 260.0e3, 2.0e3,
     [](const vehicle::VehicleSetup&) { return kReferenceTyrePressure; }},
    {kPressureRear, "Rear tyre pressure", "Tyres", 1.0e-3, "kPa", 0, false, 120.0e3, 260.0e3, 2.0e3,
     [](const vehicle::VehicleSetup&) { return kReferenceTyrePressure; }},
    {kSpringFront, "Front spring rate", "Suspension", 1.0e-3, "N/mm", 1, true, 0.6, 1.6, 1000.0,
     [](const vehicle::VehicleSetup& s) { return s.frontSpring.stiffness; }},
    {kSpringRear, "Rear spring rate", "Suspension", 1.0e-3, "N/mm", 1, true, 0.6, 1.6, 1000.0,
     [](const vehicle::VehicleSetup& s) { return s.rearSpring.stiffness; }},
    {kRideHeight, "Ride height", "Suspension", 1.0e3, "mm", 0, false, -0.020, 0.030, 0.001,
     [](const vehicle::VehicleSetup&) { return 0.0; }},
    {kArbFront, "Front anti-roll bar", "Suspension", 1.0e-3, "kN*m/rad", 0, false, 0.0, 60.0e3, 1000.0,
     [](const vehicle::VehicleSetup& s) { return s.antiRollFront; }},
    {kArbRear, "Rear anti-roll bar", "Suspension", 1.0e-3, "kN*m/rad", 0, false, 0.0, 60.0e3, 1000.0,
     [](const vehicle::VehicleSetup& s) { return s.antiRollRear; }},
    {kDamperBump, "Damper bump", "Suspension", 1.0e-3, "kN*s/m", 1, true, 0.5, 2.0, 100.0,
     [](const vehicle::VehicleSetup& s) { return s.frontSpring.dampingCompression; }},
    {kDamperRebound, "Damper rebound", "Suspension", 1.0e-3, "kN*s/m", 1, true, 0.5, 2.0, 100.0,
     [](const vehicle::VehicleSetup& s) { return s.frontSpring.dampingRebound; }},
    {kBrakeBias, "Brake bias (front)", "Brakes", 100.0, "%", 1, false, 0.40, 0.80, 0.005,
     [](const vehicle::VehicleSetup& s) { return s.brakeBias.frontFraction; }},
    {kFinalDrive, "Final drive", "Drivetrain", 1.0, ":1", 2, true, 0.8, 1.25, 0.05,
     [](const vehicle::VehicleSetup& s) { return s.finalDrive; }},
    {kDiffPreload, "Diff preload", "Drivetrain", 1.0, "N*m", 0, false, 0.0, 400.0, 10.0,
     [](const vehicle::VehicleSetup& s) { return s.differential.preloadTorque; }},
    {kDiffPower, "Diff power lock", "Drivetrain", 100.0, "%", 0, false, 0.0, 1.0, 0.05,
     [](const vehicle::VehicleSetup& s) { return s.differential.powerRamp; }},
    {kDiffCoast, "Diff coast lock", "Drivetrain", 100.0, "%", 0, false, 0.0, 1.0, 0.05,
     [](const vehicle::VehicleSetup& s) { return s.differential.coastRamp; }},
    {kRearWing, "Rear wing angle", "Aero", kRadToDeg, "deg", 1, false, 0.0, 20.0 / kRadToDeg, 0.5 / kRadToDeg,
     [](const vehicle::VehicleSetup&) { return 8.0 / kRadToDeg; }},
    {kFuel, "Fuel load", "Chassis", 1.0, "kg", 0, false, 5.0, 100.0, 1.0,
     [](const vehicle::VehicleSetup&) { return 30.0; }},
};

const SetupParam* findParam(const std::vector<SetupParam>& params, std::string_view key) {
    for (const SetupParam& param : params) {
        if (param.key == key) {
            return &param;
        }
    }
    return nullptr;
}

// Value of a parameter in a setup, defaulting and clamping.
double valueOf(const std::vector<SetupParam>& params, const CarSetup& setup, const char* key) {
    const SetupParam* param = findParam(params, key);
    if (param == nullptr) {
        const auto it = setup.values.find(key);
        return it != setup.values.end() ? it->second : 0.0;
    }
    return param->clamp(setup.value(*param));
}

} // namespace

double SetupParam::clamp(double value) const {
    return std::min(std::max(value, min), max);
}

double SetupParam::snap(double value) const {
    if (step > 0.0) {
        value = min + std::round((value - min) / step) * step;
    }
    return clamp(value);
}

double CarSetup::value(const SetupParam& param) const {
    const auto it = values.find(param.key);
    return it != values.end() ? it->second : param.defaultValue;
}

std::vector<SetupParam> makeSetupParams(const vehicle::VehicleSetup& base) {
    std::vector<SetupParam> params;
    params.reserve(sizeof(kBuiltins) / sizeof(kBuiltins[0]));
    for (const Builtin& b : kBuiltins) {
        SetupParam param;
        param.key = b.key;
        param.label = b.label;
        param.group = b.group;
        param.displayScale = b.displayScale;
        param.displayUnit = b.displayUnit;
        param.decimals = b.decimals;
        param.defaultValue = b.base(base);
        if (b.relative) {
            param.min = param.defaultValue * b.lo;
            param.max = param.defaultValue * b.hi;
        } else {
            param.min = b.lo;
            param.max = b.hi;
        }
        param.step = b.step;
        // The car's own value must be reachable and sit inside the limits.
        param.min = std::min(param.min, param.defaultValue);
        param.max = std::max(param.max, param.defaultValue);
        params.push_back(std::move(param));
    }
    return params;
}

std::vector<SetupParam> makeSetupParams(const vehicle::VehicleSetup& base, const toml::table& descriptor,
                                        std::string_view source, std::vector<std::string>& errors) {
    std::vector<SetupParam> params = makeSetupParams(base);
    const toml::table* setup = descriptor["setup"].as_table();
    if (setup == nullptr) {
        return params;
    }

    auto fail = [&](const toml::node& node, const std::string& key, const std::string& message) {
        const toml::source_region region = node.source();
        std::string where(source);
        if (region.begin.line > 0) {
            where += ": line " + std::to_string(region.begin.line);
        }
        errors.push_back(where + ", key 'setup." + key + "': " + message);
    };

    for (const auto& [groupName, groupNode] : *setup) {
        const toml::table* group = groupNode.as_table();
        if (group == nullptr) {
            fail(groupNode, std::string(groupName.str()), "expected a table of parameter limits");
            continue;
        }
        for (const auto& [paramName, paramNode] : *group) {
            const std::string key = std::string(groupName.str()) + "." + std::string(paramName.str());
            SetupParam* param = nullptr;
            for (SetupParam& candidate : params) {
                if (candidate.key == key) {
                    param = &candidate;
                    break;
                }
            }
            const toml::table* limits = paramNode.as_table();
            if (param == nullptr) {
                fail(paramNode, key, "unknown setup parameter");
                continue;
            }
            if (limits == nullptr) {
                fail(paramNode, key, "expected a table with min, max, step and default");
                continue;
            }
            // Limits are written in the units the parameter is stored in (SI).
            SetupParam next = *param;
            bool ok = true;
            for (const auto& [limitName, limitNode] : *limits) {
                const std::string_view name = limitName.str();
                const auto number = limitNode.value<double>();
                if (!number || !std::isfinite(*number)) {
                    fail(limitNode, key + "." + std::string(name), "must be a number");
                    ok = false;
                    continue;
                }
                if (name == "min") {
                    next.min = *number;
                } else if (name == "max") {
                    next.max = *number;
                } else if (name == "step") {
                    next.step = *number;
                } else if (name == "default") {
                    next.defaultValue = *number;
                } else {
                    fail(limitNode, key + "." + std::string(name), "unknown key (expected min, max, step, default)");
                    ok = false;
                }
            }
            if (!ok) {
                continue;
            }
            if (!(next.min < next.max) || !(next.step > 0.0) || next.defaultValue < next.min ||
                next.defaultValue > next.max) {
                fail(paramNode, key, "needs min < max, step > 0 and min <= default <= max");
                continue;
            }
            *param = next;
        }
    }
    return params;
}

double tyreGripScale(double pressurePa) {
    const double x = pressurePa / kReferenceTyrePressure - 1.0;
    return std::max(0.5, 1.0 - kTyreGripCurvature * x * x);
}

double tyreStiffnessScale(double pressurePa) {
    const double x = pressurePa / kReferenceTyrePressure - 1.0;
    return std::max(0.3, 1.0 + kTyreStiffnessSlope * x);
}

namespace {

void scaleTyre(vehicle::MagicFormulaCoefficients& tyre, double pressure) {
    const double grip = tyreGripScale(pressure);
    const double stiffness = tyreStiffnessScale(pressure);
    tyre.pDx1 *= grip;
    tyre.pDy1 *= grip;
    tyre.pKx1 *= stiffness;
    tyre.pKy1 *= stiffness;
    // The default slip-vector form saturates at the peak slip, so a stiffer
    // carcass must reach the peak at a smaller slip to respond sharper.
    tyre.peakSlipAngle /= stiffness;
    tyre.peakSlipRatio /= stiffness;
}

} // namespace

vehicle::VehicleSetup applyCarSetup(const vehicle::VehicleSetup& base, const std::vector<SetupParam>& params,
                                    const CarSetup& setup) {
    vehicle::VehicleSetup out = base;
    auto v = [&](const char* key) { return valueOf(params, setup, key); };
    auto defaultOf = [&](const char* key) {
        const SetupParam* param = findParam(params, key);
        return param != nullptr ? param->defaultValue : 0.0;
    };

    // --- Tyres ---------------------------------------------------------------
    const double pressureFront = v(kPressureFront);
    const double pressureRear = v(kPressureRear);
    if (pressureFront != kReferenceTyrePressure || pressureRear != kReferenceTyrePressure) {
        out.tyreRear = base.tyre;
        out.separateRearTyre = true;
        scaleTyre(out.tyre, pressureFront);
        scaleTyre(out.tyreRear, pressureRear);
    }

    // --- Suspension ----------------------------------------------------------
    out.frontSpring.stiffness = v(kSpringFront);
    out.rearSpring.stiffness = v(kSpringRear);
    const double rideOffset = v(kRideHeight);
    out.restLength = base.restLength + rideOffset;
    out.frontSpring.restLength = base.frontSpring.restLength + rideOffset;
    out.rearSpring.restLength = base.rearSpring.restLength + rideOffset;
    out.antiRollFront = v(kArbFront);
    out.antiRollRear = v(kArbRear);
    // One damper setting per car: the rear mirrors the front, as the descriptor does.
    const double bump = v(kDamperBump);
    const double rebound = v(kDamperRebound);
    out.frontSpring.dampingCompression = bump;
    out.rearSpring.dampingCompression = bump;
    out.frontSpring.dampingRebound = rebound;
    out.rearSpring.dampingRebound = rebound;

    // --- Brakes and drivetrain -------------------------------------------------
    out.brakeBias.frontFraction = v(kBrakeBias);
    out.finalDrive = v(kFinalDrive);
    out.differential.preloadTorque = v(kDiffPreload);
    out.differential.powerRamp = v(kDiffPower);
    out.differential.coastRamp = v(kDiffCoast);
    if (out.differential.preloadTorque > 0.0 || out.differential.powerRamp > 0.0 || out.differential.coastRamp > 0.0) {
        out.differential.type = vehicle::DifferentialType::ClutchPack;
    }

    // --- Aero: the wing's change relative to the car's own aero --------------
    const double wingDelta = v(kRearWing) - defaultOf(kRearWing);
    if (wingDelta != 0.0) {
        const double baseLift = base.liftCoefficient;
        const double lift = std::max(kMinWingLift, baseLift + kWingLiftPerRad * wingDelta);
        const double addedLift = lift - baseLift;
        // The centre of pressure is the lift-weighted mean of the old one and the wing.
        const double wingZ = base.rearAxleZ + kWingOverhang;
        if (lift > 1.0e-6) {
            out.centreOfPressure.z = (baseLift * base.centreOfPressure.z + addedLift * wingZ) / lift;
        }
        out.liftCoefficient = lift;
        out.dragCoefficient = std::max(kMinDrag, base.dragCoefficient + kWingDragPerRad * wingDelta);
    }

    // --- Fuel: mass (and inertia with it) ------------------------------------
    const double extraFuel = v(kFuel) - defaultOf(kFuel);
    if (extraFuel != 0.0 && base.mass + extraFuel > 1.0) {
        const double scale = (base.mass + extraFuel) / base.mass;
        out.mass = base.mass + extraFuel;
        out.principalInertia = base.principalInertia * scale;
    }
    return out;
}

std::vector<CarSetup> builtinSetupPresets(const std::vector<SetupParam>& params, const std::string& carRef) {
    // Each entry moves a parameter from the car's default towards its maximum
    // (+1) or minimum (-1) by that fraction of the available range.
    struct Move {
        const char* key;
        double fraction;
    };
    struct Preset {
        const char* id;
        const char* name;
        std::vector<Move> moves;
    };
    const Preset presets[] = {
        {"stable",
         "Stable",
         {{kRearWing, 0.7},
          {kArbFront, 0.5},
          {kArbRear, -1.0},
          {kBrakeBias, 0.3},
          {kDiffPreload, 0.3},
          {kDiffCoast, 0.5},
          {kPressureFront, -0.2},
          {kSpringFront, -0.1},
          {kSpringRear, 0.1}}},
        {"balanced", "Balanced", {}},
        {"loose",
         "Loose",
         {{kRearWing, -0.7},
          {kArbFront, -1.0},
          {kArbRear, 0.5},
          {kBrakeBias, -0.3},
          {kDiffPower, -1.0},
          {kDiffCoast, -1.0},
          {kPressureRear, 0.2},
          {kSpringFront, 0.1},
          {kSpringRear, -0.1}}},
    };

    std::vector<CarSetup> out;
    for (const Preset& preset : presets) {
        CarSetup setup;
        setup.id = preset.id;
        setup.name = preset.name;
        setup.car = carRef;
        for (const Move& move : preset.moves) {
            const SetupParam* param = findParam(params, move.key);
            if (param == nullptr) {
                continue;
            }
            const double span =
                move.fraction >= 0.0 ? param->max - param->defaultValue : param->defaultValue - param->min;
            const double value = param->snap(param->defaultValue + move.fraction * span);
            if (value != param->defaultValue) {
                setup.values[param->key] = value;
            }
        }
        out.push_back(std::move(setup));
    }
    return out;
}

double aeroRearShare(const vehicle::VehicleSetup& setup) {
    const double wheelbase = setup.rearAxleZ - setup.frontAxleZ;
    if (wheelbase <= 0.0) {
        return 0.5;
    }
    return (setup.centreOfPressure.z - setup.frontAxleZ) / wheelbase;
}

namespace {

// Net wide-open-throttle crank torque at `speed` rad/s: the map minus engine friction.
double netTorque(const vehicle::VehicleSetup& setup, double speed) {
    const vehicle::EngineTorqueMap& map = setup.engine.map;
    if (map.speed.empty() || map.throttle.empty() || map.torque.size() < map.speed.size() * map.throttle.size()) {
        return 0.0;
    }
    const std::size_t columns = map.throttle.size();
    const auto wot = [&](std::size_t i) { return static_cast<double>(map.torque[i * columns + columns - 1]); };
    double torque = 0.0;
    if (speed <= static_cast<double>(map.speed.front())) {
        torque = wot(0);
    } else if (speed >= static_cast<double>(map.speed.back())) {
        torque = wot(map.speed.size() - 1);
    } else {
        for (std::size_t i = 1; i < map.speed.size(); ++i) {
            const double s1 = static_cast<double>(map.speed[i]);
            if (speed <= s1) {
                const double s0 = static_cast<double>(map.speed[i - 1]);
                const double t = (speed - s0) / (s1 - s0);
                torque = wot(i - 1) + t * (wot(i) - wot(i - 1));
                break;
            }
        }
    }
    return torque - (setup.engine.friction.constant + setup.engine.friction.linear * speed);
}

} // namespace

SetupReadout computeSetupReadout(const vehicle::VehicleSetup& setup) {
    SetupReadout r;
    const double wheelbase = setup.rearAxleZ - setup.frontAxleZ;
    r.massKg = setup.mass;
    r.frontWeightFraction = wheelbase > 0.0 ? setup.rearAxleZ / wheelbase : 0.5;
    r.brakeFrontFraction = setup.brakeBias.frontFraction;

    const double track = 2.0 * setup.halfTrack;
    // Wheel rate times half the track squared, plus the bar (motion ratios are 1).
    r.rollStiffnessFront = 0.5 * setup.frontSpring.stiffness * track * track + setup.antiRollFront;
    r.rollStiffnessRear = 0.5 * setup.rearSpring.stiffness * track * track + setup.antiRollRear;
    const double rollTotal = r.rollStiffnessFront + r.rollStiffnessRear;
    r.rollStiffnessFrontShare = rollTotal > 0.0 ? r.rollStiffnessFront / rollTotal : 0.5;

    r.rideHeight = vehicle::staticRideHeight(setup);

    const double v200 = 200.0 / 3.6;
    const double dynamicPressure = 0.5 * setup.airDensity * v200 * v200;
    r.downforce200 = dynamicPressure * setup.liftCoefficient * setup.frontalArea;
    r.dragForce200 = dynamicPressure * setup.dragCoefficient * setup.frontalArea;
    r.downforceRearShare200 = aeroRearShare(setup);

    // Top speed: the fastest speed at which some gear still out-pulls drag and
    // rolling resistance below the rev limit.
    const double rolling = 0.012 * setup.mass * 9.81;
    const double radius = std::max(setup.wheelRadius, 1.0e-3);
    for (double speed = 1.0; speed < 160.0; speed += 0.25) {
        const double drag = 0.5 * setup.airDensity * setup.dragCoefficient * setup.frontalArea * speed * speed;
        bool feasible = false;
        for (const double gear : setup.gearbox.forwardRatios) {
            const double ratio = gear * setup.finalDrive;
            const double engineSpeed = speed / radius * ratio;
            if (engineSpeed > setup.engine.config.revLimit) {
                continue;
            }
            const double force = netTorque(setup, engineSpeed) * ratio * setup.gearbox.efficiency / radius;
            if (force >= drag + rolling) {
                feasible = true;
                break;
            }
        }
        if (feasible) {
            r.topSpeed = speed;
        } else if (r.topSpeed > 0.0 && speed > r.topSpeed + 2.0) {
            break;
        }
    }
    return r;
}

// --- Persistence --------------------------------------------------------------

std::filesystem::path setupDirectory(const std::filesystem::path& root, const std::string& carRef) {
    const std::size_t slash = carRef.find('/');
    if (slash == std::string::npos) {
        return root / "_" / carRef;
    }
    return root / carRef.substr(0, slash) / carRef.substr(slash + 1);
}

std::string serializeSetup(const CarSetup& setup) {
    std::ostringstream out;
    out << "# Car Simulator setup (docs/MOD_FORMAT.md section 5.5). Values are SI.\n";
    out << "id = \"" << setup.id << "\"\n";
    std::string name = setup.name;
    for (char& c : name) {
        if (c == '"' || c == '\\' || c == '\n' || c == '\r') {
            c = ' ';
        }
    }
    out << "name = \"" << name << "\"\n";
    out << "car = \"" << setup.car << "\"\n\n";
    out << "[values]\n";
    for (const auto& [key, value] : setup.values) {
        char buffer[48];
        std::snprintf(buffer, sizeof(buffer), "%.9g", value);
        std::string text = buffer;
        if (text.find_first_of(".eEn") == std::string::npos) {
            text += ".0"; // keep it a TOML float
        }
        out << key << " = " << text << "\n";
    }
    return out.str();
}

namespace {

void flatten(const toml::table& table, const std::string& prefix, std::map<std::string, double>& out,
             std::string& error) {
    for (const auto& [name, node] : table) {
        const std::string key = prefix.empty() ? std::string(name.str()) : prefix + "." + std::string(name.str());
        if (const toml::table* child = node.as_table()) {
            flatten(*child, key, out, error);
            continue;
        }
        const auto number = node.value<double>();
        if (!number || !std::isfinite(*number)) {
            error = "value '" + key + "' must be a number";
            return;
        }
        out[key] = *number;
    }
}

} // namespace

std::optional<CarSetup> parseSetup(std::string_view text, std::string_view source, std::string& error) {
    toml::table root;
    try {
        root = toml::parse(text, source);
    } catch (const toml::parse_error& parseError) {
        error = std::string(source) + ": " + std::string(parseError.description());
        return std::nullopt;
    }
    CarSetup setup;
    setup.id = content::readString(root, "id", {});
    setup.name = content::readString(root, "name", setup.id);
    setup.car = content::readString(root, "car", {});
    if (!content::isValidId(setup.id)) {
        error = std::string(source) + ": 'id' must be a lower-case identifier of letters, digits, '_' and '-'";
        return std::nullopt;
    }
    if (setup.car.empty()) {
        error = std::string(source) + ": missing required field 'car'";
        return std::nullopt;
    }
    if (const toml::table* values = root["values"].as_table()) {
        std::string problem;
        flatten(*values, {}, setup.values, problem);
        if (!problem.empty()) {
            error = std::string(source) + ": " + problem;
            return std::nullopt;
        }
    }
    return setup;
}

bool saveSetup(const std::filesystem::path& root, const CarSetup& setup, std::string& error) {
    if (!content::isValidId(setup.id)) {
        error = "setup id '" + setup.id + "' is not a valid identifier";
        return false;
    }
    std::error_code ec;
    const std::filesystem::path directory = setupDirectory(root, setup.car);
    std::filesystem::create_directories(directory, ec);
    if (ec) {
        error = "cannot create " + directory.string() + ": " + ec.message();
        return false;
    }
    const std::filesystem::path path = directory / (setup.id + ".toml");
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file) {
        error = "cannot write " + path.string();
        return false;
    }
    file << serializeSetup(setup);
    return file.good();
}

std::vector<CarSetup> listSavedSetups(const std::filesystem::path& root, const std::string& carRef) {
    std::vector<CarSetup> out;
    std::error_code ec;
    const std::filesystem::path directory = setupDirectory(root, carRef);
    for (const auto& entry : std::filesystem::directory_iterator(directory, ec)) {
        if (!entry.is_regular_file() || entry.path().extension() != ".toml") {
            continue;
        }
        std::ifstream file(entry.path(), std::ios::binary);
        std::stringstream text;
        text << file.rdbuf();
        std::string error;
        if (auto setup = parseSetup(text.str(), entry.path().string(), error)) {
            setup->car = carRef;
            out.push_back(std::move(*setup));
        }
    }
    std::sort(out.begin(), out.end(), [](const CarSetup& a, const CarSetup& b) { return a.id < b.id; });
    return out;
}

bool deleteSavedSetup(const std::filesystem::path& root, const std::string& carRef, const std::string& id) {
    if (!content::isValidId(id)) {
        return false;
    }
    std::error_code ec;
    return std::filesystem::remove(setupDirectory(root, carRef) / (id + ".toml"), ec);
}

std::string slugifySetupName(std::string_view name) {
    std::string slug;
    for (const char raw : name) {
        const unsigned char c = static_cast<unsigned char>(raw);
        if (std::isalnum(c) != 0) {
            slug.push_back(static_cast<char>(std::tolower(c)));
        } else if (!slug.empty() && slug.back() != '-') {
            slug.push_back('-');
        }
    }
    while (!slug.empty() && slug.back() == '-') {
        slug.pop_back();
    }
    return slug;
}

} // namespace sim::app
