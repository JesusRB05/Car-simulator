// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <filesystem>
#include <map>
#include <string>
#include <vector>

#include "session/CarCatalog.hpp"
#include "session/CarSetup.hpp"

namespace sim::app {

// The setup each car is currently tuned to, plus the named setups saved in the
// user's data directory (`<dir>/<car-mod>/<car>/<name>.toml`). The garage edits
// it; the application asks it for the vehicle to spawn.
//
// The "current" setup of a car is kept in `current.toml` next to its named
// setups, so the tuning survives a restart.
class SetupManager {
public:
    static SetupManager& instance();

    // Where setups are stored. Without a directory nothing is read or written
    // and the setups live in memory only (headless runs, tests).
    void setDirectory(std::filesystem::path directory);
    const std::filesystem::path& directory() const { return directory_; }

    // The setup the car is tuned to (the car's defaults when none was set).
    const CarSetup& active(const CarSpec& car);
    // Replaces it, clamping every value to the car's limits, and persists it.
    void setActive(const CarSpec& car, CarSetup setup);
    void resetActive(const CarSpec& car);

    // The vehicle to spawn for the car: its base setup with the active tuning.
    vehicle::VehicleSetup vehicleSetup(const CarSpec& car);

    // Named setups: the built-in presets followed by the saved ones.
    std::vector<CarSetup> presets(const CarSpec& car) const;
    std::vector<CarSetup> saved(const CarSpec& car) const;
    // Saves the active setup under a display name; returns the id (empty on error).
    std::string saveActiveAs(const CarSpec& car, const std::string& name, std::string& error);
    bool removeSaved(const CarSpec& car, const std::string& id);

private:
    CarSetup load(const CarSpec& car) const;
    void persist(const CarSpec& car, const CarSetup& setup) const;

    std::filesystem::path directory_;
    std::map<std::string, CarSetup> active_;
};

} // namespace sim::app
