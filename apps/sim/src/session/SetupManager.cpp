// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "session/SetupManager.hpp"

#include <fstream>
#include <sstream>

namespace sim::app {
namespace {

CarSetup sanitized(const CarSpec& car, CarSetup setup) {
    setup.car = car.ref();
    for (auto it = setup.values.begin(); it != setup.values.end();) {
        const SetupParam* known = nullptr;
        for (const SetupParam& param : car.setupParams) {
            if (param.key == it->first) {
                known = &param;
                break;
            }
        }
        if (known == nullptr) {
            it = setup.values.erase(it); // a parameter this car no longer has
        } else {
            it->second = known->clamp(it->second);
            ++it;
        }
    }
    return setup;
}

} // namespace

SetupManager& SetupManager::instance() {
    static SetupManager manager;
    return manager;
}

void SetupManager::setDirectory(std::filesystem::path directory) {
    directory_ = std::move(directory);
    active_.clear();
}

CarSetup SetupManager::load(const CarSpec& car) const {
    if (!directory_.empty()) {
        std::ifstream file(setupDirectory(directory_, car.ref()) / "current.toml", std::ios::binary);
        if (file) {
            std::stringstream text;
            text << file.rdbuf();
            std::string error;
            if (auto setup = parseSetup(text.str(), "current.toml", error)) {
                return sanitized(car, std::move(*setup));
            }
        }
    }
    CarSetup fresh;
    fresh.car = car.ref();
    return fresh;
}

void SetupManager::persist(const CarSpec& car, const CarSetup& setup) const {
    if (directory_.empty()) {
        return;
    }
    CarSetup current = setup;
    current.id = "current";
    current.name = "Current";
    current.car = car.ref();
    std::string error;
    saveSetup(directory_, current, error);
}

const CarSetup& SetupManager::active(const CarSpec& car) {
    auto it = active_.find(car.ref());
    if (it == active_.end()) {
        it = active_.emplace(car.ref(), load(car)).first;
    }
    return it->second;
}

void SetupManager::setActive(const CarSpec& car, CarSetup setup) {
    CarSetup clean = sanitized(car, std::move(setup));
    persist(car, clean);
    active_[car.ref()] = std::move(clean);
}

void SetupManager::resetActive(const CarSpec& car) {
    CarSetup fresh;
    fresh.car = car.ref();
    setActive(car, std::move(fresh));
}

vehicle::VehicleSetup SetupManager::vehicleSetup(const CarSpec& car) {
    return applyCarSetup(car.setup, car.setupParams, active(car));
}

std::vector<CarSetup> SetupManager::presets(const CarSpec& car) const {
    return builtinSetupPresets(car.setupParams, car.ref());
}

std::vector<CarSetup> SetupManager::saved(const CarSpec& car) const {
    if (directory_.empty()) {
        return {};
    }
    std::vector<CarSetup> all = listSavedSetups(directory_, car.ref());
    std::vector<CarSetup> named;
    for (CarSetup& setup : all) {
        if (setup.id != "current") {
            named.push_back(sanitized(car, std::move(setup)));
        }
    }
    return named;
}

std::string SetupManager::saveActiveAs(const CarSpec& car, const std::string& name, std::string& error) {
    if (directory_.empty()) {
        error = "no setup directory is configured";
        return {};
    }
    std::string id = slugifySetupName(name);
    if (id.empty() || id == "current") {
        error = "give the setup a name made of letters or digits";
        return {};
    }
    CarSetup setup = active(car);
    setup.id = id;
    setup.name = name;
    setup.car = car.ref();
    if (!saveSetup(directory_, setup, error)) {
        return {};
    }
    return id;
}

bool SetupManager::removeSaved(const CarSpec& car, const std::string& id) {
    return !directory_.empty() && id != "current" && deleteSavedSetup(directory_, car.ref(), id);
}

} // namespace sim::app
