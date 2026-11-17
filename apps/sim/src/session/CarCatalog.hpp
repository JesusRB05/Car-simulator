// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "session/CarSetup.hpp"
#include "session/ContentOwner.hpp"
#include "vehicle/VehicleModel.hpp"

namespace sim::modding {
struct Composition;
}

namespace sim::vfs {
class VirtualFileSystem;
}

namespace sim::app {

// One map a skin replaces in the car's model. `slot` is `<material>.<channel>`
// or a bare `<channel>`; `file` is the resolved virtual path of the image.
struct CarSkinTexture {
    std::string slot;
    std::string file;
};

// A selectable livery for a car. Skins are additive content: they are scanned
// from `skins/<car-mod>/<car>/<skin>/livery.toml` and never copy the model.
struct CarSkin {
    std::string id;  // folder name, e.g. "red_black_8"
    std::string ref; // "<car-mod>/<car>/<skin>"
    std::string name;
    std::string description;
    std::vector<CarSkinTexture> textures;
    bool hasBodyColor = false; // flat fallback when the skin ships no map
    glm::vec4 bodyColor{1.0f};
};

// One selectable car. The setup is the actual vehicle the physics spawns; the
// display fields are derived from the descriptor and are never invented.
//
// A car is identified by its **content reference** `<mod-id>/<content-id>`
// (for example `base.core/voyager`). `id` is the folder name inside the owning
// package; `modId` is the mod that provides it. Two mods may ship a car with
// the same folder name without colliding.
struct CarSpec {
    std::string modId; // owning mod, e.g. "base.core"
    std::string id;    // content id (folder name), e.g. "voyager"

    // The namespaced reference used everywhere a car is identified.
    std::string ref() const { return modId.empty() ? id : modId + "/" + id; }

    std::string manufacturer;
    std::string model;
    std::string category;
    std::string description;

    // Virtual path of the car's glTF model, resolved against the descriptor's
    // folder. Empty when the car ships no model (the garage then falls back to
    // primitives).
    std::string modelPath;

    // The physics setup actually used when the car is spawned.
    vehicle::VehicleSetup setup{};

    // What the player may tune on this car and within which limits (see
    // CarSetup.hpp); the defaults are the values of `setup`.
    std::vector<SetupParam> setupParams;

    // Visual identity for the garage preview and cards.
    glm::vec4 bodyColor{0.10f, 0.35f, 0.80f, 1.0f};

    // Liveries available for this car, sorted by name. An empty list means the
    // car wears its model's materials unchanged.
    std::vector<CarSkin> skins;

    // The skin with this id, or nullptr.
    const CarSkin* skin(std::string_view id) const;

    // Progression hook. No progression system exists yet, so every registered
    // car is unlocked; the flag is here so a future career mode can fill it in.
    bool locked = false;
    std::string unlockNote;

    // Derived, real values shown in the garage (mass and geometry from the
    // setup, peak torque/power from the wide-open-throttle torque map).
    double massKg = 0.0;
    double peakTorqueNm = 0.0;
    double peakPowerKw = 0.0;
    int gearCount = 0;
    std::string drivetrain = "Unknown";
    double wheelbaseM = 0.0;
    double trackWidthM = 0.0;
    double wheelRadiusM = 0.0;
};

// The set of cars the player can pick. Populated from the VFS: every
// `cars/<id>/car.toml` in the official content and in the enabled mods is
// loaded (see CarLoader). There is no compiled-in car: the official content is
// data (`base.core/voyager`). If nothing loads, the catalog is empty and the UI
// reports it.
class CarCatalog {
public:
    static CarCatalog& instance();

    // Rescans the VFS. Called once at start-up after the mods are mounted.
    // `owner` resolves which mod provides each descriptor (see ContentOwner);
    // `composition` supplies the patches to apply before a car is validated.
    void reload(const vfs::VirtualFileSystem& vfs, const ContentOwner& owner = {},
                const modding::Composition* composition = nullptr);

    const std::vector<CarSpec>& cars() const { return cars_; }

    // Looks a car up by content reference (`base.core/voyager`) or, as a
    // fallback for saved selections, by a bare, unambiguous id.
    const CarSpec* find(const std::string& key) const;
    // The car used when a saved selection is missing or points at a gone car,
    // or nullptr when no car loaded at all.
    const CarSpec* defaultCar() const { return cars_.empty() ? nullptr : &cars_.front(); }

    // One entry per car descriptor that was rejected, with the reason.
    const std::vector<std::string>& errors() const { return errors_; }

private:
    CarCatalog();

    std::vector<CarSpec> cars_;
    std::vector<std::string> errors_;
};

} // namespace sim::app
