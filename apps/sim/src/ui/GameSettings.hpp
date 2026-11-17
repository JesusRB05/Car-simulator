// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <string>

namespace sim::core {
class Config;
} // namespace sim::core

namespace sim::app {

enum class SpeedUnit {
    Kmh,
    Mph,
};

enum class GraphicsQuality {
    Low,
    Medium,
    High,
    Ultra,
};

// Player-facing options edited by the Settings screen and persisted in the
// user's config. The application applies the window/swapchain fields; the other
// fields are read by whoever needs them (HUD for units, audio for volume).
struct GameSettings {
    // Video.
    bool fullscreen = false;
    bool vsync = true;
    int windowWidth = 1280;
    int windowHeight = 720;

    // Graphics: stored for the renderer to read; there is no per-quality
    // pipeline yet.
    GraphicsQuality quality = GraphicsQuality::High;

    // Audio: master gain in [0, 1]. Wired to a setting only for now.
    float masterVolume = 0.8f;

    // Gameplay.
    SpeedUnit speedUnit = SpeedUnit::Kmh;

    void load(const core::Config& config);
    void save(core::Config& config) const;

    // Fields that need the window or swapchain touched when they change.
    bool videoDiffers(const GameSettings& other) const;
};

const char* graphicsQualityName(GraphicsQuality quality);
const char* speedUnitName(SpeedUnit unit);

// Converts a speed in m/s to the chosen unit.
double speedInUnit(double metersPerSecond, SpeedUnit unit);

} // namespace sim::app
