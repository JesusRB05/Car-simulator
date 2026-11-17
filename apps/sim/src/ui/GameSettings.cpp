// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "ui/GameSettings.hpp"

#include <algorithm>

#include "core/Config.hpp"

namespace sim::app {

void GameSettings::load(const core::Config& config) {
    fullscreen = config.getBool("video.fullscreen", fullscreen);
    vsync = config.getBool("render.vsync", vsync);
    windowWidth = static_cast<int>(std::clamp<std::int64_t>(config.getInt("video.width", windowWidth), 640, 7680));
    windowHeight = static_cast<int>(std::clamp<std::int64_t>(config.getInt("video.height", windowHeight), 360, 4320));
    const auto q = std::clamp<std::int64_t>(config.getInt("graphics.quality", static_cast<std::int64_t>(quality)), 0, 3);
    quality = static_cast<GraphicsQuality>(q);
    masterVolume = static_cast<float>(std::clamp(config.getDouble("audio.master_volume", masterVolume), 0.0, 1.0));
    speedUnit = config.getString("ui.speed_unit", speedUnit == SpeedUnit::Mph ? "mph" : "kmh") == "mph" ? SpeedUnit::Mph
                                                                                                         : SpeedUnit::Kmh;
}

void GameSettings::save(core::Config& config) const {
    config.setBool("video.fullscreen", fullscreen);
    config.setBool("render.vsync", vsync);
    config.setInt("video.width", windowWidth);
    config.setInt("video.height", windowHeight);
    config.setInt("graphics.quality", static_cast<std::int64_t>(quality));
    config.setDouble("audio.master_volume", static_cast<double>(masterVolume));
    config.setString("ui.speed_unit", speedUnit == SpeedUnit::Mph ? "mph" : "kmh");
}

bool GameSettings::videoDiffers(const GameSettings& other) const {
    return fullscreen != other.fullscreen || vsync != other.vsync || windowWidth != other.windowWidth ||
           windowHeight != other.windowHeight;
}

const char* graphicsQualityName(GraphicsQuality quality) {
    switch (quality) {
    case GraphicsQuality::Low:
        return "Low";
    case GraphicsQuality::Medium:
        return "Medium";
    case GraphicsQuality::High:
        return "High";
    case GraphicsQuality::Ultra:
        return "Ultra";
    }
    return "High";
}

const char* speedUnitName(SpeedUnit unit) {
    return unit == SpeedUnit::Mph ? "mph" : "km/h";
}

double speedInUnit(double metersPerSecond, SpeedUnit unit) {
    return metersPerSecond * (unit == SpeedUnit::Mph ? 2.2369362920544 : 3.6);
}

} // namespace sim::app
