// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

// The in-game racing HUD: speed, gear, RPM bar with shift lights, pedals,
// steering, lap and sector panel, minimap and an optional G-force meter. It is
// drawn with ImGui's background draw list (no windows), scaled to the display
// height, and holds no simulation state: DriveScene fills a HudFrame every
// frame.

#include <array>
#include <vector>

#include <glm/glm.hpp>

namespace sim::app::drive {

class LapTimer;

struct HudFrame {
    double speed = 0.0; // m/s, signed forward speed
    int gear = 1;       // -1 = reverse, 0 = neutral
    bool shifting = false;
    double rpm = 0.0;
    double idleRpm = 0.0;
    double limitRpm = 1.0;
    double throttle = 0.0; // 0..1
    double brake = 0.0;    // 0..1
    double clutch = 0.0;   // 0..1, 1 = pedal fully down (disengaged)
    double steer = 0.0;    // -1..1, + = left
    double gLong = 0.0;    // g, + = accelerating
    double gLat = 0.0;     // g, + = pushed to the right (a left turn)

    const LapTimer* timer = nullptr;
    double simTime = 0.0;
    bool offTrack = false;       // all four wheels off the asphalt and kerbs
    double countdown = 0.0;      // seconds to the start (> 0 while counting down)
    double sinceGo = 1.0e9;      // seconds since the lights went out
    double bestFlashAge = 1.0e9; // seconds since a new best lap was set

    glm::vec2 carPosition{0.0f}; // world (x, z)
    float carHeading = 0.0f;     // radians about +Y, 0 faces -Z

    std::array<float, 4> damage{}; // severity 0..1: front, rear, left, right
};

class Hud {
public:
    // The circuit outline for the minimap: world (x, z) of the centreline, in
    // travel order, plus the start/finish line position.
    void setCourse(std::vector<glm::vec2> centreline, glm::vec2 startLine);

    void draw(const HudFrame& frame) const;

    bool visible() const { return visible_; }
    void setVisible(bool visible) { visible_ = visible; }
    void toggleVisible() { visible_ = !visible_; }
    bool mph() const { return mph_; }
    void setMph(bool mph) { mph_ = mph; }
    bool gForceMeter() const { return gForce_; }
    void toggleGForce() { gForce_ = !gForce_; }

private:
    std::vector<glm::vec2> course_;
    glm::vec2 startLine_{0.0f};
    glm::vec2 boundsMin_{0.0f};
    glm::vec2 boundsMax_{1.0f};
    bool visible_ = true;
    bool mph_ = false;
    bool gForce_ = true;
};

} // namespace sim::app::drive
