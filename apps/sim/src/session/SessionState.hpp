// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <string>

#include "ui/GameSettings.hpp"

namespace sim::core {
class Config;
} // namespace sim::core

namespace sim::app {

// Which screen the windowed app is showing. The session flow is
// MainMenu -> Garage -> TrackSelect -> (ControlsWizard) -> Summary -> Driving,
// and any screen can jump back to the menu with Back.
enum class GameScreen {
    MainMenu,
    Garage,         // car selection with the 3D preview
    TrackSelect,    // circuit selection
    ControlsWizard, // peripheral setup (also reachable from Options)
    Settings,       // video / graphics / audio / gameplay options
    Controls,       // key bindings and the wheel wizard entry
    Summary,        // persistent recap + "Start session"
    Driving,        // the simulation is running
};

const char* gameScreenName(GameScreen screen);

// What the player picked. Persisted in the user's config so the next launch
// starts where they left off. Ids are content references (`<mod-id>/<id>`),
// resolved against CarCatalog/TrackCatalog; unknown selections fall back to the
// catalog defaults.
struct SessionSelection {
    // The shipped showcase session: the Halvard GT3 in its green livery on
    // Sierra Verde. Both are ordinary content (`base.core`), so a mod that
    // ships its own car or circuit competes with them on equal terms.
    std::string carId = "base.core/halvard_gt3";
    // Livery of the selected car (a bare skin id, resolved against the car).
    // Empty means the car's own materials.
    std::string skinId = "green_44";
    std::string trackId = "base.core/sierra_verde";
    std::string modeId = "practice";
    std::string weatherId = "clear";
    std::string timeOfDayId = "day";
};

// The whole pre-session state: the selection, the current screen and the
// first-run flag that decides whether the controls wizard must be completed
// before the first drive.
struct SessionState {
    SessionSelection selection;
    GameScreen screen = GameScreen::MainMenu;
    bool controlsConfigured = false;
    bool reducedMotion = false; // accessibility: shorter/no transitions

    // Player options (video, graphics, audio, units), persisted.
    GameSettings settings;
    // True while the in-game pause menu is up (screen == Driving).
    bool paused = false;

    // Driver aids (ABS, traction and stability control). On by default; the
    // physics thread reads them through the app's aid mask and the Electronic
    // Control Unit attached to the car honours them.
    bool abs = true;
    bool tcs = true;
    bool esc = true;

    // Loads/creates the persisted fields (missing keys keep the defaults).
    void load(const core::Config& config);
    // Writes the persisted fields into the in-memory config document; the app
    // flushes it to disk on shutdown.
    void save(core::Config& config) const;
};

} // namespace sim::app
