// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include "session/ControlSetupWizard.hpp"
#include "session/SessionState.hpp"

namespace sim::input {
class WheelManager;
} // namespace sim::input

namespace sim::app {

struct CarSpec;
struct TrackSpec;

// The game front end drawn over the garage backdrop: the main menu, the car and
// circuit pickers, the recap, settings and controls, and the in-game pause menu.
// It only edits the SessionState; the application reacts to the action it
// returns.
//
// Navigation: every screen works with the mouse, the arrow keys + Enter/Esc and
// a gamepad (D-pad, A to accept, B to go back). The application enables ImGui's
// navigation while a menu is up.
class SessionUI {
public:
    enum class Action {
        None,       // stay on the current screen
        StartDrive, // the player asked to start the session
        Quit,       // the player asked to quit
        Restart,    // pause menu: restart the session
        BackToMenu, // pause menu: leave the session
    };

    SessionUI();

    // Draws the current screen (and the pause menu while driving). `wheel` may
    // be null (headless); when it is the controls wizard is unavailable.
    Action draw(SessionState& state, input::WheelManager* wheel);

    bool wizardActive() const { return wizardActive_; }
    void openControlsWizard();

    // True exactly once after the wizard has been completed this frame, so the
    // caller can mark the session as configured and persist it.
    bool consumeWizardFinished();

private:
    // The panel shown over the pause menu.
    enum class PauseView {
        Menu,
        Settings,
        Controls,
    };

    void drawMainMenu(SessionState& state, bool haveWheel, Action& action);
    void drawCarSelect(SessionState& state);
    void drawTrackSelect(SessionState& state);
    void drawSummary(SessionState& state, bool haveWheel, Action& action);
    void drawSettingsScreen(SessionState& state);
    void drawControlsScreen(SessionState& state, bool haveWheel);
    void drawPause(SessionState& state, bool haveWheel, Action& action);

    void drawSettingsPanel(SessionState& state);
    void drawControlsPanel(bool haveWheel);
    void drawCarSpecs(const CarSpec& car);
    void drawSkinPicker(SessionState& state, const CarSpec& car);
    void selectCar(SessionState& state, const CarSpec& car);

    ControlSetupWizard wizard_;
    bool wizardActive_ = false;
    bool wizardFinishedThisFrame_ = false;
    bool startAfterWizard_ = false;

    // True for the first frame of a screen: the selected item takes focus.
    bool focusPending_ = true;
    GameScreen lastScreen_ = GameScreen::MainMenu;
    bool lastPaused_ = false;
    PauseView pauseView_ = PauseView::Menu;
    bool setupOpen_ = false; // the garage setup window on the car screen

    int variantIndex_ = 0;
};

} // namespace sim::app
