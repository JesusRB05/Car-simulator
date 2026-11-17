// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <imgui.h>

namespace sim::app::ui {

inline constexpr ImVec4 kAccent{0.98f, 0.42f, 0.10f, 1.0f};
inline constexpr ImVec4 kAccentDim{0.62f, 0.27f, 0.08f, 1.0f};
inline constexpr ImVec4 kPanel{0.07f, 0.08f, 0.10f, 0.92f};
inline constexpr ImVec4 kTextDim{0.62f, 0.65f, 0.70f, 1.0f};

// Installs the game-wide ImGui style (dark, orange accent, rounded) and the
// UI font. Call once after the ImGui context exists.
void applyTheme();

// Widgets shared by the menu screens ----------------------------------------

// Large menu entry with an accent stripe on hover/focus. Returns true on click
// or Enter/gamepad A.
bool menuButton(const char* label, ImVec2 size, bool primary = false);

// Horizontal stat bar: label on the left, `value01` filled, `text` on the right.
void specBar(const char* label, float value01, const char* text);

// A selectable card. Draws the frame and returns true when clicked or when the
// keyboard/gamepad focus lands on it (`focused` reports the latter). The caller
// draws the content on top using the returned rectangle via GetItemRectMin/Max.
bool cardButton(const char* id, ImVec2 size, bool selected, bool* focused = nullptr);

// Fills the whole display with a translucent black layer (used behind overlays).
void dimBackground(float alpha);

// Left-to-right dark gradient so text stays readable over the 3D backdrop.
void sideGradient(float widthFraction, float alpha);

// True when the Back key (Esc, gamepad B) was pressed and no popup is open.
bool backPressed();

} // namespace sim::app::ui
