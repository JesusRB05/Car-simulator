// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

namespace sim::app {

struct CarSpec;

// The garage's "Setup" panel for the selected car: a slider per tunable value
// within the limits the car declares, reset-to-default, the Stable / Balanced /
// Loose presets, named setups saved to the user's data directory, and a live
// readout of what the setup does to the car (weight distribution, roll
// stiffness, ride height, downforce, top speed). Edits go to the SetupManager,
// which is what the drive scene reads when it spawns the car.
//
// Call once per frame while the garage is showing. Nothing is drawn unless
// `open` is set; the window's close button clears it.
void drawSetupPanel(const CarSpec& car, bool& open);

} // namespace sim::app
