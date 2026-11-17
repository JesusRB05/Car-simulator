// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "session/SetupUI.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <imgui.h>

#include "Paths.hpp"
#include "session/CarCatalog.hpp"
#include "session/CarSetup.hpp"
#include "session/SetupManager.hpp"

namespace sim::app {
namespace {

struct PanelState {
    char name[48] = "";
    std::string status;
    bool directoryReady = false;
};

PanelState& panel() {
    static PanelState state;
    return state;
}

void readoutRow(const char* label, const char* value, const char* delta) {
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    ImGui::TextDisabled("%s", label);
    ImGui::TableSetColumnIndex(1);
    ImGui::TextUnformatted(value);
    if (delta != nullptr) {
        ImGui::SameLine();
        ImGui::TextDisabled("%s", delta);
    }
}

// One row: `value` and, when it differs from the car's default, the change.
void readoutNumber(const char* label, double value, double reference, const char* format, double scale,
                   const char* unit) {
    char number[64];
    std::snprintf(number, sizeof(number), format, value * scale);
    const std::string text = std::string(number) + " " + unit;

    const double change = (value - reference) * scale;
    char magnitude[64];
    std::snprintf(magnitude, sizeof(magnitude), format, std::fabs(change));
    char delta[80] = "";
    const bool differs = std::atof(magnitude) > 0.0;
    if (differs) {
        std::snprintf(delta, sizeof(delta), "(%s%s)", change > 0.0 ? "+" : "-", magnitude);
    }
    readoutRow(label, text.c_str(), differs ? delta : nullptr);
}

void drawReadout(const CarSpec& car, const vehicle::VehicleSetup& tuned) {
    const SetupReadout now = computeSetupReadout(tuned);
    const SetupReadout base = computeSetupReadout(car.setup);
    if (!ImGui::BeginTable("setup_readout", 2, ImGuiTableFlags_SizingStretchProp)) {
        return;
    }
    const double perDegree = 1.0 / 57.29577951308232;
    readoutNumber("Mass", now.massKg, base.massKg, "%.0f", 1.0, "kg");
    readoutNumber("Weight distribution (front)", now.frontWeightFraction, base.frontWeightFraction, "%.1f", 100.0,
                  "%");
    readoutNumber("Roll stiffness, front", now.rollStiffnessFront, base.rollStiffnessFront, "%.0f", perDegree,
                  "N*m/deg");
    readoutNumber("Roll stiffness, rear", now.rollStiffnessRear, base.rollStiffnessRear, "%.0f", perDegree,
                  "N*m/deg");
    readoutNumber("Roll stiffness balance (front)", now.rollStiffnessFrontShare, base.rollStiffnessFrontShare,
                  "%.1f", 100.0, "%");
    readoutNumber("Ride height (CoM)", now.rideHeight, base.rideHeight, "%.0f", 1000.0, "mm");
    readoutNumber("Downforce at 200 km/h", now.downforce200, base.downforce200, "%.0f", 1.0, "N");
    readoutNumber("Aero balance (rear)", now.downforceRearShare200, base.downforceRearShare200, "%.1f", 100.0, "%");
    readoutNumber("Drag at 200 km/h", now.dragForce200, base.dragForce200, "%.0f", 1.0, "N");
    readoutNumber("Brake bias (front)", now.brakeFrontFraction, base.brakeFrontFraction, "%.1f", 100.0, "%");
    readoutNumber("Top speed (estimate)", now.topSpeed, base.topSpeed, "%.0f", 3.6, "km/h");
    ImGui::EndTable();
}

} // namespace

void drawSetupPanel(const CarSpec& car) {
    SetupManager& manager = SetupManager::instance();
    PanelState& state = panel();
    if (!state.directoryReady) {
        state.directoryReady = true;
        if (manager.directory().empty()) {
            manager.setDirectory(userDataDirectory() / "setups");
        }
    }

    ImGuiIO& io = ImGui::GetIO();
    const float width = 470.0f;
    ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - width - 32.0f, 72.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(width, std::max(320.0f, io.DisplaySize.y - 144.0f)), ImGuiCond_Always);
    ImGui::Begin("Setup", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

    ImGui::PushID(car.ref().c_str());
    CarSetup setup = manager.active(car);
    bool changed = false;

    // --- Presets and saved setups ----------------------------------------------
    ImGui::TextDisabled("Presets");
    const std::vector<CarSetup> presets = manager.presets(car);
    for (std::size_t i = 0; i < presets.size(); ++i) {
        if (i != 0) {
            ImGui::SameLine();
        }
        if (ImGui::Button(presets[i].name.c_str())) {
            setup = presets[i];
            changed = true;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset all")) {
        setup.values.clear();
        changed = true;
    }

    const std::vector<CarSetup> saved = manager.saved(car);
    if (!saved.empty()) {
        ImGui::TextDisabled("Saved");
        for (const CarSetup& entry : saved) {
            ImGui::PushID(entry.id.c_str());
            if (ImGui::Button(entry.name.c_str())) {
                setup = entry;
                changed = true;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Delete")) {
                manager.removeSaved(car, entry.id);
                state.status = "Deleted '" + entry.name + "'";
            }
            ImGui::PopID();
        }
    }
    ImGui::SetNextItemWidth(180.0f);
    ImGui::InputTextWithHint("##setup_name", "Setup name", state.name, sizeof(state.name));
    ImGui::SameLine();
    if (ImGui::Button("Save")) {
        std::string error;
        const std::string id = manager.saveActiveAs(car, state.name, error);
        state.status = id.empty() ? "Cannot save: " + error : "Saved '" + std::string(state.name) + "'";
    }
    if (!state.status.empty()) {
        ImGui::TextDisabled("%s", state.status.c_str());
    }
    ImGui::Separator();

    // --- One slider per tunable value, grouped -----------------------------------
    ImGui::BeginChild("##setup_values", ImVec2(0.0f, -250.0f));
    std::string group;
    bool groupOpen = false;
    for (const SetupParam& param : car.setupParams) {
        if (param.group != group) {
            group = param.group;
            groupOpen = ImGui::CollapsingHeader(group.c_str(), ImGuiTreeNodeFlags_DefaultOpen);
        }
        if (!groupOpen) {
            continue;
        }
        ImGui::PushID(param.key.c_str());
        const bool isDefault = setup.values.count(param.key) == 0;
        float shown = static_cast<float>(setup.value(param) * param.displayScale);
        char format[48];
        std::snprintf(format, sizeof(format), "%%.%df %s", param.decimals, param.displayUnit.c_str());
        ImGui::SetNextItemWidth(220.0f);
        if (ImGui::SliderFloat(param.label.c_str(), &shown, static_cast<float>(param.min * param.displayScale),
                               static_cast<float>(param.max * param.displayScale), format)) {
            setup.set(param, static_cast<double>(shown) / param.displayScale);
            changed = true;
        }
        if (!isDefault) {
            ImGui::SameLine();
            if (ImGui::SmallButton("Reset")) {
                setup.reset(param);
                changed = true;
            }
        }
        ImGui::PopID();
    }
    ImGui::EndChild();

    if (changed) {
        manager.setActive(car, setup);
    }

    // --- Live readout --------------------------------------------------------------
    ImGui::Separator();
    ImGui::TextDisabled("Effect on the car (change from the default setup)");
    drawReadout(car, manager.vehicleSetup(car));
    ImGui::PopID();
    ImGui::End();
}

} // namespace sim::app
