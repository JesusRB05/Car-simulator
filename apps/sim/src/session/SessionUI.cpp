// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "session/SessionUI.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <imgui.h>

#include "core/Version.hpp"
#include "input/WheelManager.hpp"
#include "session/CarCatalog.hpp"
#include "session/SetupUI.hpp"
#include "session/TrackCatalog.hpp"
#include "ui/Theme.hpp"

namespace sim::app {
namespace {

struct Choice {
    const char* id;
    const char* label;
    bool available;
    const char* note;
};

const Choice kModes[] = {
    {"practice", "Practice", true, ""},
    {"time_trial", "Time trial", false, "not implemented yet"},
    {"race", "Race", false, "not implemented yet"},
};

const Choice kWeather[] = {
    {"clear", "Clear", true, ""},
    {"rain", "Rain", false, "no weather simulation yet"},
    {"storm", "Storm", false, "no weather simulation yet"},
};

const Choice kTimeOfDay[] = {
    {"day", "Day", true, ""},
    {"dusk", "Dusk", false, "no time-of-day simulation yet"},
    {"night", "Night", false, "no time-of-day simulation yet"},
};

template <std::size_t N>
const Choice& choiceById(const Choice (&table)[N], const std::string& id) {
    for (const Choice& c : table) {
        if (id == c.id) {
            return c;
        }
    }
    return table[0];
}

struct Resolution {
    int width;
    int height;
};
const Resolution kResolutions[] = {{1280, 720}, {1600, 900}, {1920, 1080}, {2560, 1440}, {3840, 2160}};

const char* drivetrainHeadline(const CarSpec& car) {
    return car.drivetrain.empty() ? "Unknown" : car.drivetrain.c_str();
}

std::string carName(const CarSpec& car) {
    return car.manufacturer + " " + car.model;
}

// Text at an explicit size, on the current window's draw list.
void drawText(ImVec2 pos, float size, ImU32 color, const char* text) {
    ImGui::GetWindowDrawList()->AddText(ImGui::GetFont(), size, pos, color, text);
}

// Draws the circuit centreline (already normalised to the unit box) into a box.
void drawMinimapAt(const TrackSpec& track, ImVec2 origin, ImVec2 size, bool background) {
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImVec2 bottom(origin.x + size.x, origin.y + size.y);
    if (background) {
        draw->AddRectFilled(origin, bottom, IM_COL32(14, 16, 20, 255), 8.0f);
        draw->AddRect(origin, bottom, IM_COL32(60, 64, 72, 255), 8.0f);
    }

    const float scale = std::min(size.x, size.y) * 0.42f;
    const ImVec2 center(origin.x + size.x * 0.5f, origin.y + size.y * 0.5f);
    if (track.minimap.size() >= 2) {
        std::vector<ImVec2> points;
        points.reserve(track.minimap.size());
        for (const glm::vec2& p : track.minimap) {
            points.emplace_back(center.x + p.x * scale, center.y - p.y * scale);
        }
        draw->AddPolyline(points.data(), static_cast<int>(points.size()), IM_COL32(110, 215, 140, 255),
                          ImDrawFlags_Closed, 3.0f);
        draw->AddCircleFilled(points.front(), 5.0f, IM_COL32(250, 225, 120, 255));
    }
}

// Opens a full-display transparent window the screens lay themselves out in.
bool beginScreen(const char* name, bool onTop = false) {
    const ImGuiIO& io = ImGui::GetIO();
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
    ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    const bool open = ImGui::Begin(name, nullptr,
                                   ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                       ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBackground |
                                       (onTop ? 0 : ImGuiWindowFlags_NoBringToFrontOnFocus) |
                                       ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar(2);
    return open;
}

void screenTitle(const char* title, const char* step) {
    ImGui::SetCursorPos(ImVec2(56.0f, 30.0f));
    ImGui::PushFont(nullptr, 40.0f);
    ImGui::TextUnformatted(title);
    ImGui::PopFont();
    if (step != nullptr) {
        ImGui::SetCursorPos(ImVec2(58.0f, 78.0f));
        ImGui::PushStyleColor(ImGuiCol_Text, ui::kAccent);
        ImGui::TextUnformatted(step);
        ImGui::PopStyleColor();
    }
}

void hintBar(const char* text) {
    const ImGuiIO& io = ImGui::GetIO();
    const float w = ImGui::CalcTextSize(text).x;
    drawText(ImVec2((io.DisplaySize.x - w) * 0.5f, io.DisplaySize.y - 30.0f), ImGui::GetFontSize(),
             IM_COL32(150, 156, 168, 255), text);
}

// A small toggle chip used for option rows (liveries, layouts).
bool chip(const char* label, bool selected) {
    ImGui::PushStyleColor(ImGuiCol_Button, selected ? ui::kAccentDim : ImVec4(0.16f, 0.17f, 0.21f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, selected ? ui::kAccent : ImVec4(0.24f, 0.25f, 0.30f, 1.0f));
    const bool pressed = ImGui::Button(label);
    ImGui::PopStyleColor(2);
    return pressed;
}

// Back/Next footer shared by the selection screens. Returns -1 for back, +1 for
// next, 0 otherwise.
int footer(const char* backLabel, const char* nextLabel) {
    const ImGuiIO& io = ImGui::GetIO();
    int result = 0;
    ImGui::SetCursorPos(ImVec2(56.0f, io.DisplaySize.y - 92.0f));
    if (ImGui::Button(backLabel, ImVec2(190.0f, 52.0f)) || ui::backPressed()) {
        result = -1;
    }
    ImGui::SetCursorPos(ImVec2(io.DisplaySize.x - 56.0f - 260.0f, io.DisplaySize.y - 92.0f));
    ImGui::PushStyleColor(ImGuiCol_Button, ui::kAccentDim);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ui::kAccent);
    if (ImGui::Button(nextLabel, ImVec2(260.0f, 52.0f))) {
        result = 1;
    }
    ImGui::PopStyleColor(2);
    return result;
}

void beginPanel(const char* id, ImVec2 pos, ImVec2 size) {
    ImGui::SetCursorPos(pos);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ui::kPanel);
    ImGui::BeginChild(id, size, ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_NavFlattened);
}

void endPanel() {
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

} // namespace

SessionUI::SessionUI() = default;

void SessionUI::openControlsWizard() {
    wizard_.open();
    wizardActive_ = true;
}

bool SessionUI::consumeWizardFinished() {
    const bool finished = wizardFinishedThisFrame_;
    wizardFinishedThisFrame_ = false;
    return finished;
}

SessionUI::Action SessionUI::draw(SessionState& state, input::WheelManager* wheel) {
    const CarCatalog& cars = CarCatalog::instance();
    const TrackCatalog& tracks = TrackCatalog::instance();

    // Keep the selection pointing at something that exists.
    if (cars.find(state.selection.carId) == nullptr) {
        if (const CarSpec* car = cars.defaultCar()) {
            state.selection.carId = car->ref();
        }
    }
    if (tracks.find(state.selection.trackId) == nullptr) {
        if (const TrackSpec* track = tracks.defaultTrack()) {
            state.selection.trackId = track->ref();
        }
    }

    Action action = Action::None;

    if (wizardActive_) {
        if (wheel == nullptr) {
            wizardActive_ = false;
        } else {
            const ControlSetupWizard::Result result = wizard_.draw(*wheel);
            if (result == ControlSetupWizard::Result::Finished) {
                state.controlsConfigured = true;
                wizardActive_ = false;
                wizardFinishedThisFrame_ = true;
                if (startAfterWizard_) {
                    startAfterWizard_ = false;
                    action = Action::StartDrive;
                }
            } else if (result == ControlSetupWizard::Result::Cancelled) {
                wizardActive_ = false;
                startAfterWizard_ = false;
            }
        }
        return action;
    }

    if (state.screen != lastScreen_ || state.paused != lastPaused_) {
        focusPending_ = true;
        lastScreen_ = state.screen;
        lastPaused_ = state.paused;
    }

    const bool haveWheel = wheel != nullptr;
    switch (state.screen) {
    case GameScreen::MainMenu:
        drawMainMenu(state, haveWheel, action);
        break;
    case GameScreen::Garage:
        drawCarSelect(state);
        break;
    case GameScreen::TrackSelect:
        drawTrackSelect(state);
        break;
    case GameScreen::Settings:
        drawSettingsScreen(state);
        break;
    case GameScreen::Controls:
        drawControlsScreen(state, haveWheel);
        break;
    case GameScreen::Summary:
        drawSummary(state, haveWheel, action);
        break;
    case GameScreen::ControlsWizard:
        state.screen = GameScreen::MainMenu;
        break;
    case GameScreen::Driving: {
        if (!state.paused) {
            const ImGuiIO& io = ImGui::GetIO();
            if (!io.WantTextInput &&
                (ImGui::IsKeyPressed(ImGuiKey_Escape, false) || ImGui::IsKeyPressed(ImGuiKey_GamepadStart, false))) {
                state.paused = true;
                pauseView_ = PauseView::Menu;
            }
        } else {
            drawPause(state, haveWheel, action);
        }
        break;
    }
    }
    return action;
}

void SessionUI::drawMainMenu(SessionState& state, bool haveWheel, Action& action) {
    const ImGuiIO& io = ImGui::GetIO();
    const CarSpec* car = CarCatalog::instance().find(state.selection.carId);
    const TrackSpec* track = TrackCatalog::instance().find(state.selection.trackId);

    ui::sideGradient(0.50f, 0.90f);
    beginScreen("##main_menu");

    // Title block.
    ImGui::SetCursorPos(ImVec2(72.0f, io.DisplaySize.y * 0.06f));
    ImGui::PushFont(nullptr, 68.0f);
    ImGui::TextUnformatted("CAR");
    ImGui::PopFont();
    ImGui::SetCursorPosX(72.0f);
    ImGui::PushFont(nullptr, 68.0f);
    ImGui::PushStyleColor(ImGuiCol_Text, ui::kAccent);
    ImGui::TextUnformatted("SIMULATOR");
    ImGui::PopStyleColor();
    ImGui::PopFont();

    ImGui::SetCursorPosX(74.0f);
    if (car == nullptr || track == nullptr) {
        ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.30f, 1.0f), "No content loaded: install a car and a circuit.");
    } else {
        ImGui::TextDisabled("%s  /  %s", carName(*car).c_str(), track->name.c_str());
    }
    ImGui::Dummy(ImVec2(0.0f, 22.0f));

    const float buttonH = std::clamp((io.DisplaySize.y - ImGui::GetCursorPosY() - 70.0f) / 6.0f - 10.0f, 38.0f, 58.0f);
    const ImVec2 size(380.0f, buttonH);
    const auto place = [&](const char* label, bool primary) {
        ImGui::SetCursorPosX(72.0f);
        return ui::menuButton(label, size, primary);
    };

    if (focusPending_) {
        ImGui::SetKeyboardFocusHere();
        focusPending_ = false;
    }
    if (place("DRIVE", true)) {
        if (!state.controlsConfigured && haveWheel) {
            startAfterWizard_ = true;
            openControlsWizard();
        } else {
            action = Action::StartDrive;
        }
    }
    if (place("CAR", false)) {
        state.screen = GameScreen::Garage;
    }
    if (place("TRACK", false)) {
        state.screen = GameScreen::TrackSelect;
    }
    if (place("SETTINGS", false)) {
        state.screen = GameScreen::Settings;
    }
    if (place("CONTROLS", false)) {
        state.screen = GameScreen::Controls;
    }
    if (place("QUIT", false)) {
        action = Action::Quit;
    }

    if (!state.controlsConfigured && haveWheel) {
        ImGui::SetCursorPosX(74.0f);
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "Wheel not configured yet: open CONTROLS.");
    }

    // Selected car, large, bottom right.
    if (car != nullptr) {
        const std::string name = carName(*car);
        const float fontSize = 36.0f;
        const ImVec2 textSize = ImGui::GetFont()->CalcTextSizeA(fontSize, 1e9f, 0.0f, name.c_str());
        drawText(ImVec2(io.DisplaySize.x - 64.0f - textSize.x, io.DisplaySize.y - 110.0f), fontSize,
                 IM_COL32(240, 242, 246, 235), name.c_str());
        const char* cat = car->category.c_str();
        const float catWidth = ImGui::CalcTextSize(cat).x;
        drawText(ImVec2(io.DisplaySize.x - 64.0f - catWidth, io.DisplaySize.y - 66.0f), ImGui::GetFontSize(),
                 IM_COL32(250, 107, 26, 255), cat);
    }

    char version[48];
    std::snprintf(version, sizeof(version), "v%s", core::kVersionString);
    drawText(ImVec2(72.0f, io.DisplaySize.y - 36.0f), ImGui::GetFontSize(), IM_COL32(150, 156, 168, 255), version);
    hintBar("Up/Down  Navigate     Enter  Select     Esc  Back");
    ImGui::End();
}

void SessionUI::selectCar(SessionState& state, const CarSpec& car) {
    if (state.selection.carId == car.ref()) {
        return;
    }
    state.selection.carId = car.ref();
    // Keep the livery only if the new car ships it.
    if (car.skin(state.selection.skinId) == nullptr) {
        state.selection.skinId = car.skins.empty() ? std::string() : car.skins.front().id;
    }
}

void SessionUI::drawSkinPicker(SessionState& state, const CarSpec& car) {
    if (car.skins.empty()) {
        return;
    }
    ImGui::Spacing();
    ImGui::SeparatorText("Livery");
    float lineWidth = 0.0f;
    const float avail = ImGui::GetContentRegionAvail().x;
    for (const CarSkin& skin : car.skins) {
        const float w = ImGui::CalcTextSize(skin.name.c_str()).x + ImGui::GetStyle().FramePadding.x * 2.0f;
        if (lineWidth > 0.0f && lineWidth + w < avail) {
            ImGui::SameLine();
        } else {
            lineWidth = 0.0f;
        }
        lineWidth += w + ImGui::GetStyle().ItemSpacing.x;
        if (chip(skin.name.c_str(), skin.id == state.selection.skinId)) {
            state.selection.skinId = skin.id;
        }
    }
}

void SessionUI::drawCarSpecs(const CarSpec& car) {
    const CarCatalog& cars = CarCatalog::instance();
    double maxPower = 150.0;
    double maxTorque = 300.0;
    double maxMass = 1400.0;
    int maxGears = 6;
    for (const CarSpec& other : cars.cars()) {
        maxPower = std::max(maxPower, other.peakPowerKw);
        maxTorque = std::max(maxTorque, other.peakTorqueNm);
        maxMass = std::max(maxMass, other.massKg);
        maxGears = std::max(maxGears, other.gearCount);
    }

    ImGui::PushFont(nullptr, 30.0f);
    ImGui::TextUnformatted(car.model.c_str());
    ImGui::PopFont();
    ImGui::TextDisabled("%s", car.manufacturer.c_str());
    ImGui::TextColored(ui::kAccent, "%s  /  %s", car.category.c_str(), drivetrainHeadline(car));
    ImGui::Spacing();
    ImGui::PushStyleColor(ImGuiCol_Text, ui::kTextDim);
    ImGui::TextWrapped("%s", car.description.c_str());
    ImGui::PopStyleColor();
    ImGui::Spacing();

    char text[64];
    std::snprintf(text, sizeof(text), "%.0f kW (%.0f hp)", car.peakPowerKw, car.peakPowerKw * 1.34102);
    ui::specBar("Power", static_cast<float>(car.peakPowerKw / maxPower), text);
    std::snprintf(text, sizeof(text), "%.0f Nm", car.peakTorqueNm);
    ui::specBar("Torque", static_cast<float>(car.peakTorqueNm / maxTorque), text);
    std::snprintf(text, sizeof(text), "%.0f kg", car.massKg);
    ui::specBar("Weight", static_cast<float>(car.massKg / maxMass), text);
    const double powerToWeight = car.massKg > 0.0 ? car.peakPowerKw * 1000.0 / car.massKg : 0.0;
    std::snprintf(text, sizeof(text), "%.0f W/kg", powerToWeight);
    ui::specBar("Power to weight", static_cast<float>(powerToWeight / 400.0), text);
    std::snprintf(text, sizeof(text), "%d-speed", car.gearCount);
    ui::specBar("Gearbox", maxGears > 0 ? static_cast<float>(car.gearCount) / static_cast<float>(maxGears) : 0.0f, text);
    ImGui::Spacing();
    ImGui::TextDisabled("Wheelbase %.2f m    Track %.2f m", car.wheelbaseM, car.trackWidthM);
}

void SessionUI::drawCarSelect(SessionState& state) {
    const CarCatalog& cars = CarCatalog::instance();
    const ImGuiIO& io = ImGui::GetIO();
    const float W = io.DisplaySize.x;
    const float H = io.DisplaySize.y;

    ui::dimBackground(0.35f);
    beginScreen("##car_select");
    screenTitle("SELECT CAR", "STEP 1 OF 2");

    const float stripH = 140.0f;
    const float stripY = H - 92.0f - 24.0f - stripH;
    const float panelW = 440.0f;
    const CarSpec* selected = cars.find(state.selection.carId);

    beginPanel("##car_specs", ImVec2(W - 56.0f - panelW, 100.0f), ImVec2(panelW, stripY - 100.0f - 16.0f));
    if (selected != nullptr) {
        drawCarSpecs(*selected);
        drawSkinPicker(state, *selected);
        drawSetupPanel(*selected);
    } else {
        ImGui::TextDisabled("No cars installed.");
    }
    endPanel();

    // Card strip.
    ImGui::SetCursorPos(ImVec2(56.0f, stripY));
    ImGui::BeginChild("##car_strip", ImVec2(W - 112.0f, stripH + 18.0f), ImGuiChildFlags_NavFlattened,
                      ImGuiWindowFlags_HorizontalScrollbar);
    for (const CarSpec& car : cars.cars()) {
        ImGui::PushID(car.ref().c_str());
        const bool isSelected = car.ref() == state.selection.carId;
        bool focused = false;
        if (ui::cardButton("##card", ImVec2(270.0f, stripH - 8.0f), isSelected, &focused) || focused) {
            selectCar(state, car);
        }
        const ImVec2 a = ImGui::GetItemRectMin();
        const ImVec2 b = ImGui::GetItemRectMax();
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(ImVec2(a.x + 14.0f, a.y + 14.0f), ImVec2(a.x + 22.0f, a.y + 14.0f + 56.0f),
                            ImGui::GetColorU32(ImVec4(car.bodyColor.x, car.bodyColor.y, car.bodyColor.z, 1.0f)), 3.0f);
        drawText(ImVec2(a.x + 34.0f, a.y + 12.0f), ImGui::GetFontSize() * 0.9f, IM_COL32(150, 156, 168, 255),
                 car.manufacturer.c_str());
        drawText(ImVec2(a.x + 34.0f, a.y + 34.0f), 26.0f, IM_COL32(240, 242, 246, 255), car.model.c_str());
        drawText(ImVec2(a.x + 16.0f, a.y + 74.0f), ImGui::GetFontSize() * 0.9f, IM_COL32(250, 107, 26, 255),
                 car.category.c_str());
        char line[64];
        std::snprintf(line, sizeof(line), "%.0f kW   %.0f kg", car.peakPowerKw, car.massKg);
        drawText(ImVec2(a.x + 16.0f, b.y - 30.0f), ImGui::GetFontSize() * 0.9f, IM_COL32(190, 195, 205, 255), line);
        if (isSelected && focusPending_) {
            ImGui::SetKeyboardFocusHere(-1);
            ImGui::SetScrollHereX(0.5f);
            focusPending_ = false;
        }
        ImGui::PopID();
        ImGui::SameLine();
    }
    ImGui::EndChild();

    const int nav = footer("BACK", "NEXT: TRACK");
    if (nav < 0) {
        state.screen = GameScreen::MainMenu;
    } else if (nav > 0) {
        state.screen = GameScreen::TrackSelect;
    }
    hintBar("Left/Right  Choose car     Enter  Next     Esc  Back     Right mouse  Rotate");
    ImGui::End();
}

void SessionUI::drawTrackSelect(SessionState& state) {
    const TrackCatalog& tracks = TrackCatalog::instance();
    const ImGuiIO& io = ImGui::GetIO();
    const float W = io.DisplaySize.x;
    const float H = io.DisplaySize.y;

    ui::dimBackground(0.55f);
    beginScreen("##track_select");
    screenTitle("SELECT TRACK", "STEP 2 OF 2");

    const float stripH = 140.0f;
    const float stripY = H - 92.0f - 24.0f - stripH;
    const TrackSpec* selected = tracks.find(state.selection.trackId);

    // Details panel (left) with the large minimap, options on the right.
    const float panelH = stripY - 100.0f - 16.0f;
    beginPanel("##track_details", ImVec2(56.0f, 100.0f), ImVec2(W - 112.0f, panelH));
    if (selected != nullptr) {
        const TrackSpec& track = *selected;
        const float mapSide = std::min(panelH - 40.0f, 330.0f);
        const ImVec2 mapPos = ImGui::GetCursorScreenPos();
        drawMinimapAt(track, mapPos, ImVec2(mapSide * 1.3f, mapSide), true);
        ImGui::Dummy(ImVec2(mapSide * 1.3f, mapSide));
        ImGui::SameLine(0.0f, 28.0f);

        ImGui::BeginGroup();
        ImGui::PushFont(nullptr, 32.0f);
        ImGui::TextUnformatted(track.name.c_str());
        ImGui::PopFont();
        ImGui::PushStyleColor(ImGuiCol_Text, ui::kTextDim);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + std::min(520.0f, W * 0.30f));
        ImGui::TextWrapped("%s", track.description.c_str());
        ImGui::PopTextWrapPos();
        ImGui::PopStyleColor();
        ImGui::Spacing();
        char text[48];
        std::snprintf(text, sizeof(text), "%.0f m", track.lengthMeters);
        ImGui::TextDisabled("Length");
        ImGui::SameLine(110.0f);
        ImGui::TextUnformatted(text);
        std::snprintf(text, sizeof(text), "%.1f m", track.widthMeters);
        ImGui::TextDisabled("Width");
        ImGui::SameLine(110.0f);
        ImGui::TextUnformatted(text);
        ImGui::EndGroup();

        ImGui::SameLine(0.0f, 48.0f);
        ImGui::BeginGroup();
        const float comboW = 260.0f;
        ImGui::TextDisabled("Layout");
        ImGui::SetNextItemWidth(comboW);
        if (ImGui::BeginCombo("##layout", track.variants.empty() ? "Full circuit"
                                                                  : track.variants[std::min<std::size_t>(
                                                                                       static_cast<std::size_t>(variantIndex_),
                                                                                       track.variants.size() - 1)]
                                                                        .c_str())) {
            for (std::size_t i = 0; i < track.variants.size(); ++i) {
                if (ImGui::Selectable(track.variants[i].c_str(), i == static_cast<std::size_t>(variantIndex_))) {
                    variantIndex_ = static_cast<int>(i);
                }
            }
            ImGui::EndCombo();
        }

        // Game mode: only Practice exists today; the rest are listed but disabled.
        const Choice& mode = choiceById(kModes, state.selection.modeId);
        ImGui::TextDisabled("Game mode");
        ImGui::SetNextItemWidth(comboW);
        if (ImGui::BeginCombo("##mode", mode.label)) {
            for (const Choice& c : kModes) {
                ImGui::BeginDisabled(!c.available);
                if (ImGui::Selectable(c.label, state.selection.modeId == c.id)) {
                    state.selection.modeId = c.id;
                }
                if (!c.available && c.note[0] != '\0') {
                    ImGui::SameLine();
                    ImGui::TextDisabled("(%s)", c.note);
                }
                ImGui::EndDisabled();
            }
            ImGui::EndCombo();
        }

        // Weather and time-of-day: declared but not simulated.
        ImGui::BeginDisabled(true);
        ImGui::TextDisabled("Weather / time of day");
        ImGui::SetNextItemWidth(comboW);
        if (ImGui::BeginCombo("##weather", choiceById(kWeather, state.selection.weatherId).label)) {
            ImGui::EndCombo();
        }
        ImGui::EndDisabled();
        ImGui::EndGroup();
    } else {
        ImGui::TextDisabled("No circuits installed.");
    }
    endPanel();

    // Card strip.
    ImGui::SetCursorPos(ImVec2(56.0f, stripY));
    ImGui::BeginChild("##track_strip", ImVec2(W - 112.0f, stripH + 18.0f), ImGuiChildFlags_NavFlattened,
                      ImGuiWindowFlags_HorizontalScrollbar);
    for (const TrackSpec& track : tracks.tracks()) {
        ImGui::PushID(track.id.c_str());
        const bool isSelected = track.id == state.selection.trackId;
        bool focused = false;
        if (ui::cardButton("##card", ImVec2(250.0f, stripH - 8.0f), isSelected, &focused) || focused) {
            if (!isSelected) {
                state.selection.trackId = track.id;
                variantIndex_ = 0;
            }
        }
        const ImVec2 a = ImGui::GetItemRectMin();
        drawMinimapAt(track, ImVec2(a.x + 12.0f, a.y + 12.0f), ImVec2(226.0f, 70.0f), false);
        drawText(ImVec2(a.x + 16.0f, a.y + 84.0f), 20.0f, IM_COL32(240, 242, 246, 255), track.name.c_str());
        char line[48];
        std::snprintf(line, sizeof(line), "%.0f m", track.lengthMeters);
        drawText(ImVec2(a.x + 16.0f, a.y + 108.0f), ImGui::GetFontSize() * 0.9f, IM_COL32(190, 195, 205, 255), line);
        if (isSelected && focusPending_) {
            ImGui::SetKeyboardFocusHere(-1);
            ImGui::SetScrollHereX(0.5f);
            focusPending_ = false;
        }
        ImGui::PopID();
        ImGui::SameLine();
    }
    ImGui::EndChild();

    const int nav = footer("BACK: CAR", "NEXT: READY");
    if (nav < 0) {
        state.screen = GameScreen::Garage;
    } else if (nav > 0) {
        state.screen = GameScreen::Summary;
    }
    hintBar("Left/Right  Choose track     Enter  Next     Esc  Back");
    ImGui::End();
}

void SessionUI::drawSummary(SessionState& state, bool haveWheel, Action& action) {
    const CarSpec* car = CarCatalog::instance().find(state.selection.carId);
    const TrackSpec* track = TrackCatalog::instance().find(state.selection.trackId);
    const Choice& mode = choiceById(kModes, state.selection.modeId);
    const Choice& weather = choiceById(kWeather, state.selection.weatherId);
    const Choice& timeOfDay = choiceById(kTimeOfDay, state.selection.timeOfDayId);
    const ImGuiIO& io = ImGui::GetIO();

    beginScreen("##summary");
    screenTitle("READY TO DRIVE", nullptr);

    const ImVec2 size(620.0f, 400.0f);
    beginPanel("##summary_panel", ImVec2((io.DisplaySize.x - size.x) * 0.5f, (io.DisplaySize.y - size.y) * 0.5f - 20.0f),
               size);
    if (ImGui::BeginTable("summary", 2, ImGuiTableFlags_SizingStretchProp)) {
        const auto row = [](const char* key, const char* value) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextDisabled("%s", key);
            ImGui::TableSetColumnIndex(1);
            ImGui::TextUnformatted(value);
        };
        row("Car", car != nullptr ? carName(*car).c_str() : "none");
        row("Track", track != nullptr ? track->name.c_str() : "none");
        row("Mode", mode.label);
        row("Weather", weather.label);
        row("Time", timeOfDay.label);
        row("Controls", state.controlsConfigured ? "configured" : "keyboard only");
        char aids[64];
        std::snprintf(aids, sizeof(aids), "%s %s %s", state.abs ? "ABS" : "-", state.tcs ? "TCS" : "-",
                      state.esc ? "ESC" : "-");
        row("Driver aids", aids);
        ImGui::EndTable();
    }

    if (!state.controlsConfigured) {
        ImGui::Spacing();
        ImGui::TextWrapped("No wheel has been set up yet. You can drive with the keyboard, or configure your "
                           "controls now.");
        ImGui::BeginDisabled(!haveWheel);
        if (ImGui::Button("Configure controls")) {
            openControlsWizard();
        }
        ImGui::EndDisabled();
    }
    endPanel();

    const int nav = footer("BACK: TRACK", "DRIVE");
    if (nav < 0) {
        state.screen = GameScreen::TrackSelect;
    } else if (nav > 0) {
        action = Action::StartDrive;
    }
    if (focusPending_) {
        focusPending_ = false;
    }
    hintBar("Enter  Drive     Esc  Back");
    ImGui::End();
}

void SessionUI::drawSettingsPanel(SessionState& state) {
    GameSettings& s = state.settings;
    if (ImGui::BeginTabBar("##settings_tabs")) {
        if (ImGui::BeginTabItem("Video")) {
            ImGui::Spacing();
            ImGui::Checkbox("Fullscreen", &s.fullscreen);
            ImGui::BeginDisabled(s.fullscreen);
            char label[32];
            std::snprintf(label, sizeof(label), "%d x %d", s.windowWidth, s.windowHeight);
            ImGui::SetNextItemWidth(260.0f);
            if (ImGui::BeginCombo("Window size", label)) {
                for (const Resolution& r : kResolutions) {
                    char entry[32];
                    std::snprintf(entry, sizeof(entry), "%d x %d", r.width, r.height);
                    const bool current = r.width == s.windowWidth && r.height == s.windowHeight;
                    if (ImGui::Selectable(entry, current)) {
                        s.windowWidth = r.width;
                        s.windowHeight = r.height;
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
            ImGui::Checkbox("Vertical sync", &s.vsync);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Graphics")) {
            ImGui::Spacing();
            ImGui::SetNextItemWidth(260.0f);
            if (ImGui::BeginCombo("Quality", graphicsQualityName(s.quality))) {
                for (int q = 0; q <= static_cast<int>(GraphicsQuality::Ultra); ++q) {
                    const GraphicsQuality quality = static_cast<GraphicsQuality>(q);
                    if (ImGui::Selectable(graphicsQualityName(quality), quality == s.quality)) {
                        s.quality = quality;
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::TextDisabled("The preset is saved; the renderer does not read it yet.");
            ImGui::Checkbox("Reduced motion", &state.reducedMotion);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Audio")) {
            ImGui::Spacing();
            int percent = static_cast<int>(std::lround(s.masterVolume * 100.0f));
            ImGui::SetNextItemWidth(320.0f);
            if (ImGui::SliderInt("Master volume", &percent, 0, 100, "%d%%")) {
                s.masterVolume = static_cast<float>(percent) / 100.0f;
            }
            ImGui::TextDisabled("Saved as audio.master_volume; mixing reads it when audio output is wired.");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Gameplay")) {
            ImGui::Spacing();
            ImGui::TextDisabled("Speed unit");
            if (chip("km/h", s.speedUnit == SpeedUnit::Kmh)) {
                s.speedUnit = SpeedUnit::Kmh;
            }
            ImGui::SameLine();
            if (chip("mph", s.speedUnit == SpeedUnit::Mph)) {
                s.speedUnit = SpeedUnit::Mph;
            }
            ImGui::Spacing();
            ImGui::SeparatorText("Driver aids");
            ImGui::Checkbox("ABS (anti-lock brakes)", &state.abs);
            ImGui::Checkbox("TCS (traction control)", &state.tcs);
            ImGui::Checkbox("ESC (stability control)", &state.esc);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
}

void SessionUI::drawControlsPanel(bool haveWheel) {
    ImGui::SeparatorText("Keyboard");
    if (ImGui::BeginTable("bindings", 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg)) {
        const auto row = [](const char* action, const char* keys) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(action);
            ImGui::TableSetColumnIndex(1);
            ImGui::TextColored(ui::kAccent, "%s", keys);
        };
        row("Throttle", "W / Up");
        row("Brake / reverse", "S / Down");
        row("Steer left / right", "A D / Left Right");
        row("Handbrake", "Space");
        row("Change camera", "C");
        row("Pause menu", "Esc");
        ImGui::EndTable();
    }
    ImGui::Spacing();
    ImGui::SeparatorText("Wheel and pedals");
    if (haveWheel) {
        ImGui::TextWrapped("Run the setup wizard to detect your wheel, calibrate it and map the buttons.");
        if (ImGui::Button("Run wheel setup")) {
            openControlsWizard();
        }
    } else {
        ImGui::TextDisabled("No input device support available.");
    }
}

void SessionUI::drawSettingsScreen(SessionState& state) {
    const ImGuiIO& io = ImGui::GetIO();
    ui::dimBackground(0.6f);
    beginScreen("##settings");
    screenTitle("SETTINGS", nullptr);
    const ImVec2 size(std::min(900.0f, io.DisplaySize.x - 112.0f), io.DisplaySize.y - 260.0f);
    beginPanel("##settings_panel", ImVec2((io.DisplaySize.x - size.x) * 0.5f, 100.0f), size);
    drawSettingsPanel(state);
    endPanel();
    if (footer("BACK", "MAIN MENU") != 0) {
        state.screen = GameScreen::MainMenu;
    }
    hintBar("Esc  Back");
    ImGui::End();
}

void SessionUI::drawControlsScreen(SessionState& state, bool haveWheel) {
    const ImGuiIO& io = ImGui::GetIO();
    ui::dimBackground(0.6f);
    beginScreen("##controls");
    screenTitle("CONTROLS", nullptr);
    const ImVec2 size(std::min(900.0f, io.DisplaySize.x - 112.0f), io.DisplaySize.y - 260.0f);
    beginPanel("##controls_panel", ImVec2((io.DisplaySize.x - size.x) * 0.5f, 100.0f), size);
    drawControlsPanel(haveWheel);
    endPanel();
    if (footer("BACK", "MAIN MENU") != 0) {
        state.screen = GameScreen::MainMenu;
    }
    hintBar("Esc  Back");
    ImGui::End();
}

void SessionUI::drawPause(SessionState& state, bool haveWheel, Action& action) {
    const ImGuiIO& io = ImGui::GetIO();
    ui::dimBackground(0.62f);
    // Above the developer panels, and modal: they must not take clicks.
    if (focusPending_) {
        ImGui::SetNextWindowFocus();
    }
    beginScreen("##pause", true);

    if (ui::backPressed()) {
        if (pauseView_ == PauseView::Menu) {
            state.paused = false;
        } else {
            pauseView_ = PauseView::Menu;
            focusPending_ = true;
        }
    }

    if (pauseView_ == PauseView::Menu) {
        const ImVec2 size(440.0f, 470.0f);
        beginPanel("##pause_panel", ImVec2((io.DisplaySize.x - size.x) * 0.5f, (io.DisplaySize.y - size.y) * 0.5f), size);
        ImGui::PushFont(nullptr, 44.0f);
        ImGui::TextUnformatted("PAUSED");
        ImGui::PopFont();
        ImGui::Spacing();
        const ImVec2 button(ImGui::GetContentRegionAvail().x, 54.0f);
        if (focusPending_) {
            ImGui::SetKeyboardFocusHere();
            focusPending_ = false;
        }
        if (ui::menuButton("RESUME", button, true)) {
            state.paused = false;
        }
        if (ui::menuButton("RESTART", button)) {
            action = Action::Restart;
        }
        if (ui::menuButton("SETTINGS", button)) {
            pauseView_ = PauseView::Settings;
        }
        if (ui::menuButton("CONTROLS", button)) {
            pauseView_ = PauseView::Controls;
        }
        if (ui::menuButton("MAIN MENU", button)) {
            action = Action::BackToMenu;
        }
        endPanel();
        hintBar("Esc  Resume");
    } else {
        const ImVec2 size(std::min(900.0f, io.DisplaySize.x - 112.0f), io.DisplaySize.y - 260.0f);
        const bool settings = pauseView_ == PauseView::Settings;
        screenTitle(settings ? "SETTINGS" : "CONTROLS", nullptr);
        beginPanel("##pause_sub", ImVec2((io.DisplaySize.x - size.x) * 0.5f, 100.0f), size);
        if (settings) {
            drawSettingsPanel(state);
        } else {
            drawControlsPanel(haveWheel);
        }
        endPanel();
        // Back returns to the pause menu, Resume leaves it.
        const int nav = footer("BACK", "RESUME");
        if (nav < 0) {
            pauseView_ = PauseView::Menu;
            focusPending_ = true;
        } else if (nav > 0) {
            state.paused = false;
        }
        hintBar("Esc  Back");
    }
    ImGui::End();
}

} // namespace sim::app
