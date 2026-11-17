// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "ui/Theme.hpp"

#include <algorithm>
#include <filesystem>

namespace sim::app::ui {
namespace {

constexpr float kBaseFontSize = 19.0f;

ImVec4 withAlpha(ImVec4 c, float a) {
    c.w = a;
    return c;
}

void loadFont() {
    ImGuiIO& io = ImGui::GetIO();
    // Prefer a clean system UI font; the bundled bitmap font is the fallback.
    const char* candidates[] = {
        "C:\\Windows\\Fonts\\bahnschrift.ttf",
        "C:\\Windows\\Fonts\\segoeui.ttf",
    };
    for (const char* path : candidates) {
        std::error_code ec;
        if (std::filesystem::exists(path, ec) && io.Fonts->AddFontFromFileTTF(path, kBaseFontSize) != nullptr) {
            return;
        }
    }
    ImFontConfig config;
    config.SizePixels = kBaseFontSize;
    io.Fonts->AddFontDefault(&config);
}

} // namespace

void applyTheme() {
    loadFont();

    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowPadding = ImVec2(18.0f, 16.0f);
    s.FramePadding = ImVec2(14.0f, 8.0f);
    s.ItemSpacing = ImVec2(12.0f, 10.0f);
    s.ItemInnerSpacing = ImVec2(10.0f, 6.0f);
    s.ScrollbarSize = 14.0f;
    s.GrabMinSize = 18.0f;
    s.WindowRounding = 10.0f;
    s.ChildRounding = 8.0f;
    s.FrameRounding = 7.0f;
    s.PopupRounding = 8.0f;
    s.ScrollbarRounding = 8.0f;
    s.GrabRounding = 7.0f;
    s.TabRounding = 7.0f;
    s.WindowBorderSize = 0.0f;
    s.FrameBorderSize = 0.0f;
    s.PopupBorderSize = 1.0f;
    s.WindowTitleAlign = ImVec2(0.0f, 0.5f);
    s.SeparatorTextBorderSize = 2.0f;

    ImVec4* c = s.Colors;
    const ImVec4 bg(0.075f, 0.082f, 0.10f, 0.96f);
    const ImVec4 frame(0.14f, 0.15f, 0.18f, 1.0f);
    c[ImGuiCol_Text] = ImVec4(0.93f, 0.94f, 0.96f, 1.0f);
    c[ImGuiCol_TextDisabled] = kTextDim;
    c[ImGuiCol_WindowBg] = bg;
    c[ImGuiCol_ChildBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
    c[ImGuiCol_PopupBg] = ImVec4(0.09f, 0.10f, 0.12f, 0.98f);
    c[ImGuiCol_Border] = ImVec4(0.25f, 0.27f, 0.32f, 0.8f);
    c[ImGuiCol_FrameBg] = frame;
    c[ImGuiCol_FrameBgHovered] = ImVec4(0.20f, 0.21f, 0.25f, 1.0f);
    c[ImGuiCol_FrameBgActive] = ImVec4(0.24f, 0.25f, 0.30f, 1.0f);
    c[ImGuiCol_TitleBg] = ImVec4(0.06f, 0.065f, 0.08f, 1.0f);
    c[ImGuiCol_TitleBgActive] = ImVec4(0.10f, 0.11f, 0.13f, 1.0f);
    c[ImGuiCol_TitleBgCollapsed] = ImVec4(0.06f, 0.065f, 0.08f, 0.8f);
    c[ImGuiCol_MenuBarBg] = frame;
    c[ImGuiCol_ScrollbarBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.2f);
    c[ImGuiCol_ScrollbarGrab] = ImVec4(0.30f, 0.32f, 0.37f, 1.0f);
    c[ImGuiCol_ScrollbarGrabHovered] = kAccentDim;
    c[ImGuiCol_ScrollbarGrabActive] = kAccent;
    c[ImGuiCol_CheckMark] = kAccent;
    c[ImGuiCol_SliderGrab] = kAccent;
    c[ImGuiCol_SliderGrabActive] = ImVec4(1.0f, 0.55f, 0.25f, 1.0f);
    c[ImGuiCol_Button] = ImVec4(0.17f, 0.18f, 0.22f, 1.0f);
    c[ImGuiCol_ButtonHovered] = kAccentDim;
    c[ImGuiCol_ButtonActive] = kAccent;
    c[ImGuiCol_Header] = withAlpha(kAccentDim, 0.55f);
    c[ImGuiCol_HeaderHovered] = withAlpha(kAccentDim, 0.85f);
    c[ImGuiCol_HeaderActive] = kAccent;
    c[ImGuiCol_Separator] = ImVec4(0.25f, 0.27f, 0.32f, 0.8f);
    c[ImGuiCol_SeparatorHovered] = kAccentDim;
    c[ImGuiCol_SeparatorActive] = kAccent;
    c[ImGuiCol_ResizeGrip] = withAlpha(kAccent, 0.25f);
    c[ImGuiCol_ResizeGripHovered] = withAlpha(kAccent, 0.6f);
    c[ImGuiCol_ResizeGripActive] = kAccent;
    c[ImGuiCol_Tab] = frame;
    c[ImGuiCol_TabHovered] = kAccentDim;
    c[ImGuiCol_TabSelected] = kAccent;
    c[ImGuiCol_TabDimmed] = frame;
    c[ImGuiCol_TabDimmedSelected] = kAccentDim;
    c[ImGuiCol_TableHeaderBg] = frame;
    c[ImGuiCol_TableBorderStrong] = ImVec4(0.25f, 0.27f, 0.32f, 1.0f);
    c[ImGuiCol_TableBorderLight] = ImVec4(0.18f, 0.19f, 0.23f, 1.0f);
    c[ImGuiCol_TextSelectedBg] = withAlpha(kAccent, 0.35f);
    c[ImGuiCol_NavCursor] = kAccent;
    c[ImGuiCol_NavWindowingHighlight] = kAccent;
    c[ImGuiCol_PlotLines] = kAccent;
    c[ImGuiCol_PlotHistogram] = kAccent;
}

bool menuButton(const char* label, ImVec2 size, bool primary) {
    ImGui::PushStyleColor(ImGuiCol_Button, primary ? withAlpha(kAccent, 0.90f) : ImVec4(0.0f, 0.0f, 0.0f, 0.35f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, primary ? kAccent : ImVec4(1.0f, 1.0f, 1.0f, 0.10f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, primary ? ImVec4(1.0f, 0.55f, 0.25f, 1.0f) : withAlpha(kAccent, 0.5f));
    ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.0f, 0.5f));
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(26.0f, 8.0f));
    ImGui::PushFont(nullptr, 26.0f);
    const bool pressed = ImGui::Button(label, size);
    ImGui::PopFont();
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(3);

    if (ImGui::IsItemHovered() || ImGui::IsItemFocused()) {
        const ImVec2 a = ImGui::GetItemRectMin();
        const ImVec2 b = ImGui::GetItemRectMax();
        ImGui::GetWindowDrawList()->AddRectFilled(a, ImVec2(a.x + 6.0f, b.y), ImGui::GetColorU32(kAccent), 3.0f);
    }
    return pressed;
}

void specBar(const char* label, float value01, const char* text) {
    value01 = std::clamp(value01, 0.0f, 1.0f);
    const float width = ImGui::GetContentRegionAvail().x;
    ImDrawList* draw = ImGui::GetWindowDrawList();

    ImGui::TextUnformatted(label);
    ImGui::SameLine(width - ImGui::CalcTextSize(text).x);
    ImGui::TextDisabled("%s", text);

    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float h = 8.0f;
    draw->AddRectFilled(p, ImVec2(p.x + width, p.y + h), IM_COL32(40, 43, 52, 255), 4.0f);
    if (value01 > 0.0f) {
        draw->AddRectFilled(p, ImVec2(p.x + width * value01, p.y + h), ImGui::GetColorU32(kAccent), 4.0f);
    }
    ImGui::Dummy(ImVec2(width, h + 4.0f));
}

bool cardButton(const char* id, ImVec2 size, bool selected, bool* focused) {
    ImGui::PushStyleColor(ImGuiCol_Button, selected ? withAlpha(kAccentDim, 0.55f) : ImVec4(0.10f, 0.11f, 0.14f, 0.92f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, selected ? withAlpha(kAccent, 0.45f) : ImVec4(0.18f, 0.19f, 0.23f, 0.95f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, withAlpha(kAccent, 0.6f));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 10.0f);
    bool pressed = ImGui::Button(id, size);
    ImGui::PopStyleVar();
    ImGui::PopStyleColor(3);

    const bool isFocused = ImGui::IsItemFocused();
    if (focused != nullptr) {
        *focused = isFocused;
    }
    if (selected || isFocused) {
        ImGui::GetWindowDrawList()->AddRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), ImGui::GetColorU32(kAccent),
                                            10.0f, 0, selected ? 3.0f : 2.0f);
    }
    return pressed;
}

void dimBackground(float alpha) {
    const ImGuiIO& io = ImGui::GetIO();
    ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(0.0f, 0.0f), io.DisplaySize,
                                                  ImGui::GetColorU32(ImVec4(0.0f, 0.0f, 0.0f, alpha)));
}

void sideGradient(float widthFraction, float alpha) {
    const ImGuiIO& io = ImGui::GetIO();
    const ImU32 dark = ImGui::GetColorU32(ImVec4(0.02f, 0.025f, 0.035f, alpha));
    const ImU32 clear = ImGui::GetColorU32(ImVec4(0.02f, 0.025f, 0.035f, 0.0f));
    ImGui::GetBackgroundDrawList()->AddRectFilledMultiColor(ImVec2(0.0f, 0.0f),
                                                            ImVec2(io.DisplaySize.x * widthFraction, io.DisplaySize.y),
                                                            dark, clear, clear, dark);
}

bool backPressed() {
    if (ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel)) {
        return false;
    }
    return ImGui::IsKeyPressed(ImGuiKey_Escape, false) || ImGui::IsKeyPressed(ImGuiKey_GamepadFaceRight, false);
}

} // namespace sim::app::ui
