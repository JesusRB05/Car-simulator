// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "drive/Hud.hpp"

#include <imgui.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>

#include "drive/LapTimer.hpp"

namespace sim::app::drive {

namespace {

const ImU32 kPanel = IM_COL32(12, 14, 20, 170);
const ImU32 kPanelEdge = IM_COL32(255, 255, 255, 40);
const ImU32 kText = IM_COL32(240, 242, 246, 255);
const ImU32 kDim = IM_COL32(150, 156, 168, 255);
const ImU32 kGreen = IM_COL32(60, 220, 110, 255);
const ImU32 kRed = IM_COL32(240, 70, 60, 255);
const ImU32 kYellow = IM_COL32(250, 205, 50, 255);
const ImU32 kPurple = IM_COL32(190, 90, 255, 255);
const ImU32 kBlue = IM_COL32(70, 150, 255, 255);

struct Canvas {
    ImDrawList* list = nullptr;
    ImFont* font = nullptr;
    float unit = 1.0f; // pixels per design pixel (1080p reference)

    float size(float design) const { return design * unit; }

    ImVec2 measure(const std::string& text, float designSize) const {
        return font->CalcTextSizeA(size(designSize), FLT_MAX, 0.0f, text.c_str());
    }

    // `anchor`: 0 = left, 0.5 = centre, 1 = right of `pos`.
    void text(ImVec2 pos, float designSize, ImU32 colour, const std::string& text, float anchor = 0.0f) const {
        const ImVec2 extent = measure(text, designSize);
        const ImVec2 origin(pos.x - extent.x * anchor, pos.y);
        list->AddText(font, size(designSize), ImVec2(origin.x + 1.5f * unit, origin.y + 1.5f * unit),
                      IM_COL32(0, 0, 0, 150), text.c_str());
        list->AddText(font, size(designSize), origin, colour, text.c_str());
    }

    void panel(ImVec2 min, ImVec2 max) const {
        list->AddRectFilled(min, max, kPanel, size(8.0f));
        list->AddRect(min, max, kPanelEdge, size(8.0f));
    }
};

ImU32 ratingColour(SectorRating rating) {
    switch (rating) {
    case SectorRating::Purple:
        return kPurple;
    case SectorRating::Green:
        return kGreen;
    case SectorRating::Yellow:
        return kYellow;
    case SectorRating::None:
        break;
    }
    return kDim;
}

const char* gearText(int gear) {
    static const char* labels[] = {"R", "N", "1", "2", "3", "4", "5", "6", "7", "8"};
    return labels[std::clamp(gear + 1, 0, 9)];
}

// A vertical pedal bar filled from the bottom.
void pedal(const Canvas& c, ImVec2 min, float width, float height, double value, ImU32 colour, const char* label) {
    const ImVec2 max(min.x + c.size(width), min.y + c.size(height));
    c.list->AddRectFilled(min, max, IM_COL32(0, 0, 0, 150), c.size(4.0f));
    const float fill = c.size(height) * static_cast<float>(std::clamp(value, 0.0, 1.0));
    c.list->AddRectFilled(ImVec2(min.x, max.y - fill), max, colour, c.size(4.0f));
    c.list->AddRect(min, max, kPanelEdge, c.size(4.0f));
    c.text(ImVec2(0.5f * (min.x + max.x), max.y + c.size(3.0f)), 14.0f, kDim, label, 0.5f);
}

} // namespace

void Hud::setCourse(std::vector<glm::vec2> centreline, glm::vec2 startLine) {
    course_ = std::move(centreline);
    startLine_ = startLine;
    if (course_.empty()) {
        return;
    }
    boundsMin_ = boundsMax_ = course_.front();
    for (const glm::vec2& point : course_) {
        boundsMin_ = glm::min(boundsMin_, point);
        boundsMax_ = glm::max(boundsMax_, point);
    }
}

void Hud::draw(const HudFrame& f) const {
    if (!visible_) {
        return;
    }
    const ImGuiIO& io = ImGui::GetIO();
    if (io.DisplaySize.x < 64.0f || io.DisplaySize.y < 64.0f) {
        return;
    }
    Canvas c;
    c.list = ImGui::GetBackgroundDrawList();
    c.font = ImGui::GetFont();
    c.unit = std::clamp(io.DisplaySize.y / 1080.0f, 0.5f, 3.0f);
    const float w = io.DisplaySize.x;
    const float h = io.DisplaySize.y;
    const float margin = c.size(24.0f);

    // --- Bottom centre: shift lights, RPM bar, gear and speed ----------------
    {
        const float panelW = c.size(520.0f);
        const float panelH = c.size(190.0f);
        const ImVec2 min(0.5f * (w - panelW), h - margin - panelH);
        const ImVec2 max(min.x + panelW, min.y + panelH);
        c.panel(min, max);

        const double fraction = f.limitRpm > 0.0 ? std::clamp(f.rpm / f.limitRpm, 0.0, 1.0) : 0.0;
        // Shift lights: 8 LEDs between 78 % and the limiter.
        constexpr int kLeds = 8;
        const bool limiter = fraction > 0.985;
        const bool blink = std::fmod(f.simTime, 0.12) < 0.06;
        for (int i = 0; i < kLeds; ++i) {
            const double threshold = 0.78 + 0.20 * (static_cast<double>(i) / kLeds);
            const bool lit = fraction >= threshold && (!limiter || blink);
            ImU32 colour = i < 3 ? kGreen : (i < 6 ? kRed : kBlue);
            if (!lit) {
                colour = IM_COL32(50, 54, 64, 255);
            }
            const float cx = min.x + 0.5f * panelW + (i - 0.5f * (kLeds - 1)) * c.size(34.0f);
            c.list->AddCircleFilled(ImVec2(cx, min.y + c.size(22.0f)), c.size(11.0f), colour);
        }

        // RPM bar with a red zone over the last 12 %.
        const ImVec2 barMin(min.x + c.size(24.0f), min.y + c.size(46.0f));
        const ImVec2 barMax(max.x - c.size(24.0f), barMin.y + c.size(16.0f));
        c.list->AddRectFilled(barMin, barMax, IM_COL32(0, 0, 0, 160), c.size(3.0f));
        const float span = barMax.x - barMin.x;
        const float filled = span * static_cast<float>(fraction);
        const float redStart = span * 0.88f;
        c.list->AddRectFilled(barMin, ImVec2(barMin.x + std::min(filled, redStart), barMax.y), kBlue, c.size(3.0f));
        if (filled > redStart) {
            c.list->AddRectFilled(ImVec2(barMin.x + redStart, barMin.y), ImVec2(barMin.x + filled, barMax.y), kRed,
                                  c.size(3.0f));
        }
        for (int tick = 1; tick < 8; ++tick) {
            const float x = barMin.x + span * (tick / 8.0f);
            c.list->AddLine(ImVec2(x, barMax.y - c.size(5.0f)), ImVec2(x, barMax.y), IM_COL32(255, 255, 255, 90));
        }
        char rpmText[32];
        std::snprintf(rpmText, sizeof(rpmText), "%.0f rpm", f.rpm);
        c.text(ImVec2(max.x - c.size(24.0f), barMax.y + c.size(4.0f)), 16.0f, kDim, rpmText, 1.0f);

        // Gear (large) and speed.
        const std::string gear = gearText(f.gear);
        c.text(ImVec2(min.x + 0.30f * panelW, min.y + c.size(76.0f)), 96.0f, f.shifting ? kYellow : kText, gear, 0.5f);
        const double speed = std::abs(f.speed) * (mph_ ? 2.2369362920544 : 3.6);
        char speedText[16];
        std::snprintf(speedText, sizeof(speedText), "%.0f", speed);
        c.text(ImVec2(min.x + 0.68f * panelW, min.y + c.size(72.0f)), 84.0f, kText, speedText, 0.5f);
        c.text(ImVec2(min.x + 0.68f * panelW, min.y + c.size(150.0f)), 20.0f, kDim, mph_ ? "mph" : "km/h", 0.5f);
    }

    // --- Bottom right: pedals and steering ------------------------------------
    {
        const float panelW = c.size(210.0f);
        const float panelH = c.size(190.0f);
        const ImVec2 min(w - margin - panelW, h - margin - panelH);
        const ImVec2 max(min.x + panelW, min.y + panelH);
        c.panel(min, max);
        const float top = min.y + c.size(20.0f);
        pedal(c, ImVec2(min.x + c.size(24.0f), top), 32.0f, 110.0f, f.clutch, kBlue, "CLT");
        pedal(c, ImVec2(min.x + c.size(88.0f), top), 32.0f, 110.0f, f.brake, kRed, "BRK");
        pedal(c, ImVec2(min.x + c.size(152.0f), top), 32.0f, 110.0f, f.throttle, kGreen, "THR");

        // Steering: a bar with the wheel position as a marker, + = left.
        const float y = max.y - c.size(26.0f);
        const float x0 = min.x + c.size(20.0f);
        const float x1 = max.x - c.size(20.0f);
        c.list->AddRectFilled(ImVec2(x0, y - c.size(3.0f)), ImVec2(x1, y + c.size(3.0f)), IM_COL32(0, 0, 0, 160));
        c.list->AddLine(ImVec2(0.5f * (x0 + x1), y - c.size(8.0f)), ImVec2(0.5f * (x0 + x1), y + c.size(8.0f)), kDim);
        const float marker = 0.5f * (x0 + x1) - static_cast<float>(std::clamp(f.steer, -1.0, 1.0)) * 0.5f * (x1 - x0);
        c.list->AddCircleFilled(ImVec2(marker, y), c.size(7.0f), kText);
    }

    // --- Bottom left: G-force meter --------------------------------------------
    if (gForce_) {
        const float radius = c.size(62.0f);
        const ImVec2 centre(margin + radius + c.size(6.0f), h - margin - radius - c.size(6.0f));
        c.list->AddCircleFilled(centre, radius + c.size(6.0f), kPanel);
        c.list->AddCircle(centre, radius, kPanelEdge);
        c.list->AddCircle(centre, 0.5f * radius, kPanelEdge);
        c.list->AddLine(ImVec2(centre.x - radius, centre.y), ImVec2(centre.x + radius, centre.y), kPanelEdge);
        c.list->AddLine(ImVec2(centre.x, centre.y - radius), ImVec2(centre.x, centre.y + radius), kPanelEdge);
        // 2 g at the rim. Lateral: a left turn pushes the driver right, so the
        // dot moves right; braking moves it forward (up).
        constexpr double kRimG = 2.0;
        double dx = f.gLat / kRimG;
        double dy = -f.gLong / kRimG;
        const double length = std::hypot(dx, dy);
        if (length > 1.0) {
            dx /= length;
            dy /= length;
        }
        c.list->AddCircleFilled(
            ImVec2(centre.x + static_cast<float>(dx) * radius, centre.y + static_cast<float>(dy) * radius),
            c.size(7.0f), kYellow);
        char gText[32];
        std::snprintf(gText, sizeof(gText), "%.1f g", std::hypot(f.gLat, f.gLong));
        c.text(ImVec2(centre.x, centre.y + radius + c.size(8.0f)), 15.0f, kDim, gText, 0.5f);
    }

    // --- Bottom left, right of the G meter: damage, only once there is some ------
    if (std::any_of(f.damage.begin(), f.damage.end(), [](float d) { return d > 0.01f; })) {
        const float panelW = c.size(120.0f);
        const float panelH = c.size(168.0f);
        const ImVec2 min(margin + c.size(160.0f), h - margin - panelH);
        const ImVec2 max(min.x + panelW, min.y + panelH);
        c.panel(min, max);
        c.text(ImVec2(0.5f * (min.x + max.x), min.y + c.size(8.0f)), 16.0f, kDim, "DAMAGE", 0.5f);
        // Green when untouched, through yellow, to red.
        const auto colour = [](float severity) {
            const float s = std::clamp(severity, 0.0f, 1.0f);
            return IM_COL32(static_cast<int>(60.0f + 195.0f * std::min(1.0f, 2.0f * s)),
                            static_cast<int>(60.0f + 160.0f * std::min(1.0f, 2.0f * (1.0f - s))), 70, 230);
        };
        // A car seen from above, nose up.
        const ImVec2 a(min.x + c.size(32.0f), min.y + c.size(38.0f));
        const ImVec2 b(max.x - c.size(32.0f), max.y - c.size(14.0f));
        const float edge = c.size(14.0f);
        c.list->AddRectFilled(a, ImVec2(b.x, a.y + edge), colour(f.damage[0]));
        c.list->AddRectFilled(ImVec2(a.x, b.y - edge), b, colour(f.damage[1]));
        c.list->AddRectFilled(ImVec2(a.x, a.y + edge), ImVec2(a.x + edge, b.y - edge), colour(f.damage[2]));
        c.list->AddRectFilled(ImVec2(b.x - edge, a.y + edge), ImVec2(b.x, b.y - edge), colour(f.damage[3]));
    }

    // --- Top left: lap and sectors ------------------------------------------------
    if (f.timer != nullptr) {
        const LapTimer& t = *f.timer;
        const float panelW = c.size(330.0f);
        const float panelH = c.size(236.0f);
        const ImVec2 min(margin, margin);
        const ImVec2 max(min.x + panelW, min.y + panelH);
        c.panel(min, max);
        const float x = min.x + c.size(18.0f);
        const float xr = max.x - c.size(18.0f);
        float y = min.y + c.size(10.0f);

        char buffer[48];
        std::snprintf(buffer, sizeof(buffer), "LAP %d", t.lapNumber());
        c.text(ImVec2(x, y), 22.0f, kDim, buffer);
        const bool running = t.lapRunning();
        const bool valid = t.lapValid();
        if (running && !valid) {
            c.text(ImVec2(xr, y), 22.0f, kRed, "INVALID", 1.0f);
        }
        y += c.size(28.0f);
        const double current = t.currentLapTime(f.simTime);
        c.text(ImVec2(x, y), 54.0f, running ? (valid ? kText : kRed) : kDim, formatLapTime(running ? current : 0.0));
        y += c.size(64.0f);

        // Delta against the best lap.
        if (t.hasDelta()) {
            const double d = t.delta();
            c.text(ImVec2(xr, y - c.size(60.0f)), 28.0f, d <= 0.0 ? kGreen : kRed, formatDelta(d), 1.0f);
        }

        c.text(ImVec2(x, y), 20.0f, kDim, "LAST");
        c.text(ImVec2(xr, y), 20.0f, t.lastLapValid() ? kText : kRed, formatLapTime(t.lastLap()), 1.0f);
        y += c.size(26.0f);
        const bool bestFlash = f.bestFlashAge < 3.0 && std::fmod(f.bestFlashAge, 0.5) < 0.3;
        c.text(ImVec2(x, y), 20.0f, kDim, "BEST");
        c.text(ImVec2(xr, y), 20.0f, bestFlash ? kPurple : kText, formatLapTime(t.bestLap()), 1.0f);
        y += c.size(34.0f);

        // Sector boxes: the sectors of this lap; the ones not driven yet show
        // the previous lap dimmed.
        const int count = t.sectorCount();
        const float gap = c.size(8.0f);
        const float boxW = (xr - x - gap * (count - 1)) / static_cast<float>(count);
        const float boxH = c.size(54.0f);
        for (int i = 0; i < count; ++i) {
            const LapTimer::Sector& sector = t.sectors()[static_cast<std::size_t>(i)];
            const float bx = x + (boxW + gap) * static_cast<float>(i);
            const bool done = running && i < t.currentSector();
            const bool active = running && i == t.currentSector();
            ImU32 colour = kDim;
            if (done) {
                colour = ratingColour(sector.rating);
            } else if (!running && sector.rating != SectorRating::None) {
                colour = ratingColour(sector.rating);
            }
            c.list->AddRectFilled(ImVec2(bx, y), ImVec2(bx + boxW, y + boxH), IM_COL32(0, 0, 0, 140), c.size(4.0f));
            c.list->AddRectFilled(ImVec2(bx, y + boxH - c.size(5.0f)), ImVec2(bx + boxW, y + boxH),
                                  active ? kBlue : colour, c.size(2.0f));
            std::snprintf(buffer, sizeof(buffer), "S%d", i + 1);
            c.text(ImVec2(bx + c.size(8.0f), y + c.size(4.0f)), 16.0f, kDim, buffer);
            double sectorTime = sector.time;
            if (active) {
                // Elapsed time in this sector so far.
                double before = 0.0;
                for (int k = 0; k < i; ++k) {
                    before += t.sectors()[static_cast<std::size_t>(k)].time;
                }
                sectorTime = std::max(0.0, current - before);
            }
            c.text(ImVec2(bx + boxW * 0.5f, y + c.size(24.0f)), 20.0f, done ? colour : (active ? kText : kDim),
                   formatLapTime(sectorTime), 0.5f);
        }
    }

    // --- Top right: minimap ------------------------------------------------------------
    if (course_.size() > 2) {
        const float size = c.size(220.0f);
        const ImVec2 min(w - margin - size, margin);
        const ImVec2 max(min.x + size, min.y + size);
        c.panel(min, max);
        const float pad = c.size(16.0f);
        const glm::vec2 extent = glm::max(boundsMax_ - boundsMin_, glm::vec2(1.0f));
        const float scale = (size - 2.0f * pad) / std::max(extent.x, extent.y);
        const ImVec2 origin(min.x + 0.5f * (size - extent.x * scale), min.y + 0.5f * (size - extent.y * scale));
        // World -Z is "up" on the map, +X right: so map y grows with world z.
        const auto project = [&](const glm::vec2& p) {
            return ImVec2(origin.x + (p.x - boundsMin_.x) * scale, origin.y + (p.y - boundsMin_.y) * scale);
        };
        std::vector<ImVec2> points;
        points.reserve(course_.size() + 1);
        for (const glm::vec2& p : course_) {
            points.push_back(project(p));
        }
        points.push_back(points.front());
        c.list->AddPolyline(points.data(), static_cast<int>(points.size()), IM_COL32(0, 0, 0, 200), 0, c.size(7.0f));
        c.list->AddPolyline(points.data(), static_cast<int>(points.size()), IM_COL32(230, 232, 238, 255), 0,
                            c.size(3.5f));
        const ImVec2 line = project(startLine_);
        c.list->AddCircleFilled(line, c.size(5.0f), kYellow);
        const ImVec2 car = project(f.carPosition);
        c.list->AddCircleFilled(car, c.size(7.5f), IM_COL32(0, 0, 0, 220));
        c.list->AddCircleFilled(car, c.size(5.5f), f.offTrack ? kRed : kBlue);
    }

    // --- Centre: countdown, GO, off-track warning ----------------------------------
    const ImVec2 centre(0.5f * w, 0.22f * h);
    if (f.countdown > 0.0) {
        const int number = static_cast<int>(std::ceil(f.countdown));
        c.text(centre, 150.0f, number <= 1 ? kYellow : kText, std::to_string(number), 0.5f);
    } else if (f.sinceGo < 1.2) {
        c.text(centre, 150.0f, kGreen, "GO", 0.5f);
    } else if (f.timer != nullptr && f.timer->lapRunning() && !f.timer->lapValid() && f.offTrack) {
        c.text(centre, 44.0f, kRed, "TRACK LIMITS - LAP INVALID", 0.5f);
    }
    if (f.timer != nullptr && f.simTime - f.timer->lastSectorSetAt() < 2.5 && f.timer->lastSectorIndex() >= 0 &&
        f.countdown <= 0.0) {
        const LapTimer& t = *f.timer;
        const LapTimer::Sector& sector = t.sectors()[static_cast<std::size_t>(t.lastSectorIndex())];
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "S%d  %s", t.lastSectorIndex() + 1, formatLapTime(sector.time).c_str());
        c.text(ImVec2(centre.x, centre.y + c.size(170.0f)), 40.0f, ratingColour(sector.rating), buffer, 0.5f);
    }
}

} // namespace sim::app::drive
