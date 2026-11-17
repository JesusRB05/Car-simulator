// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "drive/LapTimer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <utility>

namespace sim::app::drive {

namespace {

constexpr double kEpsilon = 1.0e-9;

bool finitePositive(double value) {
    return std::isfinite(value) && value > 0.0;
}

} // namespace

std::string LapRecords::serialize() const {
    std::ostringstream out;
    out.precision(9);
    out << "laprecords 1\n";
    out << "best_lap " << bestLap << "\n";
    out << "best_splits";
    for (const double value : bestLapSplits) {
        out << ' ' << value;
    }
    out << "\nbest_sectors";
    for (const double value : bestSectors) {
        out << ' ' << value;
    }
    out << "\n";
    return out.str();
}

bool LapRecords::parse(std::string_view text, LapRecords& out) {
    out = LapRecords{};
    std::istringstream in{std::string(text)};
    std::string line;
    if (!std::getline(in, line) || line.rfind("laprecords 1", 0) != 0) {
        return false;
    }
    LapRecords result;
    const auto readList = [](std::istringstream& stream, std::vector<double>& values) {
        double value = 0.0;
        while (stream >> value) {
            if (!std::isfinite(value) || value < 0.0) {
                return false;
            }
            values.push_back(value);
        }
        return stream.eof();
    };
    while (std::getline(in, line)) {
        std::istringstream row(line);
        std::string key;
        if (!(row >> key)) {
            continue;
        }
        if (key == "best_lap") {
            if (!(row >> result.bestLap) || !std::isfinite(result.bestLap) || result.bestLap < 0.0) {
                return false;
            }
        } else if (key == "best_splits") {
            if (!readList(row, result.bestLapSplits)) {
                return false;
            }
        } else if (key == "best_sectors") {
            if (!readList(row, result.bestSectors)) {
                return false;
            }
        }
        // Unknown keys are ignored so a newer file still loads.
    }
    out = std::move(result);
    return true;
}

void LapTimer::configure(const Config& config) {
    config_ = config;
    sectorCount_ = 1;
    for (const TimingGate& gate : config_.gates) {
        if (gate.sector) {
            ++sectorCount_;
        }
    }
    reset();
}

void LapTimer::reset() {
    havePosition_ = false;
    running_ = false;
    valid_ = true;
    lapStart_ = 0.0;
    nextGate_ = 0;
    splits_.assign(config_.gates.size(), 0.0);
    completedLaps_ = 0;
    lastLap_ = 0.0;
    lastLapValid_ = true;
    lastLapWasBest_ = false;
    sectors_.assign(static_cast<std::size_t>(sectorCount_), Sector{});
    currentSector_ = 0;
    sectorStartElapsed_ = 0.0;
    lastSectorTime_ = 0.0;
    lastSectorIndex_ = -1;
    lastSectorSetAt_ = -1.0e9;
    deltaValid_ = false;
    delta_ = 0.0;
}

void LapTimer::setRecords(const LapRecords& records) {
    records_ = records;
    // Records from a different course layout (another number of gates or
    // sectors) cannot be compared gate by gate: keep the lap time, drop the rest.
    if (records_.bestLapSplits.size() != config_.gates.size()) {
        records_.bestLapSplits.clear();
    }
    if (records_.bestSectors.size() != static_cast<std::size_t>(sectorCount_)) {
        records_.bestSectors.clear();
    }
}

LapTimer::Crossing LapTimer::crossing(const TimingGate& gate, double t0, double x0, double z0, double t1, double x1,
                                      double z1) {
    const double s0 = (x0 - gate.x) * gate.dirX + (z0 - gate.z) * gate.dirZ;
    const double s1 = (x1 - gate.x) * gate.dirX + (z1 - gate.z) * gate.dirZ;
    // Forwards only: behind the line before the step, on or past it after.
    if (!(s0 < 0.0 && s1 >= 0.0)) {
        return {};
    }
    const double fraction = -s0 / (s1 - s0);
    const double cx = x0 + (x1 - x0) * fraction;
    const double cz = z0 + (z1 - z0) * fraction;
    const double across = (cx - gate.x) * -gate.dirZ + (cz - gate.z) * gate.dirX;
    if (std::abs(across) > gate.halfWidth) {
        return {};
    }
    return {true, t0 + (t1 - t0) * fraction};
}

void LapTimer::update(double time, double x, double z) {
    if (havePosition_) {
        const double t0 = prevTime_;
        const double x0 = prevX_;
        const double z0 = prevZ_;
        if (running_ && nextGate_ < config_.gates.size()) {
            const Crossing gate = crossing(config_.gates[nextGate_], t0, x0, z0, time, x, z);
            if (gate.crossed) {
                passGate(nextGate_, gate.time);
                ++nextGate_;
            }
        }
        const Crossing line = crossing(config_.start, t0, x0, z0, time, x, z);
        if (line.crossed) {
            if (running_ && nextGate_ >= config_.gates.size()) {
                finishLap(line.time);
            } else {
                // First crossing, or the line crossed with gates missed (a
                // shortcut or a spin back over the line): a fresh lap.
                startLap(line.time);
            }
        }
    }
    havePosition_ = true;
    prevTime_ = time;
    prevX_ = x;
    prevZ_ = z;
}

void LapTimer::invalidate() {
    if (running_) {
        valid_ = false;
    }
}

void LapTimer::startLap(double time, bool keepSectors) {
    running_ = true;
    valid_ = true;
    lapStart_ = time;
    nextGate_ = 0;
    std::fill(splits_.begin(), splits_.end(), 0.0);
    if (!keepSectors) {
        std::fill(sectors_.begin(), sectors_.end(), Sector{});
    }
    currentSector_ = 0;
    sectorStartElapsed_ = 0.0;
    deltaValid_ = false;
}

SectorRating LapTimer::rate(int sector, double time) const {
    if (!valid_) {
        return SectorRating::Yellow;
    }
    const std::size_t index = static_cast<std::size_t>(sector);
    const double best = index < records_.bestSectors.size() ? records_.bestSectors[index] : 0.0;
    if (best <= 0.0 || time <= best + kEpsilon) {
        return SectorRating::Purple;
    }
    // Same sector in the best lap.
    if (records_.bestLapSplits.size() == config_.gates.size() && records_.hasBest()) {
        double start = 0.0;
        double end = records_.bestLap;
        int seen = 0;
        for (std::size_t i = 0; i < config_.gates.size(); ++i) {
            if (!config_.gates[i].sector) {
                continue;
            }
            if (seen == sector) {
                end = records_.bestLapSplits[i];
                break;
            }
            start = records_.bestLapSplits[i];
            ++seen;
        }
        if (time < end - start - kEpsilon) {
            return SectorRating::Green;
        }
    }
    return SectorRating::Yellow;
}

void LapTimer::passGate(std::size_t index, double time) {
    const double elapsed = time - lapStart_;
    splits_[index] = elapsed;
    if (records_.hasBest() && records_.bestLapSplits.size() == config_.gates.size()) {
        delta_ = elapsed - records_.bestLapSplits[index];
        deltaValid_ = true;
    }
    if (config_.gates[index].sector) {
        const double sectorTime = elapsed - sectorStartElapsed_;
        const SectorRating rating = rate(currentSector_, sectorTime);
        sectors_[static_cast<std::size_t>(currentSector_)] = {sectorTime, rating};
        lastSectorTime_ = sectorTime;
        lastSectorIndex_ = currentSector_;
        lastSectorSetAt_ = time;
        sectorStartElapsed_ = elapsed;
        ++currentSector_;
    }
}

void LapTimer::finishLap(double time) {
    const double elapsed = time - lapStart_;
    const int lastSector = sectorCount_ - 1;
    const double sectorTime = elapsed - sectorStartElapsed_;
    sectors_[static_cast<std::size_t>(lastSector)] = {sectorTime, rate(lastSector, sectorTime)};
    lastSectorTime_ = sectorTime;
    lastSectorIndex_ = lastSector;
    lastSectorSetAt_ = time;

    const bool counts = valid_ && elapsed >= config_.minLapTime && finitePositive(elapsed);
    const bool showDelta = records_.hasBest();
    if (showDelta) {
        delta_ = elapsed - records_.bestLap;
    }
    lastLap_ = elapsed;
    lastLapValid_ = counts;
    lastLapWasBest_ = false;
    if (counts) {
        // Per-sector bests, from the splits of this lap.
        std::vector<double> times(static_cast<std::size_t>(sectorCount_), 0.0);
        double previous = 0.0;
        int sector = 0;
        for (std::size_t i = 0; i < config_.gates.size(); ++i) {
            if (config_.gates[i].sector) {
                times[static_cast<std::size_t>(sector++)] = splits_[i] - previous;
                previous = splits_[i];
            }
        }
        times[static_cast<std::size_t>(sector)] = elapsed - previous;
        records_.bestSectors.resize(static_cast<std::size_t>(sectorCount_), 0.0);
        for (std::size_t i = 0; i < times.size(); ++i) {
            if (records_.bestSectors[i] <= 0.0 || times[i] < records_.bestSectors[i]) {
                records_.bestSectors[i] = times[i];
            }
        }
        if (!records_.hasBest() || elapsed < records_.bestLap) {
            records_.bestLap = elapsed;
            records_.bestLapSplits = splits_;
            lastLapWasBest_ = true;
        }
    }
    ++completedLaps_;
    // The sector table keeps the lap just finished until the new lap drives its
    // own sectors, and the delta of that lap stays up until the first gate.
    startLap(time, true);
    deltaValid_ = showDelta;
}

std::string formatLapTime(double seconds) {
    if (!(seconds > 0.0) || !std::isfinite(seconds)) {
        return "--:--.---";
    }
    const long long total = static_cast<long long>(std::llround(seconds * 1000.0));
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%lld:%02lld.%03lld", total / 60000, (total / 1000) % 60, total % 1000);
    return buffer;
}

std::string formatDelta(double seconds) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%+.3f", seconds);
    return buffer;
}

} // namespace sim::app::drive
