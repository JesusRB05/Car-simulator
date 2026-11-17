// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

// Lap timing: a start/finish line, sector gates and intermediate checkpoints,
// all expressed as short line segments on the ground plane. The timer is pure
// (no ImGui, Vulkan or filesystem): it is fed the simulation time and the car's
// ground position every fixed step and interpolates the exact crossing time
// inside the step, so the result does not depend on the step length.
//
// SI units: seconds and metres, x/z on the ground plane (+Y is up).

#include <string>
#include <string_view>
#include <vector>

namespace sim::app::drive {

// A timing line: it is crossed when the car passes through the segment centred
// on (x, z), `halfWidth` metres each way across the direction of travel
// (dirX, dirZ), going forwards.
struct TimingGate {
    double x = 0.0;
    double z = 0.0;
    double dirX = 0.0; // unit direction of travel through the gate
    double dirZ = -1.0;
    double halfWidth = 8.0;
    // Sector gates close a sector (their time is rated and shown); the others
    // are checkpoints that only feed the delta against the best lap.
    bool sector = true;
};

// How a sector time compares with the references.
enum class SectorRating {
    None,   // not driven yet
    Purple, // the fastest sector time ever recorded
    Green,  // faster than the same sector of the best lap
    Yellow, // slower
};

// What is persisted per car + track: the best lap with the time at every gate,
// and the best time of every sector (which may come from different laps).
struct LapRecords {
    double bestLap = 0.0;              // 0 = none
    std::vector<double> bestLapSplits; // elapsed time at each gate of that lap
    std::vector<double> bestSectors;   // 0 = none, one per sector

    bool hasBest() const { return bestLap > 0.0; }

    // A small, versioned text format (one `key value...` pair per line).
    std::string serialize() const;
    // Returns false (and leaves `out` empty) on a malformed document.
    static bool parse(std::string_view text, LapRecords& out);
};

class LapTimer {
public:
    struct Config {
        TimingGate start; // start/finish line
        // Gates in lap order: sector boundaries (sector = true) interleaved with
        // checkpoints. The last sector ends at the start line.
        std::vector<TimingGate> gates;
        // A "lap" shorter than this is a glitch (reset on the line), not a lap.
        double minLapTime = 5.0;
    };

    struct Sector {
        double time = 0.0; // 0 = not driven in the current/last lap
        SectorRating rating = SectorRating::None;
    };

    // Replaces the course. Keeps the records, drops the running lap.
    void configure(const Config& config);
    // Back to the grid: no lap running, laps counter and last lap cleared. The
    // records (best lap, best sectors) survive.
    void reset();
    void setRecords(const LapRecords& records);
    const LapRecords& records() const { return records_; }

    // Feeds one step: the simulation time and the car's ground position. The
    // first call only stores the position.
    void update(double time, double x, double z);
    // Marks the running lap as invalid (track limits). No effect between laps.
    void invalidate();

    bool lapRunning() const { return running_; }
    bool lapValid() const { return valid_; }
    // 1-based number of the lap in progress (or about to start).
    int lapNumber() const { return completedLaps_ + 1; }
    int completedLaps() const { return completedLaps_; }
    // Elapsed time of the running lap at `now`; 0 when none runs.
    double currentLapTime(double now) const { return running_ ? now - lapStart_ : 0.0; }
    double lastLap() const { return lastLap_; }
    bool lastLapValid() const { return lastLapValid_; }
    double bestLap() const { return records_.bestLap; }
    // True when the most recent lap set a new best lap.
    bool lastLapWasBest() const { return lastLapWasBest_; }

    // Gap to the best lap, measured at the last gate crossed (negative =
    // ahead). Valid only while a lap runs and a best lap exists; updated at each
    // gate, so checkpoints keep it fresh between sectors.
    bool hasDelta() const { return deltaValid_; }
    double delta() const { return delta_; }

    int sectorCount() const { return sectorCount_; }
    // Sector `index` (0-based) of the running lap, or of the last lap once a new
    // one has just started and the sector has not been driven yet.
    const std::vector<Sector>& sectors() const { return sectors_; }
    // Index of the sector being driven, 0-based.
    int currentSector() const { return currentSector_; }
    // The sector just completed, for the HUD's flash: its time, index and the
    // simulation time it was set at.
    double lastSectorTime() const { return lastSectorTime_; }
    int lastSectorIndex() const { return lastSectorIndex_; }
    double lastSectorSetAt() const { return lastSectorSetAt_; }

    const Config& config() const { return config_; }

private:
    struct Crossing {
        bool crossed = false;
        double time = 0.0;
    };
    // Crossing of `gate` by the segment (x0,z0)@t0 -> (x1,z1)@t1, interpolated.
    static Crossing crossing(const TimingGate& gate, double t0, double x0, double z0, double t1, double x1, double z1);

    void startLap(double time, bool keepSectors = false);
    void finishLap(double time);
    void passGate(std::size_t index, double time);
    SectorRating rate(int sector, double time) const;

    Config config_;
    LapRecords records_;
    int sectorCount_ = 1;

    bool havePosition_ = false;
    double prevTime_ = 0.0;
    double prevX_ = 0.0;
    double prevZ_ = 0.0;

    bool running_ = false;
    bool valid_ = true;
    double lapStart_ = 0.0;
    std::size_t nextGate_ = 0;
    std::vector<double> splits_; // elapsed time at each gate of the running lap
    int completedLaps_ = 0;
    double lastLap_ = 0.0;
    bool lastLapValid_ = true;
    bool lastLapWasBest_ = false;
    std::vector<Sector> sectors_;
    int currentSector_ = 0;
    double sectorStartElapsed_ = 0.0;
    double lastSectorTime_ = 0.0;
    int lastSectorIndex_ = -1;
    double lastSectorSetAt_ = -1.0e9;
    bool deltaValid_ = false;
    double delta_ = 0.0;
};

// "1:23.456", or "--:--.---" for no time.
std::string formatLapTime(double seconds);
// "+0.123" / "-1.234" with an explicit sign.
std::string formatDelta(double seconds);

} // namespace sim::app::drive
