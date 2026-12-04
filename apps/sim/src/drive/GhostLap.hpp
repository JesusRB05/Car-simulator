// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

// Ghost car: the poses of the lap in progress, sampled at a fixed interval, and
// those of the best lap to replay against. Pure data (no rendering, no files);
// the ghost lasts for the session and never touches the physics.

#include <cmath>
#include <cstddef>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace sim::app::drive {

class GhostLap {
public:
    static constexpr double kInterval = 0.05; // s between samples

    struct Pose {
        glm::vec3 position{0.0f};
        glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
    };

    // `lapTime` is the time into the lap in progress; call it every step.
    void record(double lapTime, const Pose& pose) {
        while (lapTime >= static_cast<double>(recording_.size()) * kInterval) {
            recording_.push_back(pose);
        }
    }
    void discard() { recording_.clear(); }
    // The lap in progress becomes the ghost.
    void keep() {
        best_.swap(recording_);
        recording_.clear();
    }

    bool empty() const { return best_.empty(); }

    // Pose of the ghost `lapTime` seconds into its lap; false once it has
    // finished (or when there is no ghost).
    bool sample(double lapTime, Pose& out) const {
        if (lapTime < 0.0 || best_.empty()) {
            return false;
        }
        const double index = lapTime / kInterval;
        const std::size_t i = static_cast<std::size_t>(index);
        if (i + 1 >= best_.size()) {
            return false;
        }
        const float t = static_cast<float>(index - static_cast<double>(i));
        out.position = glm::mix(best_[i].position, best_[i + 1].position, t);
        out.orientation = glm::slerp(best_[i].orientation, best_[i + 1].orientation, t);
        return true;
    }

private:
    std::vector<Pose> recording_;
    std::vector<Pose> best_;
};

} // namespace sim::app::drive
