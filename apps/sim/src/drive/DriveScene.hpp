// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "drive/GhostLap.hpp"
#include "drive/Hud.hpp"
#include "drive/LapTimer.hpp"
#include "drive/Obstacles.hpp"
#include "drive/Track.hpp"
#include "drive/TrackAssets.hpp"
#include "drive/TrackGroundQuery.hpp"
#include "drive/TrackModel.hpp"
#include "drive/TrackVisual.hpp"
#include "physics/PhysicsWorld.hpp"
#include "vehicle/Electronics.hpp"
#include "vehicle/VehicleModel.hpp"

namespace sim::rhi {
class Device;
} // namespace sim::rhi

namespace sim::audio {
class AudioEngine;
} // namespace sim::audio

namespace sim::render {
class DebugDraw;
class Mesh;
class Scene;
} // namespace sim::render

namespace sim::app {
struct CarVisual;
} // namespace sim::app

namespace sim::app::drive {

// Name of the drivable scene (`sim --scene drive`).
inline constexpr const char* kDriveSceneName = "drive";
class CarAudio;

inline bool isDriveScene(const std::string& name) {
    return name == kDriveSceneName;
}

// Raw keyboard state for one frame; DriveScene turns it into VehicleInput.
// A connected wheel, pedal set or gamepad contributes analog values on top of
// the digital keys (the analog value wins for steering and handbrake, and is
// taken alongside the keys for throttle and brake).
struct DriveKeys {
    bool throttle = false;
    bool brake = false;
    bool left = false;
    bool right = false;
    bool handbrake = false;
    double throttleAnalog = 0.0;  // [0, 1]
    double brakeAnalog = 0.0;     // [0, 1]
    double steerAnalog = 0.0;     // [-1, 1], + = left
    double handbrakeAnalog = 0.0; // [0, 1]
};

enum class DriveCamera {
    Chase,
    Cockpit,
    Orbit,
    Side,
};

// A car standing still on the circuit (no physics): used to fill the grid for a
// screenshot or a frame-time measurement. The pose is a ground position and a
// heading; the height comes from the circuit itself.
struct ParkedCar {
    physics::Vec3 position{0.0}; // only x and z matter
    double headingRadians = 0.0;
};

// The keyboard-drivable test scene: a procedural circuit, the assembled
// VehicleModel in its own PhysicsWorld stepped with the fixed 1 ms step, a
// smoothed chase camera, an ImGui HUD and a debug overlay (suspension rays,
// contact points, tyre forces). Simulation and rendering live on the calling
// (main) thread.
class DriveScene {
public:
    // `visual` is the car's uploaded glTF model (may be null: the scene then
    // draws the primitive stand-in). It is shared so the garage and the scene
    // can reuse one upload. `circuit` replaces the procedural road and terrain
    // with the content's own model and moves the start line to its layout.
    explicit DriveScene(rhi::Device& device, const TrackDescription& track, const vehicle::VehicleSetup& car,
                        std::shared_ptr<CarVisual> visual = nullptr,
                        std::shared_ptr<const DriveTrackAssets> circuit = nullptr);
    ~DriveScene();

    DriveScene(const DriveScene&) = delete;
    DriveScene& operator=(const DriveScene&) = delete;

    // Puts the car back on the start line at rest and clears the lap timer.
    void reset();
    void cycleCamera();
    DriveCamera camera() const { return cameraMode_; }
    // Selects a camera directly (headless captures) and snaps it to its target.
    void setCamera(DriveCamera mode);
    // Orbit camera angles (yaw around the car, pitch above it, both radians).
    void setOrbit(float yaw, float pitch);
    // Orbit camera distance in metres (headless captures of the whole circuit).
    void setOrbitDistance(float distance);

    void setKeys(const DriveKeys& keys);
    // Mouse look for the orbit camera (pixels, wheel notches).
    void orbitInput(float deltaX, float deltaY, float wheel);

    // Advances the simulation by the fixed steps that fit into `wallDelta`
    // (capped so a stalled frame cannot trigger a spiral of death).
    void advance(double wallDelta);
    // Advances exactly `seconds` of simulated time (headless captures).
    void simulate(double seconds);
    // Drives the car around the circuit under a pure-pursuit autopilot for
    // `seconds` of simulated time, so a headless capture can show the car
    // moving and cornering without a driver.
    void autopilot(double seconds);

    // Rebuilds `scene` (track, terrain, car) and positions the camera. The
    // chase camera eases towards its target over `frameDelta` seconds.
    void buildScene(render::Scene& scene, float aspect, double frameDelta);
    // Cars standing still on the circuit, drawn with the same model as the
    // player's (no physics). Empty by default: the grid is filled only for a
    // screenshot or a frame-time measurement.
    void setParkedCars(std::vector<ParkedCar> cars);
    // Places the camera exactly on its target (no smoothing) on the next build.
    void snapCamera() { cameraSnap_ = true; }

    // The racing HUD (and, with the debug overlay on, the telemetry window).
    void drawHud();
    // Shows the engineering telemetry window next to the HUD (the `G` toggle).
    void setDebugOverlay(bool enabled) { debugOverlay_ = enabled; }
    Hud& hud() { return hud_; }
    const LapTimer& lapTimer() const { return lapTimer_; }
    // True while the start lights count down and the car is held.
    bool countingDown() const { return countdownEnd_ > world_.time(); }
    // Where this car+track's best laps live; loaded now and rewritten whenever a
    // lap improves them. Without a file nothing is persisted (headless runs).
    void setLapRecordFile(std::filesystem::path file);
    void drawDebug(render::DebugDraw& draw) const;

    // Driver aids (ABS/TCS/ESC) of the car in this scene. The unit is attached
    // to the model here; the app pushes the user's setting every frame, so this
    // scene has a single source of truth (the session state).
    void setAidsEnabled(bool abs, bool tcs, bool esc);
    const vehicle::ElectronicControlUnit& aids() const { return aids_; }

    // Vehicle audio (engine, tyres, wind, impacts). Null or a device-less engine
    // leaves the scene silent. `volume` hooks live in the engine (master / SFX).
    void setAudio(audio::AudioEngine* engine);
    // Collision thump, intensity in [0, 1]; a no-op while the scene is silent.
    void notifyImpact(float intensity);

    const vehicle::VehicleModel& car() const { return *car_; }
    const Track& track() const { return track_; }
    double simTime() const { return world_.time(); }

private:
    void buildMeshes(rhi::Device& device);
    void buildObstacles(rhi::Device& device);
    void updateLapTimer();
    void buildTiming();
    void applyInput(vehicle::VehicleInput input);
    bool allWheelsOffTrack() const;
    void updateCamera(float aspect, double frameDelta, render::Scene& scene);
    // One step of the autopilot: a VehicleInput from the track geometry.
    vehicle::VehicleInput autopilotInput() const;

    // A merged obstacle mesh plus the colour it is drawn with. The hundreds of
    // static blocks collapse into one batch per colour, like the kerbs.
    struct ObstacleBatch {
        std::shared_ptr<render::Mesh> mesh;
        glm::vec4 color{1.0f};
    };

    // The description the circuit is rebuilt from (content-driven), declared
    // before the track so the track is built from it in the initialiser list.
    TrackDescription description_;
    Track track_;
    // The content's imported circuit, when it ships one.
    std::shared_ptr<const DriveTrackAssets> circuit_;
    // The wheels query a triangle mesh: the imported circuit's drivable surface
    // when there is one, the analytic circuit otherwise. Declared before the
    // queries, which borrow them.
    std::unique_ptr<TrackCollisionMesh> trackMesh_;         // analytic, no model
    std::unique_ptr<TrackSurfaceQuery> surface_;            // imported, with model
    std::unique_ptr<vehicle::IGroundQuery> fallbackGround_; // analytic safety net
    std::unique_ptr<vehicle::IGroundQuery> ground_;         // what the wheels use
    // The driver aids (ABS/TCS/ESC) attached to the car built into world_.
    // Declared before the world so it outlives the model that borrows it.
    vehicle::ElectronicControlUnit aids_{};
    bool absEnabled_ = true;
    bool tcsEnabled_ = true;
    bool escEnabled_ = true;
    physics::PhysicsWorld world_;
    vehicle::VehicleModel* car_ = nullptr;
    // The car's model, when the content ships one.
    std::shared_ptr<CarVisual> visual_;
    // Cars standing still on the grid (benchmark/screenshot only).
    std::vector<ParkedCar> parkedCars_;
    // Height of the centre of mass above the ground at rest: the model's origin
    // sits on the ground, the physics origin is the centre of mass.
    double cogHeight_ = 0.0;
    double remainder_ = 0.0;
    std::vector<Obstacle> obstacles_;
    std::vector<ObstacleBatch> obstacleBatches_;
    std::unique_ptr<CarAudio> carAudio_; // reads the car, never writes to it

    std::shared_ptr<render::Mesh> cube_;
    std::shared_ptr<render::Mesh> cylinder_;
    std::shared_ptr<render::Mesh> terrain_;
    std::shared_ptr<render::Mesh> farGround_;
    std::shared_ptr<render::Mesh> asphalt_;
    std::shared_ptr<render::Mesh> verge_;
    std::shared_ptr<render::Mesh> edgeLines_;
    std::shared_ptr<render::Mesh> kerbRed_;
    std::shared_ptr<render::Mesh> kerbWhite_;
    std::shared_ptr<render::Mesh> startLine_;
    std::shared_ptr<render::Mesh> startLineDark_;

    DriveCamera cameraMode_ = DriveCamera::Chase;
    bool cameraSnap_ = true;
    glm::vec3 chaseEye_{0.0f};
    glm::vec3 chaseTarget_{0.0f};
    float orbitYaw_ = 0.8f;
    float orbitPitch_ = 0.35f;
    float orbitDistance_ = 9.0f;

    // Lap timing, the HUD and the start flow. Times are simulation seconds.
    LapTimer lapTimer_;
    GhostLap ghost_;
    Hud hud_;
    bool debugOverlay_ = false;
    std::filesystem::path recordFile_;
    int savedLaps_ = 0;
    double countdownEnd_ = 0.0; // sim time the lights go out (reset() sets it)
    double goTime_ = -1.0e9;    // sim time the lights went out
    double bestFlashAt_ = -1.0e9;
    bool offTrack_ = false;
    int cutCounter_ = 0;
    glm::vec2 gForce_{0.0f}; // smoothed (lateral, longitudinal) in g
    physics::Vec3 previousVelocity_{0.0};
    Surface lastSurface_ = Surface::Asphalt;
};

} // namespace sim::app::drive
