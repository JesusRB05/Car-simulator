// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <glm/glm.hpp>

#include "audio/AudioEngine.hpp"
#include "core/Clock.hpp"
#include "core/Config.hpp"
#include "input/Profiles.hpp"
#include "input/WheelManager.hpp"
#include "modding/ModInstaller.hpp"
#include "modding/ModManager.hpp"
#include "net/NetworkSystem.hpp"
#include "physics/PhysicsWorld.hpp"
#include "platform/Input.hpp"
#include "platform/Sdl.hpp"
#include "platform/Window.hpp"
#include "plugin_api/PluginLoader.hpp"
#include "render/DebugDraw.hpp"
#include "render/Renderer.hpp"
#include "render/Scene.hpp"
#include "rhi/Device.hpp"
#include "rhi/Frame.hpp"
#include "rhi/GpuTimer.hpp"
#include "rhi/Swapchain.hpp"
#include "scripting/ScriptHost.hpp"
#include "telemetry/Telemetry.hpp"
#include "vehicle/Electronics.hpp"
#include "vehicle/GroundQuery.hpp"
#include "vehicle/VehicleModel.hpp"
#include "vfs/VirtualFileSystem.hpp"

#include "OrbitCamera.hpp"
#include "session/SessionState.hpp"

#include <volk.h>

namespace sim::app {

// Driver aids bit mask, shared by the persisted session state, the UI and the
// physics thread (which reads it once per frame and enables the aids on the
// ElectronicControlUnit).
inline constexpr unsigned kAidAbs = 1u << 0;
inline constexpr unsigned kAidTcs = 1u << 1;
inline constexpr unsigned kAidEsc = 1u << 2;
inline constexpr unsigned kAllAids = kAidAbs | kAidTcs | kAidEsc;

class ImGuiLayer;
class SimUi;
class SessionUI;
class GarageScene;

namespace drive {
class DriveScene;
} // namespace drive

// One physics state, produced by the physics thread and consumed by the render
// thread. Copied through a lock-free single-producer/single-consumer ring.
struct SimSnapshot {
    double simTime = 0.0;
    double wallTime = 0.0;
    int steps = 0;
    glm::dvec3 vehiclePosition{0.0};
    double heading = 0.0;
    double speed = 0.0;
    double rpm = 0.0;
    double steer = 0.0;
    std::array<double, 4> wheelSpin{0.0, 0.0, 0.0, 0.0};
    // Driver aids: which ones intervened on the last step, and the throttle the
    // traction/stability control let through.
    bool absActive = false;
    bool tcsActive = false;
    bool escActive = false;
    double aidsThrottleScale = 1.0;
    // Totals over every dynamic body, filled on the physics thread so the energy
    // panel never touches live simulation state.
    double kineticEnergy = 0.0;
    double potentialEnergy = 0.0;
    int bodyCount = 0;
};

class SnapshotRing {
public:
    static constexpr std::size_t kCapacity = 128;

    void push(const SimSnapshot& snapshot) {
        const std::uint64_t write = write_.load(std::memory_order_relaxed);
        buffer_[write % kCapacity] = snapshot;
        write_.store(write + 1, std::memory_order_release);
    }

    bool pop(SimSnapshot& out) {
        const std::uint64_t read = read_.load(std::memory_order_relaxed);
        if (read >= write_.load(std::memory_order_acquire)) {
            return false;
        }
        out = buffer_[read % kCapacity];
        read_.store(read + 1, std::memory_order_release);
        return true;
    }

private:
    std::array<SimSnapshot, kCapacity> buffer_{};
    std::atomic<std::uint64_t> write_{0};
    std::atomic<std::uint64_t> read_{0};
};

class Application {
public:
    Application();
    ~Application();

    Application(const Application&) = delete;
    Application& operator=(const Application&) = delete;

    int run();

    // Scene loaded right after start-up (`sim --scene <name>`): "drive", any
    // entry of sceneCatalog(), or "driving" for the interactive vehicle.
    void setStartupScene(const std::string& name) { startupScene_ = name; }

private:
    bool initialise();
    void shutdown();

    void startPhysicsThread();
    void stopPhysicsThread();
    void physicsLoop();

    void pumpInput();
    void applySessionAids();
    void gatherSnapshots(SimSnapshot& interpolated);
    void stepScenePhysics(double delta);
    void updateScene(const SimSnapshot& interpolated);
    void updateDemoCamera(const glm::vec3& target);
    void handleCameraKeys();
    void handleGarageCamera();
    void drawUi();
    void drawSessionUi();
    // Applies volume, pause muting and HUD units; cheap enough to call every frame.
    void applyLiveSettings();
    // Pushes video settings (fullscreen, window size, vsync) to the window and swapchain.
    void applyVideoSettings();
    // Rebuilds the mount table from the mod list: catalogs, composition and
    // conflicts. Called at start-up and after a mod is installed.
    void reloadContent();
    // Picks up a dropped `.simmod` and asks the user to confirm it.
    void updateModInstall();
    void drawInstallConfirm();
    void finishInstall(bool confirm);
    void startSession();
    void loadScene(const std::string& name);
    void frameScene();
    void drawDebugOverlay(rhi::CommandList& commandList);
    void stepDriveScene(double delta);
    bool driveActive() const { return drive_ != nullptr; }

    enum class CameraMode {
        Chase,
        Orbit,
        Free,
    };

    std::filesystem::path locateRoot() const;
    static double wallNow();

    // Platform / infrastructure (declared in construction order).
    std::unique_ptr<platform::SdlContext> sdl_;
    std::unique_ptr<platform::Window> window_;
    std::unique_ptr<platform::InputManager> input_;
    std::filesystem::path rootDirectory_;

    std::unique_ptr<vfs::VirtualFileSystem> vfs_;
    std::unique_ptr<core::Config> config_;
    // Wheel / pedal / shifter stack: the profiles are persisted in the user
    // config, and the manager (fed by input_) resolves the analog controls and
    // drives force feedback.
    std::unique_ptr<input::ProfileStore> inputProfiles_;
    std::unique_ptr<input::WheelManager> wheel_;
    std::unique_ptr<modding::ModManager> mods_;
    // The single installer every trigger funnels into (drag-and-drop, file
    // association, `--install-mod`, the in-game button).
    std::unique_ptr<modding::ModInstaller> installer_;
    std::vector<std::filesystem::path> pendingDrops_;
    std::unique_ptr<modding::InstallPlan> pendingInstall_;
    std::string installSummary_;
    bool reloadContentPending_ = false;
    // Developer mode (docs/MODS.md section 9): the mods folder is watched and
    // polled every few frames, not every frame, so the scan stays cheap.
    int developerPollCountdown_ = 0;
    std::filesystem::path exeDir_;
    std::unique_ptr<scripting::ScriptHost> scripts_;
    std::unique_ptr<plugin::PluginLoader> plugins_;
    std::unique_ptr<audio::AudioEngine> audio_;
    std::unique_ptr<net::NetworkSystem> net_;

    VkSurfaceKHR surface_ = VK_NULL_HANDLE;
    std::unique_ptr<rhi::Device> device_;
    std::unique_ptr<rhi::Swapchain> swapchain_;
    std::unique_ptr<rhi::Frame> frame_;
    std::unique_ptr<render::Renderer> renderer_;
    std::unique_ptr<render::DebugDraw> debugDraw_;
    std::unique_ptr<ImGuiLayer> imgui_;
    std::unique_ptr<telemetry::Telemetry> telemetry_;
    std::unique_ptr<rhi::GpuTimer> gpuTimer_;

    std::shared_ptr<render::Mesh> cubeMesh_;
    std::shared_ptr<render::Mesh> sphereMesh_;
    std::shared_ptr<render::Mesh> cylinderMesh_;
    std::shared_ptr<render::Mesh> groundMesh_;
    std::array<glm::vec3, 4> wheelOffsets_{};
    render::Scene scene_;

    // Camera modes (phase C). Chase follows the car; Orbit and Free are debug
    // views driven from the ImGui IO so the panels stay interactive.
    CameraMode cameraMode_ = CameraMode::Chase;
    float orbitYaw_ = 0.6f;
    float orbitPitch_ = 0.30f;
    float orbitDistance_ = 14.0f;
    float freeYaw_ = 0.0f;
    float freePitch_ = -0.15f;
    glm::vec3 freePosition_{0.0f, 3.0f, 8.0f};

    // Active scene: empty is the interactive driving scene, otherwise an entry
    // of sceneCatalog() rendered for inspection (static render-test scenes, or
    // live physics scenes stepped on the main thread).
    std::string sceneName_;

    // Physics demo scenes run in their own world on the main thread, separate
    // from the vehicle world on the physics thread. Wall time (scaled by the
    // UI time scale) is fed to PhysicsWorld::advance(), which keeps the step
    // fixed.
    std::unique_ptr<physics::PhysicsWorld> sceneWorld_;

    // Mouse-driven camera of the inspection scenes (also owns the FOV used by
    // the driving cameras).
    OrbitCamera sceneCamera_;

    // Keyboard-drivable circuit (apps/sim/src/drive), simulated on the main
    // thread while the scene named "drive" is active. Its own chase camera
    // replaces sceneCamera_ for as long as it exists.
    std::unique_ptr<drive::DriveScene> drive_;
    double frameDelta_ = 0.0;
    std::string startupScene_;

    // Windowed-mode ImGui interface (menus, panels, shortcuts).
    std::unique_ptr<SimUi> ui_;
    double lastGpuMs_ = 0.0;

    // Pre-session flow: the menu screens, the car/track catalogs' state and the
    // 3D showroom rendered behind the menus. While screen_ is not Driving the
    // simulation is paused and the garage scene drives the frame instead.
    std::unique_ptr<SessionUI> sessionUi_;
    std::unique_ptr<GarageScene> garage_;
    SessionState session_;

    // Snapshot save/restore is requested by the UI thread and executed on the
    // physics thread so it never races the simulation.
    std::atomic<bool> snapshotSaveRequest_{false};
    std::atomic<bool> snapshotRestoreRequest_{false};
    std::atomic<bool> snapshotValid_{false};
    std::mutex snapshotMutex_;
    physics::WorldSnapshot savedWorld_;

    // Simulation.
    // Driver aids (ABS/TCS/ESC) attached to vehicle_. Declared before the world
    // so the unit outlives the model that borrows it.
    vehicle::ElectronicControlUnit electronics_;
    physics::PhysicsWorld world_;
    vehicle::FlatGroundQuery vehicleGround_;   // the flat demo ground
    vehicle::VehicleModel* vehicle_ = nullptr; // the assembled car, owned by world_
    std::thread physicsThread_;
    std::atomic<bool> physicsRunning_{false};
    core::FixedStepClock physicsClock_{1.0 / 1000.0, 16};
    SnapshotRing snapshots_;
    std::atomic<double> inputThrottle_{0.0};
    std::atomic<double> inputBrake_{0.0};
    std::atomic<double> inputSteer_{0.0};
    std::atomic<bool> inputHandbrake_{false};
    std::atomic<double> physicsTimeMs_{0.0};
    std::atomic<int> physicsSteps_{0};
    // Enabled driver aids, as a bit mask of kAid* bits. Written by the UI
    // thread, read once per frame by the physics thread.
    std::atomic<unsigned> aidsMask_{kAllAids};

    // Render-side interpolation state.
    SimSnapshot previous_{};
    SimSnapshot current_{};
    bool hasSnapshot_ = false;

    core::FrameClock frameClock_;
    bool vsync_ = true;
    float sfxVolume_ = 1.0f;
    GameSettings appliedSettings_;
    bool settingsApplied_ = false;
    bool swapchainDirty_ = false;
    bool running_ = true;
};

} // namespace sim::app
