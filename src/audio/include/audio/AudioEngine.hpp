// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#pragma once

#include <cstdint>
#include <memory>
#include <string_view>
#include <vector>

namespace sim::vfs {
class VirtualFileSystem;
}

namespace sim::audio {

// A procedural sound source rendered on the audio thread. render() must not
// block, allocate or take locks; it fills `frames` interleaved stereo frames.
class ISynthSource {
public:
    virtual ~ISynthSource() = default;
    virtual void render(float* interleavedStereo, std::uint32_t frames) = 0;
};

// A tiny wrapper around miniaudio's high-level engine. Sounds are decoded from
// memory, so all audio assets are read through the VFS like everything else.
class AudioEngine {
public:
    using SoundHandle = std::uint32_t;
    static constexpr SoundHandle kInvalidSound = 0;

    // With `enableDevice == false` the engine never opens an audio device (tests,
    // headless tools): every call is a harmless no-op. When the device cannot be
    // opened the engine falls back to the same silent mode.
    explicit AudioEngine(bool enableDevice = true);
    ~AudioEngine();

    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    bool isRunning() const { return running_; }
    // Master volume scales everything; the SFX volume scales vehicle and effect
    // sounds on top of it. Both are clamped to [0, 1].
    void setMasterVolume(float volume);
    void setSfxVolume(float volume);
    float masterVolume() const { return masterVolume_; }
    float sfxVolume() const { return sfxVolume_; }
    // Output sample rate (Hz); 48000 when no device is running.
    float sampleRate() const;

    // Attaches a procedural source that plays continuously until removeSource()
    // (or destruction of the engine). The source must outlive that call.
    SoundHandle addSource(ISynthSource& source);
    void removeSource(SoundHandle handle);

    // Loads a sound from the VFS. Returns kInvalidSound on failure.
    SoundHandle loadSound(vfs::VirtualFileSystem& vfs, std::string_view virtualPath);

    void play(SoundHandle handle, float volume = 1.0f, bool loop = false);
    void stop(SoundHandle handle);
    void stopAll();

    void update();

private:
    struct Sound;

    bool running_ = false;
    float masterVolume_ = 1.0f;
    float sfxVolume_ = 1.0f;
    std::unique_ptr<struct EngineStorage> engine_;
    std::vector<std::unique_ptr<Sound>> sounds_;
};

} // namespace sim::audio
