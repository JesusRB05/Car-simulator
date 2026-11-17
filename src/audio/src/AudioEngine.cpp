// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 The Car Simulator contributors
#include "audio/AudioEngine.hpp"

#define MINIAUDIO_IMPLEMENTATION
#include <miniaudio.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "core/Log.hpp"
#include "vfs/VirtualFileSystem.hpp"

namespace sim::audio {

struct EngineStorage {
    ma_engine engine{};
    ma_sound_group sfxGroup{};
    bool groupReady = false;
};

namespace {

// miniaudio data source that pulls its frames from an ISynthSource.
struct SynthDataSource {
    ma_data_source_base base{};
    ISynthSource* source = nullptr;
    ma_uint32 sampleRate = 48000;
};

ma_result synthRead(ma_data_source* dataSource, void* framesOut, ma_uint64 frameCount, ma_uint64* framesRead) {
    auto* self = static_cast<SynthDataSource*>(dataSource);
    auto* out = static_cast<float*>(framesOut);
    // Chunked so a source never has to handle arbitrarily large blocks.
    ma_uint64 done = 0;
    while (done < frameCount) {
        const ma_uint64 n = std::min<ma_uint64>(frameCount - done, 4096);
        self->source->render(out + 2 * done, static_cast<std::uint32_t>(n));
        done += n;
    }
    if (framesRead != nullptr) {
        *framesRead = frameCount;
    }
    return MA_SUCCESS;
}

ma_result synthSeek(ma_data_source*, ma_uint64) {
    return MA_SUCCESS;
}

ma_result synthFormat(ma_data_source* dataSource, ma_format* format, ma_uint32* channels, ma_uint32* sampleRate,
                      ma_channel* channelMap, size_t channelMapCap) {
    auto* self = static_cast<SynthDataSource*>(dataSource);
    *format = ma_format_f32;
    *channels = 2;
    *sampleRate = self->sampleRate;
    if (channelMap != nullptr) {
        ma_channel_map_init_standard(ma_standard_channel_map_default, channelMap, channelMapCap, 2);
    }
    return MA_SUCCESS;
}

ma_result synthCursor(ma_data_source*, ma_uint64* cursor) {
    *cursor = 0;
    return MA_SUCCESS;
}

ma_result synthLength(ma_data_source*, ma_uint64* length) {
    *length = 0; // unknown / endless
    return MA_SUCCESS;
}

const ma_data_source_vtable kSynthVtable = {synthRead, synthSeek, synthFormat, synthCursor, synthLength, nullptr, 0};

} // namespace

struct AudioEngine::Sound {
    std::vector<ma_uint8> data;
    ma_decoder decoder{};
    SynthDataSource synth{};
    bool synthReady = false;
    ma_sound sound{};
    bool decoderReady = false;
    bool soundReady = false;

    ~Sound() {
        if (soundReady) {
            ma_sound_uninit(&sound);
        }
        if (decoderReady) {
            ma_decoder_uninit(&decoder);
        }
        if (synthReady) {
            ma_data_source_uninit(&synth.base);
        }
    }
};

AudioEngine::AudioEngine(bool enableDevice) : engine_(std::make_unique<EngineStorage>()) {
    if (!enableDevice) {
        core::Log::get("audio")->info("audio device disabled; audio will be silent");
        return;
    }
    ma_engine_config config = ma_engine_config_init();
    if (ma_engine_init(&config, &engine_->engine) != MA_SUCCESS) {
        core::Log::get("audio")->warn("failed to initialise the audio engine; audio will be silent");
        running_ = false;
        return;
    }
    running_ = true;
    engine_->groupReady = ma_sound_group_init(&engine_->engine, 0, nullptr, &engine_->sfxGroup) == MA_SUCCESS;
    core::Log::get("audio")->info("audio engine ready");
}

AudioEngine::~AudioEngine() {
    stopAll();
    sounds_.clear();
    if (running_) {
        if (engine_->groupReady) {
            ma_sound_group_uninit(&engine_->sfxGroup);
        }
        ma_engine_uninit(&engine_->engine);
    }
}

void AudioEngine::setMasterVolume(float volume) {
    masterVolume_ = std::isfinite(volume) ? std::clamp(volume, 0.0f, 1.0f) : 1.0f;
    if (running_) {
        ma_engine_set_volume(&engine_->engine, masterVolume_);
    }
}

void AudioEngine::setSfxVolume(float volume) {
    sfxVolume_ = std::isfinite(volume) ? std::clamp(volume, 0.0f, 1.0f) : 1.0f;
    if (running_ && engine_->groupReady) {
        ma_sound_group_set_volume(&engine_->sfxGroup, sfxVolume_);
    }
}

float AudioEngine::sampleRate() const {
    return running_ ? static_cast<float>(ma_engine_get_sample_rate(&engine_->engine)) : 48000.0f;
}

AudioEngine::SoundHandle AudioEngine::addSource(ISynthSource& source) {
    if (!running_ || !engine_->groupReady) {
        return kInvalidSound;
    }
    auto sound = std::make_unique<Sound>();
    sound->synth.source = &source;
    sound->synth.sampleRate = ma_engine_get_sample_rate(&engine_->engine);
    ma_data_source_config config = ma_data_source_config_init();
    config.vtable = &kSynthVtable;
    if (ma_data_source_init(&config, &sound->synth.base) != MA_SUCCESS) {
        return kInvalidSound;
    }
    sound->synthReady = true;
    if (ma_sound_init_from_data_source(&engine_->engine, &sound->synth.base, MA_SOUND_FLAG_NO_SPATIALIZATION,
                                       &engine_->sfxGroup, &sound->sound) != MA_SUCCESS) {
        return kInvalidSound;
    }
    sound->soundReady = true;
    ma_sound_set_looping(&sound->sound, MA_TRUE);
    ma_sound_start(&sound->sound);
    sounds_.push_back(std::move(sound));
    return static_cast<SoundHandle>(sounds_.size());
}

void AudioEngine::removeSource(SoundHandle handle) {
    if (handle == kInvalidSound || handle > sounds_.size()) {
        return;
    }
    sounds_[handle - 1].reset(); // uninitialises the sound (detaches it from the audio thread)
}

AudioEngine::SoundHandle AudioEngine::loadSound(vfs::VirtualFileSystem& vfs, std::string_view virtualPath) {
    const auto bytes = vfs.readBinary(virtualPath);
    if (!bytes || bytes->empty()) {
        core::Log::get("audio")->error("sound '{}' was not found", virtualPath);
        return kInvalidSound;
    }

    auto sound = std::make_unique<Sound>();
    sound->data.resize(bytes->size());
    std::memcpy(sound->data.data(), bytes->data(), bytes->size());

    ma_decoder_config decoderConfig = ma_decoder_config_init(ma_format_f32, 0, 0);
    if (ma_decoder_init_memory(sound->data.data(), sound->data.size(), &decoderConfig, &sound->decoder) != MA_SUCCESS) {
        core::Log::get("audio")->error("failed to decode '{}'", virtualPath);
        return kInvalidSound;
    }
    sound->decoderReady = true;

    if (running_) {
        if (ma_sound_init_from_data_source(&engine_->engine, &sound->decoder, 0,
                                           engine_->groupReady ? &engine_->sfxGroup : nullptr,
                                           &sound->sound) != MA_SUCCESS) {
            ma_decoder_uninit(&sound->decoder);
            return kInvalidSound;
        }
        sound->soundReady = true;
    }

    sounds_.push_back(std::move(sound));
    return static_cast<SoundHandle>(sounds_.size());
}

void AudioEngine::play(SoundHandle handle, float volume, bool loop) {
    if (handle == kInvalidSound || handle > sounds_.size() || !running_) {
        return;
    }
    if (!sounds_[handle - 1]) {
        return;
    }
    Sound& sound = *sounds_[handle - 1];
    if (!sound.soundReady) {
        return;
    }
    ma_sound_set_volume(&sound.sound, volume);
    ma_sound_set_looping(&sound.sound, loop ? MA_TRUE : MA_FALSE);
    ma_sound_seek_to_pcm_frame(&sound.sound, 0);
    ma_sound_start(&sound.sound);
}

void AudioEngine::stop(SoundHandle handle) {
    if (handle == kInvalidSound || handle > sounds_.size() || !running_) {
        return;
    }
    if (!sounds_[handle - 1]) {
        return;
    }
    Sound& sound = *sounds_[handle - 1];
    if (sound.soundReady) {
        ma_sound_stop(&sound.sound);
    }
}

void AudioEngine::stopAll() {
    if (!running_) {
        return;
    }
    for (auto& sound : sounds_) {
        if (sound && sound->soundReady) {
            ma_sound_stop(&sound->sound);
        }
    }
}

void AudioEngine::update() {
    // miniaudio runs on its own thread; nothing to do here yet.
}

} // namespace sim::audio
