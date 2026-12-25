// This file is part of Pulse Media Player, a media player written in C++
// Copyright (C) Brandon Li <https://brandonli.me/>
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include "al_renderer.h"
#include "logging.h"

#include <chrono>
#include <queue>
#include <thread>
#include <vector>
#include <AL/al.h>
#include <AL/alc.h>

static ALCdevice *device = nullptr;
static ALCcontext *context = nullptr;
static ALuint source = 0;
static std::vector<ALuint> buffers;
static int gSampleRate = 0;
static int gChannels = 0;
static std::queue<ALuint> freeBuffers;
static bool queueFullReported = false;

constexpr int NUM_BUFFERS = 4;
constexpr int NUM_CHANNELS = 2;
constexpr int SAMPLE_RATE = 44100;

// Upper bound of buffers queued at once. With the usual 1024-sample frames this is about 2.7 seconds of audio.
constexpr size_t MAX_BUFFERS = 128;

constexpr std::chrono::milliseconds DRAIN_POLL_INTERVAL{10};

void init_openal_renderer() {
    gSampleRate = SAMPLE_RATE;
    gChannels = NUM_CHANNELS;
    device = alcOpenDevice(nullptr);
    if (!device) {
        return;
    }

    context = alcCreateContext(device, nullptr);
    if (!context) {
        alcCloseDevice(device);
        device = nullptr;
        return;
    }
    alcMakeContextCurrent(context);
    alGenSources(1, &source);

    buffers.resize(NUM_BUFFERS);
    alGenBuffers(NUM_BUFFERS, buffers.data());

    while (!freeBuffers.empty()) freeBuffers.pop();
    for (ALuint b: buffers) freeBuffers.push(b);
    queueFullReported = false;
}

static ALenum format_for_channels(const int channels) {
    switch (channels) {
        case 1:
            return AL_FORMAT_MONO16;
        case 2:
            return AL_FORMAT_STEREO16;
        default:
            return AL_NONE;
    }
}

static void reclaim_processed_buffers() {
    ALint processed = 0;
    alGetSourcei(source, AL_BUFFERS_PROCESSED, &processed);

    while (processed-- > 0) {
        ALuint b = 0;
        alSourceUnqueueBuffers(source, 1, &b);
        freeBuffers.push(b);
    }
}

// Returns false when no buffer is available.
static bool acquire_buffer(ALuint &out) {
    if (freeBuffers.empty()) {
        if (buffers.size() >= MAX_BUFFERS) {
            if (!queueFullReported) {
                log_error("Audio queue is full, dropping audio.");
                queueFullReported = true;
            }
            return false;
        }
        ALuint created = 0;
        alGetError();
        alGenBuffers(1, &created);
        if (alGetError() != AL_NO_ERROR) {
            return false;
        }
        buffers.push_back(created);
        freeBuffers.push(created);
    }
    queueFullReported = false;
    out = freeBuffers.front();
    freeBuffers.pop();
    return true;
}

void play_openal(const AudioSampleBuffer &audio_buffer) {
    if (!device || !context) return;

    const ALenum format = format_for_channels(audio_buffer.getChannels());
    if (format == AL_NONE || audio_buffer.getData().empty()) return;

    reclaim_processed_buffers();

    ALuint b = 0;
    if (!acquire_buffer(b)) return;

    alBufferData(b,
                 format,
                 audio_buffer.getData().data(),
                 static_cast<ALsizei>(audio_buffer.getData().size()),
                 audio_buffer.getSampleRate());

    alSourceQueueBuffers(source, 1, &b);

    // Ensure playback is running, unless it is paused on purpose.
    ALint state = 0;
    alGetSourcei(source, AL_SOURCE_STATE, &state);
    if (state != AL_PLAYING && state != AL_PAUSED) alSourcePlay(source);
}

void pause_openal() {
    if (!device || !context) return;
    alSourcePause(source);
}

void resume_openal() {
    if (!device || !context) return;

    ALint state = 0;
    alGetSourcei(source, AL_SOURCE_STATE, &state);
    if (state == AL_PAUSED) alSourcePlay(source);
}

void flush_openal() {
    if (!device || !context) return;

    alSourceStop(source);
    ALint queued = 0;
    alGetSourcei(source, AL_BUFFERS_QUEUED, &queued);
    while (queued-- > 0) {
        ALuint b = 0;
        alSourceUnqueueBuffers(source, 1, &b);
        freeBuffers.push(b);
    }
    queueFullReported = false;
}

void drain_openal(const double max_seconds) {
    if (!device || !context) return;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(max_seconds);
    while (std::chrono::steady_clock::now() < deadline) {
        ALint state = 0;
        alGetSourcei(source, AL_SOURCE_STATE, &state);
        if (state != AL_PLAYING) return;
        std::this_thread::sleep_for(DRAIN_POLL_INTERVAL);
    }
}

int openal_queued_buffer_count() {
    if (!device || !context) return 0;

    ALint queued = 0;
    alGetSourcei(source, AL_BUFFERS_QUEUED, &queued);
    return queued;
}

int openal_buffer_count() {
    return static_cast<int>(buffers.size());
}

int openal_free_buffer_count() {
    return static_cast<int>(freeBuffers.size());
}

void destroy_openal_renderer() {
    if (!device) {
        return;
    }
    if (source) {
        alSourceStop(source);
        alDeleteSources(1, &source);
        source = 0;
    }
    if (!buffers.empty()) {
        alDeleteBuffers(static_cast<ALsizei>(buffers.size()), buffers.data());
        buffers.clear();
    }
    while (!freeBuffers.empty()) freeBuffers.pop();
    if (context) {
        alcMakeContextCurrent(nullptr);
        alcDestroyContext(context);
        context = nullptr;
    }
    if (device) {
        alcCloseDevice(device);
        device = nullptr;
    }
}
