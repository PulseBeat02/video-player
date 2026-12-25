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
#include <mutex>
#include <queue>
#include <thread>
#include <vector>
#include <AL/al.h>
#include <AL/alc.h>

static std::mutex alMutex;
static ALCdevice *device = nullptr;
static ALCcontext *context = nullptr;
static ALuint source = 0;
static std::vector<ALuint> buffers;
static int gSampleRate = 0;
static int gChannels = 0;
static std::queue<ALuint> freeBuffers;
static std::queue<double> queuedDurations;
static double queuedDurationSeconds = 0.0;
static bool pausedByUser = false;
static bool queueFullReported = false;

constexpr int NUM_BUFFERS = 4;
constexpr int NUM_CHANNELS = 2;
constexpr int SAMPLE_RATE = 44100;

// Upper bound of queued audio duration and a safety-net cap on buffer count (3 s of 40-sample frames at 48 kHz is 3600).
constexpr double MAX_QUEUED_SECONDS = 3.0;
constexpr size_t MAX_BUFFERS = 4096;

constexpr std::chrono::milliseconds DRAIN_POLL_INTERVAL{10};
constexpr std::chrono::milliseconds BACKPRESSURE_POLL_INTERVAL{5};
constexpr std::chrono::seconds MAX_BACKPRESSURE_WAIT{5};

void init_openal_renderer() {
    std::lock_guard lock(alMutex);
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
    while (!queuedDurations.empty()) queuedDurations.pop();
    queuedDurationSeconds = 0.0;
    pausedByUser = false;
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
        if (!queuedDurations.empty()) {
            queuedDurationSeconds -= queuedDurations.front();
            queuedDurations.pop();
            if (queuedDurationSeconds < 0.0) {
                queuedDurationSeconds = 0.0;
            }
        }
    }
}

static void report_queue_full_once() {
    if (!queueFullReported) {
        log_error("Audio queue is full, dropping audio.");
        queueFullReported = true;
    }
}

// Returns false when no buffer is available.
static bool acquire_buffer(ALuint &out) {
    if (freeBuffers.empty()) {
        if (buffers.size() >= MAX_BUFFERS) {
            report_queue_full_once();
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
    out = freeBuffers.front();
    freeBuffers.pop();
    return true;
}

static bool has_queue_capacity_locked() {
    return queuedDurationSeconds < MAX_QUEUED_SECONDS && (!freeBuffers.empty() || buffers.size() < MAX_BUFFERS);
}

void play_openal(const AudioSampleBuffer &audio_buffer, const std::function<bool()> &should_abort) {
    const ALenum format = format_for_channels(audio_buffer.getChannels());
    if (format == AL_NONE || audio_buffer.getData().empty() ||
        audio_buffer.getSampleRate() <= 0 || audio_buffer.getNumSamples() <= 0) {
        return;
    }

    const double chunkDuration =
            static_cast<double>(audio_buffer.getNumSamples()) / static_cast<double>(audio_buffer.getSampleRate());

    const auto deadline = std::chrono::steady_clock::now() + MAX_BACKPRESSURE_WAIT;
    while (true) {
        {
            std::lock_guard lock(alMutex);
            if (!device || !context) return;
            reclaim_processed_buffers();
            if (pausedByUser || has_queue_capacity_locked()) {
                break;
            }
            ALint state = 0;
            alGetSourcei(source, AL_SOURCE_STATE, &state);
            if (state != AL_PLAYING && !queuedDurations.empty()) {
                alSourcePlay(source);
            }
        }
        if (should_abort && should_abort()) {
            return;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        std::this_thread::sleep_for(BACKPRESSURE_POLL_INTERVAL);
    }

    std::lock_guard lock(alMutex);
    if (!device || !context) return;
    // Read before reclaiming, so that every buffer of a stopped source has been played and is reclaimed.
    ALint stateBefore = 0;
    alGetSourcei(source, AL_SOURCE_STATE, &stateBefore);
    reclaim_processed_buffers();
    if (!pausedByUser && queuedDurationSeconds >= MAX_QUEUED_SECONDS) {
        report_queue_full_once();
        return;
    }

    ALuint b = 0;
    if (!acquire_buffer(b)) return;

    alBufferData(b,
                 format,
                 audio_buffer.getData().data(),
                 static_cast<ALsizei>(audio_buffer.getData().size()),
                 audio_buffer.getSampleRate());

    // A stopped source counts new buffers as already played; an initial one keeps them until it is started.
    if (stateBefore == AL_STOPPED) alSourceRewind(source);
    alSourceQueueBuffers(source, 1, &b);
    queuedDurations.push(chunkDuration);
    queuedDurationSeconds += chunkDuration;

    if (!pausedByUser) {
        ALint state = 0;
        alGetSourcei(source, AL_SOURCE_STATE, &state);
        if (state != AL_PLAYING) alSourcePlay(source);
    }
}

void pause_openal() {
    std::lock_guard lock(alMutex);
    if (!device || !context) return;
    pausedByUser = true;
    alSourcePause(source);
}

void resume_openal() {
    std::lock_guard lock(alMutex);
    if (!device || !context) return;
    pausedByUser = false;

    ALint state = 0;
    ALint queued = 0;
    alGetSourcei(source, AL_SOURCE_STATE, &state);
    alGetSourcei(source, AL_BUFFERS_QUEUED, &queued);
    // A stopped source only holds audio that has been played, so starting it would repeat that audio.
    if ((state == AL_PAUSED || state == AL_INITIAL) && queued > 0) alSourcePlay(source);
}

void flush_openal() {
    std::lock_guard lock(alMutex);
    if (!device || !context) return;

    alSourceStop(source);
    // Unlike alSourceUnqueueBuffers, this also empties the queue of a source that has never been started.
    alSourcei(source, AL_BUFFER, 0);
    while (!freeBuffers.empty()) freeBuffers.pop();
    for (const ALuint b: buffers) freeBuffers.push(b);
    while (!queuedDurations.empty()) queuedDurations.pop();
    queuedDurationSeconds = 0.0;
    queueFullReported = false;
}

void drain_openal(const double max_seconds, const std::function<bool()> &should_abort) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(max_seconds);
    while (std::chrono::steady_clock::now() < deadline) {
        if (should_abort && should_abort()) return;
        {
            std::lock_guard lock(alMutex);
            if (!device || !context) return;
            ALint state = 0;
            alGetSourcei(source, AL_SOURCE_STATE, &state);
            if (state != AL_PLAYING) return;
        }
        std::this_thread::sleep_for(DRAIN_POLL_INTERVAL);
    }
}

int openal_queued_buffer_count() {
    std::lock_guard lock(alMutex);
    if (!device || !context) return 0;

    ALint queued = 0;
    alGetSourcei(source, AL_BUFFERS_QUEUED, &queued);
    return queued;
}

int openal_buffer_count() {
    std::lock_guard lock(alMutex);
    return static_cast<int>(buffers.size());
}

int openal_free_buffer_count() {
    std::lock_guard lock(alMutex);
    return static_cast<int>(freeBuffers.size());
}

void destroy_openal_renderer() {
    std::lock_guard lock(alMutex);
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
    while (!queuedDurations.empty()) queuedDurations.pop();
    queuedDurationSeconds = 0.0;
    pausedByUser = false;
    queueFullReported = false;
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
