/*
 * This file is part of Pulse Media Player, a media player written in C++
 * Copyright (C) Brandon Li <https://brandonli.me/>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>

#include "media_utils.h"
#include "utils.h"

constexpr long long NANOSECONDS_PER_SECOND = 1000000000LL;

struct AVFormatContext;
struct AVCodecContext;
struct AVCodec;
struct AVStream;
struct AVPacket;

// play() blocks its thread until playback ends. pause(), resume(), stop(), seek() and getCurrentTime() may be called
// from other threads. pause() and resume() call the listener's callbacks while holding a lock that play() takes before
// it returns, so a callback must not wait for play() to finish; onSeek() is called on the playback thread when the seek
// is performed. The listener is borrowed: play() forgets it before it returns, and the control methods do nothing but
// change the state while no play() is running.

class Player {
public:
    explicit Player(const char *url);

    ~Player();

    Player(Player &&) = delete;

    Player(const Player &) = delete;

    Player &operator=(const Player &) = delete;

    Player &operator=(Player &&) = delete;

    // Calls listener.onStop() exactly once, on the calling thread, when playback ends. Not called if play() throws.
    void play(PlayerEventAdapter &listener);

    void pause();

    void resume();

    void stop();

    void seek(double time_seconds);

    [[nodiscard]] bool isPaused() const { return paused.load(); }

    [[nodiscard]] bool isStopped() const { return stopped.load(); }

    [[nodiscard]] double getDuration() const;

    [[nodiscard]] double getCurrentTime() const;

private:
    void openInputFile(const char *url);

    void findVideoStream();

    void findAudioStream();

    void initializeDecoder();

    void initializeAudioDecoder();

    void allocateFrameResources();

    void cleanupAll();

    void cleanupFrames();

    void cleanupAudioFrame();

    void cleanupPacket();

    void cleanupDecoder();

    void cleanupAudioDecoder();

    void cleanupFormatContext();

    void convertToYUV420(AVFrame *src, AVFrame *dst);

    [[nodiscard]] int getYPlaneSize() const;

    [[nodiscard]] int getUVPlaneSize() const;

    [[nodiscard]] VideoPixelBuffer constructYUVFrameBuffer(const AVFrame *frame_ptr) const;

    [[nodiscard]] static int64_t getFrameTimestamp(const AVFrame *frame_ptr);

    static bool isValidTimestamp(int64_t ts);

    void initializeTimingIfNeeded(int64_t ts);

    [[nodiscard]] double calculateTargetTime(int64_t ts) const;

    void sleepUntilTargetTime(double target_time) const;

    void sleepForFrame(const AVFrame *frame_ptr);

    bool tryReceiveFrame(AVFrame *frame_ptr) const;

    static bool needsYUV420Conversion(const AVFrame *frame_ptr);

    AVFrame *getOutputFrame(AVFrame *frame_ptr, AVFrame *yuv420_ptr);

    void waitWhilePaused() const;

    [[nodiscard]] bool shouldStopProcessing() const;

    void processAndDisplayFrame(AVFrame *frame_ptr, AVFrame *yuv420_ptr,
                                const std::function<void(const VideoPixelBuffer &)> &callback);

    void drainDecoder(AVFrame *frame_ptr, AVFrame *yuv420_ptr,
                      const std::function<void(const VideoPixelBuffer &)> &callback);

    bool checkExternalStopRequest() const;

    void unreferencePacket() const;

    [[nodiscard]] bool isVideoPacket() const;

    [[nodiscard]] bool isAudioPacket() const;

    [[nodiscard]] AudioSampleBuffer constructAudioBuffer(const AVFrame *audio_frame_ptr) const;

    bool tryReceiveAudioFrame(AVFrame *audio_frame_ptr) const;

    bool resampleAudio(const AVFrame *src, AVFrame *dst);

    void processAudioPacket(const std::function<void(const AudioSampleBuffer &)> &callback);

    void drainAudioDecoder(AVFrame *audio_frame_ptr, AVFrame *audio_resampled_ptr,
                           const std::function<void(const AudioSampleBuffer &)> &callback);

    void handleSeekRequest();

    void performSeek(double time_seconds);

    bool trySendPacket() const;

    void processPacket(const std::function<void(const VideoPixelBuffer &)> &callback);

    bool readNextPacket() const;

    bool shouldContinuePlayback() const;

    void processVideoPacket(const std::function<void(const VideoPixelBuffer &)> &callback);

    void handlePacket(const std::function<void(const VideoPixelBuffer &)> &callback);

    void flushDecoder() const;

    void drainRemainingFrames(const std::function<void(const VideoPixelBuffer &)> &callback);

    void savePauseTime();

    void restoreTimeAfterPause();

    [[nodiscard]] double getElapsedTime() const;

    [[nodiscard]] double getElapsedTimeLocked() const;

    void resetTiming(int64_t base = 0);

    void setAdapter(PlayerEventAdapter *new_adapter);

    AVFormatContext *format_context = nullptr;
    AVCodecContext *decoder = nullptr;
    const AVCodec *codec = nullptr;
    AVPacket *packet = nullptr;
    AVFrame *frame = nullptr;
    AVFrame *yuv420 = nullptr;
    Yuv420Converter converter;

    AVCodecContext *audio_decoder = nullptr;
    const AVCodec *audio_codec = nullptr;
    AVFrame *audio_frame = nullptr;
    AVFrame *audio_resampled = nullptr;
    AudioResampler resampler;

    int video_stream_index = -1;
    int audio_stream_index = -1;
    int64_t stream_start = 0;
    double timebase = 0.0;
    double audio_timebase = 0.0;

    // start_time, base_ts and pause_time are guarded by timing_mutex. It is never held while sleeping or while
    // calling the listener.
    mutable std::mutex timing_mutex;
    std::chrono::steady_clock::time_point start_time{};
    std::atomic<bool> timing_started{false};
    int64_t base_ts = 0;
    double pause_time = 0.0;

    std::atomic<bool> paused{false};
    std::atomic<bool> stopped{false};
    std::atomic<bool> seek_requested{false};
    std::atomic<double> seek_target{0.0};

    // Written by play() under adapter_mutex; the control methods hold adapter_mutex while they use it.
    std::recursive_mutex adapter_mutex;
    std::atomic<PlayerEventAdapter *> adapter{nullptr};
};
