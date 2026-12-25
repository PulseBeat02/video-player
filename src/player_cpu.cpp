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

#include "player_cpu.h"
#include "logging.h"

#include <chrono>
#include <stdexcept>
#include <thread>

extern "C" {
#include <libavformat/avformat.h>
#include <libavcodec/avcodec.h>
}

Player::Player(const char *url) {
    try {
        openInputFile(url);
        findVideoStream();
        findAudioStream();
        initializeDecoder();
        initializeAudioDecoder();
        allocateFrameResources();
    } catch (...) {
        cleanupAll();
        throw;
    }
}

Player::~Player() {
    cleanupAll();
}

void Player::cleanupAll() {
    converter.release();
    resampler.release();
    cleanupFrames();
    cleanupAudioFrame();
    cleanupPacket();
    cleanupDecoder();
    cleanupAudioDecoder();
    cleanupFormatContext();
}

void Player::openInputFile(const char *url) {
    if (const auto open_result = avformat_open_input(&format_context, url, nullptr, nullptr); open_result != 0) {
        throw std::runtime_error("Could not open input file");
    }
    if (const auto stream_info_result = avformat_find_stream_info(format_context, nullptr); stream_info_result < 0) {
        avformat_close_input(&format_context);
        throw std::runtime_error("Could not find stream information");
    }
}

void Player::findVideoStream() {
    const AVCodec *codec_ptr = nullptr;
    video_stream_index = av_find_best_stream(format_context, AVMEDIA_TYPE_VIDEO, -1, -1, &codec_ptr, 0);
    if (video_stream_index < 0) {
        avformat_close_input(&format_context);
        throw std::runtime_error("Could not find video stream");
    }

    const auto *video_stream = format_context->streams[video_stream_index];
    timebase = av_q2d(video_stream->time_base);
    stream_start = video_stream->start_time != AV_NOPTS_VALUE ? video_stream->start_time : 0;
    base_ts = stream_start;
    codec = codec_ptr;
}

void Player::findAudioStream() {
    const AVCodec *codec_ptr = nullptr;
    audio_stream_index = av_find_best_stream(format_context, AVMEDIA_TYPE_AUDIO, -1, -1, &codec_ptr, 0);
    if (audio_stream_index < 0) {
        return;
    }
    const auto *audio_stream = format_context->streams[audio_stream_index];
    audio_timebase = av_q2d(audio_stream->time_base);
    audio_codec = codec_ptr;
}

void Player::initializeDecoder() {
    decoder = avcodec_alloc_context3(codec);
    if (!decoder) {
        avformat_close_input(&format_context);
        throw std::runtime_error("Could not allocate decoder context");
    }
    decoder->thread_count = 0;

    const auto *video_stream = format_context->streams[video_stream_index];
    if (const auto params_result = avcodec_parameters_to_context(decoder, video_stream->codecpar); params_result < 0) {
        avcodec_free_context(&decoder);
        avformat_close_input(&format_context);
        throw std::runtime_error("Could not copy codec parameters");
    }

    if (const auto open_result = avcodec_open2(decoder, codec, nullptr); open_result != 0) {
        avcodec_free_context(&decoder);
        avformat_close_input(&format_context);
        throw std::runtime_error("Could not open codec");
    }
}

void Player::initializeAudioDecoder() {
    if (audio_stream_index < 0) {
        return;
    }
    audio_decoder = avcodec_alloc_context3(audio_codec);
    if (!audio_decoder) {
        return;
    }
    const auto *audio_stream = format_context->streams[audio_stream_index];
    if (const auto params_result = avcodec_parameters_to_context(audio_decoder, audio_stream->codecpar);
        params_result < 0) {
        avcodec_free_context(&audio_decoder);
        audio_decoder = nullptr;
        return;
    }
    if (const auto open_result = avcodec_open2(audio_decoder, audio_codec, nullptr); open_result != 0) {
        avcodec_free_context(&audio_decoder);
        audio_decoder = nullptr;
        return;
    }
}

void Player::allocateFrameResources() {
    packet = av_packet_alloc();
    frame = av_frame_alloc();
    yuv420 = av_frame_alloc();
    if (!packet || !frame || !yuv420) {
        throw std::runtime_error("Could not allocate AVPacket/AVFrame");
    }
    if (audio_decoder) {
        audio_frame = av_frame_alloc();
        audio_resampled = av_frame_alloc();
        if (!audio_frame || !audio_resampled) {
            throw std::runtime_error("Could not allocate audio AVFrame");
        }
    }
}

void Player::cleanupFrames() {
    av_frame_free(&yuv420);
    av_frame_free(&frame);
}

void Player::cleanupAudioFrame() {
    av_frame_free(&audio_resampled);
    av_frame_free(&audio_frame);
}

void Player::cleanupPacket() {
    av_packet_free(&packet);
}

void Player::cleanupDecoder() {
    avcodec_free_context(&decoder);
}

void Player::cleanupAudioDecoder() {
    avcodec_free_context(&audio_decoder);
}

void Player::cleanupFormatContext() {
    avformat_close_input(&format_context);
}

void Player::convertToYUV420(AVFrame *src, AVFrame *dst) {
    converter.convert(src, dst);
}

int Player::getYPlaneSize() const {
    const auto h = decoder->height;
    const auto linesize = frame->linesize[0];
    return linesize * h;
}

int Player::getUVPlaneSize() const {
    const auto h = decoder->height;
    const auto linesize = frame->linesize[1];
    return linesize * chroma_size(h);
}

VideoPixelBuffer Player::constructYUVFrameBuffer(const AVFrame *frame_ptr) const {
    const auto w = frame_ptr->width;
    const auto h = frame_ptr->height;
    const auto h2 = chroma_size(h);
    const auto y_span = std::span<const uint8_t>(frame_ptr->data[0], frame_ptr->linesize[0] * h);
    const auto u_span = std::span<const uint8_t>(frame_ptr->data[1], frame_ptr->linesize[1] * h2);
    const auto v_span = std::span<const uint8_t>(frame_ptr->data[2], frame_ptr->linesize[2] * h2);
    const int64_t ts = frame_ptr->best_effort_timestamp;
    const double pts_sec =
            isValidTimestamp(ts) ? static_cast<double>(ts) * timebase : 0.0;
    return {
        pts_sec,
        y_span, u_span, v_span,
        frame_ptr->linesize[0], frame_ptr->linesize[1], frame_ptr->linesize[2],
        w, h,
        frame_ptr->colorspace, frame_ptr->color_range
    };
}

int64_t Player::getFrameTimestamp(const AVFrame *frame_ptr) {
    if (frame_ptr->pts != AV_NOPTS_VALUE) {
        return frame_ptr->pts;
    }
    return frame_ptr->best_effort_timestamp;
}

bool Player::isValidTimestamp(const int64_t ts) {
    return ts != AV_NOPTS_VALUE;
}

void Player::initializeTimingIfNeeded(const int64_t ts) {
    std::lock_guard lock(timing_mutex);
    if (timing_started.load()) {
        return;
    }
    start_time = std::chrono::steady_clock::now();
    base_ts = ts;
    timing_started = true;
}

double Player::calculateTargetTime(const int64_t ts) const {
    std::lock_guard lock(timing_mutex);
    return static_cast<double>(ts - base_ts) * timebase;
}

void Player::sleepUntilTargetTime(const double target_time) const {
    constexpr auto slice = std::chrono::milliseconds(10);
    while (!shouldStopProcessing() && !seek_requested.load()) {
        if (paused.load()) {
            waitWhilePaused();
            continue;
        }
        std::chrono::steady_clock::time_point start;
        {
            std::lock_guard lock(timing_mutex);
            start = start_time;
        }
        const auto target_duration = std::chrono::duration<double>(target_time);
        const auto wake_time =
                start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(target_duration);
        const auto now = std::chrono::steady_clock::now();
        if (now >= wake_time) {
            break;
        }
        const auto remaining = wake_time - now;
        std::this_thread::sleep_for(remaining < slice ? remaining : slice);
    }
}

void Player::sleepForFrame(const AVFrame *frame_ptr) {
    const auto ts = getFrameTimestamp(frame_ptr);
    if (!isValidTimestamp(ts)) {
        return;
    }
    initializeTimingIfNeeded(ts);
    const auto target_time = calculateTargetTime(ts);
    sleepUntilTargetTime(target_time);
}

bool Player::tryReceiveFrame(AVFrame *frame_ptr) const {
    const auto ret = avcodec_receive_frame(decoder, frame_ptr);
    if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
        return false;
    }
    if (ret < 0) {
        log_error("Error receiving frame from decoder");
        return false;
    }
    return true;
}

bool Player::needsYUV420Conversion(const AVFrame *frame_ptr) {
    return frame_ptr->format != AV_PIX_FMT_YUV420P;
}

AVFrame *Player::getOutputFrame(AVFrame *frame_ptr, AVFrame *yuv420_ptr) {
    if (!needsYUV420Conversion(frame_ptr)) {
        return frame_ptr;
    }
    convertToYUV420(frame_ptr, yuv420_ptr);
    return yuv420_ptr;
}

void Player::waitWhilePaused() const {
    while (paused.load() && !shouldStopProcessing() && !seek_requested.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

bool Player::shouldStopProcessing() const {
    return stopped.load() || checkExternalStopRequest();
}

void Player::processAndDisplayFrame(AVFrame *frame_ptr, AVFrame *yuv420_ptr,
                                    const std::function<void(const VideoPixelBuffer &)> &callback) {
    const auto *output = getOutputFrame(frame_ptr, yuv420_ptr);
    waitWhilePaused();
    if (shouldStopProcessing() || seek_requested.load()) {
        return;
    }
    sleepForFrame(output);
    if (shouldStopProcessing() || seek_requested.load()) {
        return;
    }
    const auto buffer = constructYUVFrameBuffer(output);
    callback(buffer);
}

void Player::drainDecoder(AVFrame *frame_ptr, AVFrame *yuv420_ptr,
                          const std::function<void(const VideoPixelBuffer &)> &callback) {
    while (true) {
        if (!tryReceiveFrame(frame_ptr)) {
            break;
        }
        processAndDisplayFrame(frame_ptr, yuv420_ptr, callback);
        if (shouldStopProcessing() || seek_requested.load()) {
            break;
        }
    }
}

bool Player::checkExternalStopRequest() const {
    const PlayerEventAdapter *listener = adapter.load();
    return listener && listener->shouldStopPlayback();
}

void Player::unreferencePacket() const {
    av_packet_unref(packet);
}

bool Player::isVideoPacket() const {
    return packet->stream_index == video_stream_index;
}

bool Player::isAudioPacket() const {
    return audio_stream_index >= 0 && packet->stream_index == audio_stream_index;
}

void Player::handleSeekRequest() {
    if (!seek_requested.exchange(false)) {
        return;
    }
    performSeek(seek_target.load());
}

void Player::performSeek(const double time_seconds) {
    const auto timestamp = stream_start + static_cast<int64_t>(time_seconds / timebase);
    if (const auto seek_result = av_seek_frame(format_context, video_stream_index, timestamp, AVSEEK_FLAG_BACKWARD);
        seek_result < 0) {
        return;
    }
    avcodec_flush_buffers(decoder);
    if (audio_decoder) {
        avcodec_flush_buffers(audio_decoder);
    }
    resetTiming(timestamp);
    if (const PlayerEventAdapter *listener = adapter.load()) {
        listener->onSeek(time_seconds);
    }
}

bool Player::trySendPacket() const {
    if (const auto ret = avcodec_send_packet(decoder, packet); ret < 0 && ret != AVERROR(EAGAIN)) {
        log_error("Error sending packet to decoder");
        return false;
    }
    return true;
}

void Player::processPacket(const std::function<void(const VideoPixelBuffer &)> &callback) {
    if (!trySendPacket()) {
        return;
    }
    drainDecoder(frame, yuv420, callback);
}

bool Player::readNextPacket() const {
    return av_read_frame(format_context, packet) >= 0;
}

bool Player::shouldContinuePlayback() const {
    return !shouldStopProcessing();
}

void Player::processVideoPacket(const std::function<void(const VideoPixelBuffer &)> &callback) {
    if (!isVideoPacket()) {
        return;
    }
    processPacket(callback);
}

void Player::handlePacket(const std::function<void(const VideoPixelBuffer &)> &callback) {
    processVideoPacket(callback);
    if (isAudioPacket()) {
        waitWhilePaused();
        if (shouldStopProcessing() || seek_requested.load()) {
            return;
        }
        const std::function audio_callback = [&](const AudioSampleBuffer &a) {
            if (const PlayerEventAdapter *listener = adapter.load()) {
                listener->onAudio(a);
            }
        };
        processAudioPacket(audio_callback);
    }
}

void Player::flushDecoder() const {
    avcodec_send_packet(decoder, nullptr);
}

void Player::drainRemainingFrames(const std::function<void(const VideoPixelBuffer &)> &callback) {
    if (shouldStopProcessing() || seek_requested.load()) {
        return;
    }
    flushDecoder();
    drainDecoder(frame, yuv420, callback);
    if (audio_decoder && !shouldStopProcessing() && !seek_requested.load()) {
        avcodec_send_packet(audio_decoder, nullptr);
        const std::function audio_callback = [&](const AudioSampleBuffer &a) {
            if (const PlayerEventAdapter *listener = adapter.load()) {
                listener->onAudio(a);
            }
        };
        drainAudioDecoder(audio_frame, audio_resampled, audio_callback);
    }
}

void Player::setAdapter(PlayerEventAdapter *new_adapter) {
    std::lock_guard lock(adapter_mutex);
    adapter = new_adapter;
}

void Player::play(PlayerEventAdapter &listener) {
    stopped = false;
    setAdapter(&listener);
    const ScopeExit forgetListener([this] { setAdapter(nullptr); });
    listener.onStart();
    listener.onPlay();
    const std::function callback =
            [&](const VideoPixelBuffer &f) {
        listener.onFrame(f);
    };
    resetTiming(stream_start);
    while (shouldContinuePlayback()) {
        while (shouldContinuePlayback()) {
            handleSeekRequest();
            if (!readNextPacket()) {
                break;
            }
            handlePacket(callback);
            unreferencePacket();
        }
        drainRemainingFrames(callback);
        if (!seek_requested.load() || shouldStopProcessing()) {
            break;
        }
    }
    stopped = true;
    setAdapter(nullptr);
    listener.onStop();
}

void Player::savePauseTime() {
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double>(now - start_time);
    pause_time = elapsed.count();
}

void Player::pause() {
    {
        std::lock_guard lock(adapter_mutex);
        if (const PlayerEventAdapter *listener = adapter.load()) {
            listener->onPause();
        }
    }
    std::lock_guard lock(timing_mutex);
    if (paused.load()) {
        return;
    }
    if (timing_started.load()) {
        savePauseTime();
    } else {
        pause_time = 0.0;
    }
    paused = true;
}

void Player::restoreTimeAfterPause() {
    using Clock = std::chrono::steady_clock;
    const auto pause_duration =
            std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(pause_time));
    start_time = Clock::now() - pause_duration;
}

void Player::resume() {
    {
        std::lock_guard lock(adapter_mutex);
        if (const PlayerEventAdapter *listener = adapter.load()) {
            listener->onResume();
        }
    }
    std::lock_guard lock(timing_mutex);
    if (!paused.load()) {
        return;
    }
    restoreTimeAfterPause();
    paused = false;
}

void Player::stop() {
    stopped = true;
}

void Player::seek(const double time_seconds) {
    seek_target = time_seconds;
    seek_requested = true;
}

double Player::getDuration() const {
    if (!format_context) {
        return 0.0;
    }
    return static_cast<double>(format_context->duration) / AV_TIME_BASE;
}

double Player::getElapsedTimeLocked() const {
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double>(now - start_time);
    return elapsed.count();
}

double Player::getElapsedTime() const {
    std::lock_guard lock(timing_mutex);
    return getElapsedTimeLocked();
}

double Player::getCurrentTime() const {
    std::lock_guard lock(timing_mutex);
    const double base = static_cast<double>(base_ts - stream_start) * timebase;
    if (!timing_started.load()) {
        return base;
    }
    return base + (paused.load() ? pause_time : getElapsedTimeLocked());
}

AudioSampleBuffer Player::constructAudioBuffer(const AVFrame *audio_frame_ptr) const {
    const int channels = resampler.getOutputChannels();
    const auto data_span = std::span<const uint8_t>(audio_frame_ptr->data[0],
                                                     audio_frame_ptr->nb_samples * channels * 2);
    const int64_t ts = audio_frame_ptr->best_effort_timestamp;
    const double pts_sec = isValidTimestamp(ts) ? static_cast<double>(ts) * audio_timebase : 0.0;
    return {
        pts_sec,
        data_span,
        resampler.getOutputSampleRate(),
        channels,
        audio_frame_ptr->nb_samples
    };
}

bool Player::tryReceiveAudioFrame(AVFrame *audio_frame_ptr) const {
    const auto ret = avcodec_receive_frame(audio_decoder, audio_frame_ptr);
    if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
        return false;
    }
    if (ret < 0) {
        return false;
    }
    return true;
}

bool Player::resampleAudio(const AVFrame *src, AVFrame *dst) {
    return resampler.resample(src, dst);
}

void Player::processAudioPacket(const std::function<void(const AudioSampleBuffer &)> &callback) {
    if (!audio_decoder) {
        return;
    }
    if (const auto ret = avcodec_send_packet(audio_decoder, packet); ret < 0 && ret != AVERROR(EAGAIN)) {
        return;
    }
    drainAudioDecoder(audio_frame, audio_resampled, callback);
}

void Player::drainAudioDecoder(AVFrame *audio_frame_ptr, AVFrame *audio_resampled_ptr,
                                const std::function<void(const AudioSampleBuffer &)> &callback) {
    while (true) {
        if (!tryReceiveAudioFrame(audio_frame_ptr)) {
            break;
        }
        if (resampleAudio(audio_frame_ptr, audio_resampled_ptr)) {
            const auto buffer = constructAudioBuffer(audio_resampled_ptr);
            callback(buffer);
        }
        if (shouldStopProcessing() || seek_requested.load()) {
            break;
        }
    }
}

void Player::resetTiming(const int64_t base) {
    std::lock_guard lock(timing_mutex);
    timing_started = false;
    pause_time = 0.0;
    base_ts = base;
}
