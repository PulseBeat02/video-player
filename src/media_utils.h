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

#include <utility>

#include "utils.h"

extern "C" {
#include <libavutil/channel_layout.h>
#include <libavutil/frame.h>
}

struct SwsContext;
struct SwrContext;

// Runs a function when the scope ends, also when it ends by an exception.
template<class Function>
class ScopeExit {
public:
    explicit ScopeExit(Function function) : function(std::move(function)) {
    }

    ~ScopeExit() { function(); }

    ScopeExit(const ScopeExit &) = delete;

    ScopeExit &operator=(const ScopeExit &) = delete;

private:
    Function function;
};

// Size of a chroma plane dimension of a 4:2:0 picture whose luma dimension is luma_size.
constexpr int chroma_size(const int luma_size) {
    return (luma_size + 1) / 2;
}

// Output channel count of the audio resampler: mono stays mono, everything else is downmixed to stereo.
int output_channel_count(int input_channels);

// Converts frames of any pixel format and size to 8-bit YUV 4:2:0 with limited range.
// The scaler is rebuilt only when the width, height, pixel format, colour space or range of the source changes.
// Not thread-safe.
class Yuv420Converter {
public:
    Yuv420Converter() = default;

    ~Yuv420Converter();

    Yuv420Converter(const Yuv420Converter &) = delete;

    Yuv420Converter &operator=(const Yuv420Converter &) = delete;

    // Converts src into dst. dst is reallocated whenever its size does not match src. Throws std::runtime_error.
    void convert(const AVFrame *src, AVFrame *dst);

    void release();

    [[nodiscard]] int getRebuildCount() const { return rebuild_count; }

private:
    struct Key {
        int width = 0;
        int height = 0;
        int format = -1;
        int colorspace = -1;
        int range = -1;

        bool operator==(const Key &other) const = default;
    };

    void rebuild(const AVFrame *src, const Key &wanted);

    static void prepareDestination(AVFrame *dst, int width, int height);

    SwsContext *sws = nullptr;
    Key key;
    int rebuild_count = 0;
};

// Converts decoded audio to interleaved signed 16-bit samples with one (mono input) or two (everything else) channels.
// The resampler is rebuilt only when the channel layout, sample rate or sample format of the source changes.
// Not thread-safe.
class AudioResampler {
public:
    AudioResampler() = default;

    ~AudioResampler();

    AudioResampler(const AudioResampler &) = delete;

    AudioResampler &operator=(const AudioResampler &) = delete;

    // Returns false when src cannot be converted; dst is then unspecified.
    bool resample(const AVFrame *src, AVFrame *dst);

    void release();

    [[nodiscard]] int getOutputChannels() const { return output_layout.nb_channels; }

    [[nodiscard]] int getOutputSampleRate() const { return sample_rate; }

    [[nodiscard]] int getRebuildCount() const { return rebuild_count; }

private:
    [[nodiscard]] bool matches(const AVFrame *src) const;

    bool rebuild(const AVFrame *src);

    SwrContext *swr = nullptr;
    AVChannelLayout input_layout{};
    AVChannelLayout output_layout{};
    int sample_rate = 0;
    int sample_format = -1;
    int rebuild_count = 0;
};

// Parameters of the YUV to RGB conversion done by the fragment shader:
//   y' = (y - lumaOffset) * lumaScale, (u', v') = ((u, v) - 0.5) * chromaScale, rgb = matrix * (y', u', v').
// matrix is column-major, as glUniformMatrix3fv expects.
struct YuvToRgbParameters {
    float matrix[9];
    float lumaOffset;
    float lumaScale;
    float chromaScale;
};

// BT.2020 when colorspace is BT.2020 (NCL or CL), BT.709 when it is BT.709, BT.601 when it is a BT.601 family
// colour space, otherwise BT.709 for height >= 720 and BT.601 below. Returns an AVCOL_SPC_* value.
int resolve_colorspace(int colorspace, int height);

// color_range is an AVCOL_RANGE_* value; only JPEG (full) is treated as full range.
YuvToRgbParameters select_yuv_to_rgb(int colorspace, int color_range, int height);

// CPU version of the shader, used by tests.
void yuv_to_rgb(const YuvToRgbParameters &parameters, float y, float u, float v, float rgb[3]);

enum class LateFrameAction {
    Present,
    Drop,
    PresentAndRebase,
};

constexpr double DROP_THRESHOLD_SEC = 0.050;
constexpr int MAX_CONSECUTIVE_DROPS = 5;
constexpr double MAX_PRESENT_INTERVAL_SEC = 0.250;
constexpr double REBASE_LAG_SEC = 1.0;

// Decides what to do with a frame that is lagSec behind the clock. Frames more than DROP_THRESHOLD_SEC late are
// dropped, but never more than MAX_CONSECUTIVE_DROPS in a row and never for longer than MAX_PRESENT_INTERVAL_SEC
// since the last presented frame. A frame that is forced out while the lag is above REBASE_LAG_SEC also moves the
// clock, so the lag is not carried over to the next frames.
LateFrameAction decide_late_frame_action(double lagSec, int consecutiveDrops, double secondsSinceLastPresent);
