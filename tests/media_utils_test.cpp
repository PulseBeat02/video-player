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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>

#include "media_utils.h"
#include "test_support.h"

extern "C" {
#include <libavutil/common.h>
#include <libavutil/imgutils.h>
#include <libavutil/pixdesc.h>
#include <libavutil/samplefmt.h>
}

namespace {
    struct FrameDeleter {
        void operator()(AVFrame *frame) const { av_frame_free(&frame); }
    };

    using FramePointer = std::unique_ptr<AVFrame, FrameDeleter>;

    // Fills the three planes of a planar YUV frame. Chroma planes are height >> shift rows, rounded up.
    FramePointer makeYuvFrame(const AVPixelFormat format, const int width, const int height, const uint8_t luma,
                              const uint8_t chroma) {
        FramePointer frame(av_frame_alloc());
        frame->format = format;
        frame->width = width;
        frame->height = height;
        CHECK(av_frame_get_buffer(frame.get(), 32) >= 0);
        const AVPixFmtDescriptor *descriptor = av_pix_fmt_desc_get(format);
        for (int plane = 0; plane < 3; ++plane) {
            const int rows = plane == 0 ? height : AV_CEIL_RSHIFT(height, descriptor->log2_chroma_h);
            std::memset(frame->data[plane], plane == 0 ? luma : chroma, static_cast<size_t>(frame->linesize[plane]) * rows);
        }
        return frame;
    }

    FramePointer makeAudioFrame(const AVSampleFormat format, const int channels, const int rate, const int samples) {
        FramePointer frame(av_frame_alloc());
        frame->format = format;
        frame->sample_rate = rate;
        frame->nb_samples = samples;
        av_channel_layout_default(&frame->ch_layout, channels);
        CHECK(av_frame_get_buffer(frame.get(), 0) >= 0);
        for (int plane = 0; plane < AV_NUM_DATA_POINTERS && frame->extended_data[plane]; ++plane) {
            std::memset(frame->extended_data[plane], 0, static_cast<size_t>(frame->linesize[0]));
        }
        return frame;
    }

    bool near(const int value, const int expected, const int tolerance) {
        return std::abs(value - expected) <= tolerance;
    }

    int lastLuma(const AVFrame *frame) {
        return frame->data[0][(frame->height - 1) * frame->linesize[0] + frame->width - 1];
    }

    int lastChroma(const AVFrame *frame, const int plane) {
        const int rows = AV_CEIL_RSHIFT(frame->height, 1);
        const int columns = AV_CEIL_RSHIFT(frame->width, 1);
        return frame->data[plane][(rows - 1) * frame->linesize[plane] + columns - 1];
    }
}

TEST(chroma_size_rounds_up) {
    CHECK(chroma_size(0) == 0);
    CHECK(chroma_size(1) == 1);
    CHECK(chroma_size(4) == 2);
    CHECK(chroma_size(5) == 3);
    CHECK(chroma_size(1079) == 540);
}

TEST(converter_survives_resolution_and_format_changes) {
    Yuv420Converter converter;
    FramePointer destination(av_frame_alloc());

    const FramePointer small = makeYuvFrame(AV_PIX_FMT_YUV420P, 16, 16, 100, 128);
    converter.convert(small.get(), destination.get());
    CHECK(destination->width == 16 && destination->height == 16 && destination->format == AV_PIX_FMT_YUV420P);
    CHECK(near(lastLuma(destination.get()), 100, 2));

    // A larger 4:4:4 frame needs a bigger destination. Without the reallocation sws_scale writes past the old one.
    const FramePointer large = makeYuvFrame(AV_PIX_FMT_YUV444P, 64, 48, 120, 128);
    converter.convert(large.get(), destination.get());
    CHECK(destination->width == 64 && destination->height == 48 && destination->format == AV_PIX_FMT_YUV420P);
    CHECK(near(lastLuma(destination.get()), 120, 2));
    CHECK(near(lastChroma(destination.get(), 1), 128, 2));

    // Only the size changes now; the pixel format stays the same.
    const FramePointer larger = makeYuvFrame(AV_PIX_FMT_YUV444P, 99, 81, 140, 128);
    converter.convert(larger.get(), destination.get());
    CHECK(destination->width == 99 && destination->height == 81);
    CHECK(near(lastLuma(destination.get()), 140, 2));
    CHECK(near(lastChroma(destination.get(), 2), 128, 2));
}

TEST(converter_rebuilds_only_when_the_source_changes) {
    Yuv420Converter converter;
    FramePointer destination(av_frame_alloc());
    const FramePointer source = makeYuvFrame(AV_PIX_FMT_YUV444P, 32, 32, 90, 128);

    converter.convert(source.get(), destination.get());
    converter.convert(source.get(), destination.get());
    converter.convert(source.get(), destination.get());
    CHECK(converter.getRebuildCount() == 1);

    const FramePointer resized = makeYuvFrame(AV_PIX_FMT_YUV444P, 34, 32, 90, 128);
    converter.convert(resized.get(), destination.get());
    CHECK(converter.getRebuildCount() == 2);

    resized->color_range = AVCOL_RANGE_JPEG;
    converter.convert(resized.get(), destination.get());
    CHECK(converter.getRebuildCount() == 3);
}

TEST(converter_converts_full_range_to_limited_range_and_tags_the_result) {
    Yuv420Converter converter;
    FramePointer destination(av_frame_alloc());
    const FramePointer white = makeYuvFrame(AV_PIX_FMT_YUV444P, 16, 16, 255, 128);
    white->color_range = AVCOL_RANGE_JPEG;
    white->colorspace = AVCOL_SPC_BT709;

    converter.convert(white.get(), destination.get());
    CHECK(near(lastLuma(destination.get()), 235, 3));
    CHECK(destination->color_range == AVCOL_RANGE_MPEG);
    CHECK(destination->colorspace == AVCOL_SPC_BT709);

    const FramePointer black = makeYuvFrame(AV_PIX_FMT_YUV444P, 16, 16, 0, 128);
    black->color_range = AVCOL_RANGE_JPEG;
    black->colorspace = AVCOL_SPC_BT709;
    converter.convert(black.get(), destination.get());
    CHECK(near(lastLuma(destination.get()), 16, 3));
}

TEST(converter_tags_rgb_sources_as_bt601_limited) {
    Yuv420Converter converter;
    FramePointer destination(av_frame_alloc());
    FramePointer rgb(av_frame_alloc());
    rgb->format = AV_PIX_FMT_RGB24;
    rgb->width = 16;
    rgb->height = 16;
    CHECK(av_frame_get_buffer(rgb.get(), 32) >= 0);
    std::memset(rgb->data[0], 255, static_cast<size_t>(rgb->linesize[0]) * 16);

    converter.convert(rgb.get(), destination.get());
    CHECK(destination->colorspace == AVCOL_SPC_SMPTE170M);
    CHECK(destination->color_range == AVCOL_RANGE_MPEG);
    CHECK(near(lastLuma(destination.get()), 235, 3));
}

TEST(converter_rejects_frames_it_cannot_scale) {
    Yuv420Converter converter;
    FramePointer destination(av_frame_alloc());
    FramePointer broken(av_frame_alloc());
    broken->format = AV_PIX_FMT_YUV444P;

    bool thrown = false;
    try {
        converter.convert(broken.get(), destination.get());
    } catch (const std::runtime_error &) {
        thrown = true;
    }
    CHECK(thrown);
}

TEST(audio_output_channel_count) {
    CHECK(output_channel_count(1) == 1);
    CHECK(output_channel_count(2) == 2);
    CHECK(output_channel_count(6) == 2);
    CHECK(output_channel_count(8) == 2);
}

TEST(resampler_downmixes_surround_to_stereo) {
    AudioResampler resampler;
    FramePointer destination(av_frame_alloc());
    const int channelCounts[] = {1, 2, 6, 8};
    const int expectedChannels[] = {1, 2, 2, 2};

    for (int i = 0; i < 4; ++i) {
        const FramePointer source = makeAudioFrame(AV_SAMPLE_FMT_FLTP, channelCounts[i], 48000, 1024);
        CHECK(resampler.resample(source.get(), destination.get()));
        CHECK(destination->format == AV_SAMPLE_FMT_S16);
        CHECK(destination->nb_samples == 1024);
        CHECK(destination->ch_layout.nb_channels == expectedChannels[i]);
        CHECK(resampler.getOutputChannels() == expectedChannels[i]);
        CHECK(resampler.getOutputSampleRate() == 48000);
        CHECK(destination->linesize[0] >= 1024 * expectedChannels[i] * 2);
    }
}

TEST(resampler_mixes_the_front_left_channel_into_the_left_output) {
    AudioResampler resampler;
    FramePointer destination(av_frame_alloc());
    const FramePointer source = makeAudioFrame(AV_SAMPLE_FMT_FLTP, 6, 48000, 1024);
    auto *frontLeft = reinterpret_cast<float *>(source->extended_data[0]);
    for (int i = 0; i < 1024; ++i) {
        frontLeft[i] = 0.5f;
    }

    CHECK(resampler.resample(source.get(), destination.get()));
    const auto *samples = reinterpret_cast<const int16_t *>(destination->data[0]);
    CHECK(samples[0] > 1000);
    CHECK(samples[1] == 0);
}

TEST(resampler_is_not_rebuilt_between_identical_frames) {
    AudioResampler resampler;
    FramePointer destination(av_frame_alloc());
    const FramePointer surround = makeAudioFrame(AV_SAMPLE_FMT_FLTP, 6, 48000, 1024);

    for (int i = 0; i < 5; ++i) {
        CHECK(resampler.resample(surround.get(), destination.get()));
    }
    CHECK(resampler.getRebuildCount() == 1);

    const FramePointer otherRate = makeAudioFrame(AV_SAMPLE_FMT_FLTP, 6, 44100, 1024);
    CHECK(resampler.resample(otherRate.get(), destination.get()));
    CHECK(resampler.getRebuildCount() == 2);
    CHECK(resampler.getOutputSampleRate() == 44100);

    const FramePointer otherFormat = makeAudioFrame(AV_SAMPLE_FMT_S16, 6, 44100, 1024);
    CHECK(resampler.resample(otherFormat.get(), destination.get()));
    CHECK(resampler.getRebuildCount() == 3);
}

TEST(resampler_sizes_the_buffer_for_every_frame) {
    AudioResampler resampler;
    FramePointer destination(av_frame_alloc());

    const FramePointer shortFrame = makeAudioFrame(AV_SAMPLE_FMT_FLTP, 2, 48000, 100);
    CHECK(resampler.resample(shortFrame.get(), destination.get()));
    CHECK(destination->nb_samples == 100);

    const FramePointer longFrame = makeAudioFrame(AV_SAMPLE_FMT_FLTP, 2, 48000, 4096);
    CHECK(resampler.resample(longFrame.get(), destination.get()));
    CHECK(destination->nb_samples == 4096);
    CHECK(destination->linesize[0] >= 4096 * 2 * 2);
}

TEST(resampler_rejects_frames_without_channels) {
    AudioResampler resampler;
    FramePointer destination(av_frame_alloc());
    FramePointer empty(av_frame_alloc());
    empty->format = AV_SAMPLE_FMT_FLTP;
    empty->sample_rate = 48000;
    empty->nb_samples = 1024;

    CHECK(!resampler.resample(empty.get(), destination.get()));
}

namespace {
    // Inverse of the shader: encodes rgb with the given coefficients, then decodes it with select_yuv_to_rgb.
    void roundTrip(const double kr, const double kb, const bool fullRange, const int colorspace, const int height,
                   const float r, const float g, const float b) {
        const double kg = 1.0 - kr - kb;
        const double y = kr * r + kg * g + kb * b;
        const double u = (b - y) / (2.0 * (1.0 - kb));
        const double v = (r - y) / (2.0 * (1.0 - kr));
        const double lumaOffset = fullRange ? 0.0 : 16.0 / 255.0;
        const double lumaRange = fullRange ? 1.0 : 219.0 / 255.0;
        const double chromaRange = fullRange ? 1.0 : 224.0 / 255.0;

        const YuvToRgbParameters parameters =
                select_yuv_to_rgb(colorspace, fullRange ? AVCOL_RANGE_JPEG : AVCOL_RANGE_MPEG, height);
        float rgb[3];
        yuv_to_rgb(parameters, static_cast<float>(lumaOffset + y * lumaRange),
                   static_cast<float>(0.5 + u * chromaRange), static_cast<float>(0.5 + v * chromaRange), rgb);
        CHECK(std::fabs(rgb[0] - r) < 0.01f);
        CHECK(std::fabs(rgb[1] - g) < 0.01f);
        CHECK(std::fabs(rgb[2] - b) < 0.01f);
    }

    void roundTripColors(const double kr, const double kb, const bool fullRange, const int colorspace,
                         const int height) {
        const float colors[][3] = {
            {0, 0, 0}, {1, 1, 1}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 0}, {0.25f, 0.5f, 0.75f}
        };
        for (const auto &color: colors) {
            roundTrip(kr, kb, fullRange, colorspace, height, color[0], color[1], color[2]);
        }
    }
}

TEST(color_matrix_matches_the_encoding_matrix) {
    roundTripColors(0.2126, 0.0722, false, AVCOL_SPC_BT709, 1080);
    roundTripColors(0.2126, 0.0722, true, AVCOL_SPC_BT709, 1080);
    roundTripColors(0.299, 0.114, false, AVCOL_SPC_SMPTE170M, 480);
    roundTripColors(0.299, 0.114, true, AVCOL_SPC_BT470BG, 480);
}

TEST(color_matrix_chooses_by_height_when_the_colorspace_is_unspecified) {
    roundTripColors(0.2126, 0.0722, false, AVCOL_SPC_UNSPECIFIED, 720);
    roundTripColors(0.2126, 0.0722, false, AVCOL_SPC_UNSPECIFIED, 1080);
    roundTripColors(0.299, 0.114, false, AVCOL_SPC_UNSPECIFIED, 719);
    roundTripColors(0.299, 0.114, false, AVCOL_SPC_UNSPECIFIED, 480);
    roundTripColors(0.299, 0.114, true, AVCOL_SPC_UNSPECIFIED, 576);
}

TEST(color_matrix_honours_an_explicit_colorspace_over_the_height) {
    roundTripColors(0.2126, 0.0722, false, AVCOL_SPC_BT709, 480);
    roundTripColors(0.299, 0.114, false, AVCOL_SPC_SMPTE170M, 1080);
    CHECK(resolve_colorspace(AVCOL_SPC_BT709, 480) == AVCOL_SPC_BT709);
    CHECK(resolve_colorspace(AVCOL_SPC_BT470BG, 1080) == AVCOL_SPC_BT470BG);
    CHECK(resolve_colorspace(AVCOL_SPC_RGB, 1080) == AVCOL_SPC_BT709);
    CHECK(resolve_colorspace(AVCOL_SPC_UNSPECIFIED, 480) == AVCOL_SPC_SMPTE170M);
}

TEST(color_matrix_uses_the_range_of_the_frame) {
    const YuvToRgbParameters limited = select_yuv_to_rgb(AVCOL_SPC_BT709, AVCOL_RANGE_MPEG, 1080);
    const YuvToRgbParameters unspecified = select_yuv_to_rgb(AVCOL_SPC_BT709, AVCOL_RANGE_UNSPECIFIED, 1080);
    const YuvToRgbParameters full = select_yuv_to_rgb(AVCOL_SPC_BT709, AVCOL_RANGE_JPEG, 1080);

    CHECK(limited.lumaOffset > 0.06f && limited.lumaScale > 1.1f);
    CHECK(unspecified.lumaOffset == limited.lumaOffset && unspecified.lumaScale == limited.lumaScale);
    CHECK(full.lumaOffset == 0.0f && full.lumaScale == 1.0f && full.chromaScale == 1.0f);

    float black[3];
    float white[3];
    yuv_to_rgb(full, 0.0f, 0.5f, 0.5f, black);
    yuv_to_rgb(full, 1.0f, 0.5f, 0.5f, white);
    CHECK(std::fabs(black[0]) < 0.001f && std::fabs(white[0] - 1.0f) < 0.001f);

    // The same code values in limited range are not black and white.
    yuv_to_rgb(limited, 0.0f, 0.5f, 0.5f, black);
    CHECK(black[0] < -0.05f);
}

TEST(color_matrix_coefficients_differ_between_709_and_601) {
    const YuvToRgbParameters hd = select_yuv_to_rgb(AVCOL_SPC_UNSPECIFIED, AVCOL_RANGE_MPEG, 1080);
    const YuvToRgbParameters sd = select_yuv_to_rgb(AVCOL_SPC_UNSPECIFIED, AVCOL_RANGE_MPEG, 480);

    // Column 2 holds the V contribution: red from V is 2 * (1 - Kr).
    CHECK(std::fabs(hd.matrix[6] - 1.5748f) < 0.001f);
    CHECK(std::fabs(sd.matrix[6] - 1.402f) < 0.001f);
}

TEST(late_frames_are_dropped_but_never_forever) {
    CHECK(decide_late_frame_action(0.0, 0, 0.0) == LateFrameAction::Present);
    CHECK(decide_late_frame_action(-1.0, 0, 0.0) == LateFrameAction::Present);
    CHECK(decide_late_frame_action(DROP_THRESHOLD_SEC, 0, 0.0) == LateFrameAction::Present);
    CHECK(decide_late_frame_action(0.2, 0, 0.05) == LateFrameAction::Drop);
    CHECK(decide_late_frame_action(0.2, MAX_CONSECUTIVE_DROPS - 1, 0.05) == LateFrameAction::Drop);
    CHECK(decide_late_frame_action(0.2, MAX_CONSECUTIVE_DROPS, 0.05) == LateFrameAction::Present);
    CHECK(decide_late_frame_action(0.2, 0, MAX_PRESENT_INTERVAL_SEC) == LateFrameAction::Present);
}

TEST(late_frames_move_the_clock_only_for_a_large_lag) {
    CHECK(decide_late_frame_action(REBASE_LAG_SEC, MAX_CONSECUTIVE_DROPS, 0.0) == LateFrameAction::Present);
    CHECK(decide_late_frame_action(REBASE_LAG_SEC + 0.1, MAX_CONSECUTIVE_DROPS, 0.0) == LateFrameAction::PresentAndRebase);
    CHECK(decide_late_frame_action(REBASE_LAG_SEC + 0.1, 0, 0.0) == LateFrameAction::Drop);
}

TEST(permanently_slow_decoding_still_presents_frames) {
    // Every frame is 0.3 seconds behind and each decode takes 40 ms: a frame must come out at least every
    // MAX_CONSECUTIVE_DROPS + 1 frames.
    int consecutiveDrops = 0;
    int sinceLastPresent = 0;
    int longestRun = 0;
    double sinceLastPresentSec = 0.0;
    for (int frame = 0; frame < 1000; ++frame) {
        sinceLastPresentSec += 0.04;
        const LateFrameAction action = decide_late_frame_action(0.3, consecutiveDrops, sinceLastPresentSec);
        if (action == LateFrameAction::Drop) {
            ++consecutiveDrops;
            ++sinceLastPresent;
            longestRun = std::max(longestRun, sinceLastPresent);
            continue;
        }
        consecutiveDrops = 0;
        sinceLastPresent = 0;
        sinceLastPresentSec = 0.0;
    }
    CHECK(longestRun <= MAX_CONSECUTIVE_DROPS);
}

TEST(one_long_stall_is_caught_up_and_then_the_clock_is_rebased) {
    double lag = 5.0;
    int consecutiveDrops = 0;
    bool rebased = false;
    for (int frame = 0; frame < 20 && !rebased; ++frame) {
        const LateFrameAction action = decide_late_frame_action(lag, consecutiveDrops, 0.05);
        if (action == LateFrameAction::Drop) {
            ++consecutiveDrops;
            lag -= 0.04;
            continue;
        }
        rebased = action == LateFrameAction::PresentAndRebase;
        break;
    }
    CHECK(rebased);
}

TEST(normal_playback_never_drops) {
    for (int frame = 0; frame < 100; ++frame) {
        CHECK(decide_late_frame_action(0.004 * (frame % 5), 0, 0.04) == LateFrameAction::Present);
    }
}

namespace {
    FramePointer makeYuv10Frame(const AVPixelFormat format, const int width, const int height, const uint16_t luma,
                                const uint16_t chroma) {
        FramePointer frame(av_frame_alloc());
        frame->format = format;
        frame->width = width;
        frame->height = height;
        frame->color_range = AVCOL_RANGE_JPEG;
        frame->colorspace = AVCOL_SPC_BT709;
        CHECK(av_frame_get_buffer(frame.get(), 32) >= 0);
        const AVPixFmtDescriptor *descriptor = av_pix_fmt_desc_get(format);
        for (int plane = 0; plane < 3; ++plane) {
            const int rows = plane == 0 ? height : AV_CEIL_RSHIFT(height, descriptor->log2_chroma_h);
            const int cols = plane == 0 ? width : AV_CEIL_RSHIFT(width, descriptor->log2_chroma_w);
            const uint16_t value = plane == 0 ? luma : chroma;
            for (int r = 0; r < rows; ++r) {
                auto *row = reinterpret_cast<uint16_t *>(frame->data[plane] + r * frame->linesize[plane]);
                std::fill(row, row + cols, value);
            }
        }
        return frame;
    }

    FramePointer makeNv12Frame(const int width, const int height, const uint8_t luma, const uint8_t chroma) {
        FramePointer frame(av_frame_alloc());
        frame->format = AV_PIX_FMT_NV12;
        frame->width = width;
        frame->height = height;
        frame->color_range = AVCOL_RANGE_JPEG;
        frame->colorspace = AVCOL_SPC_BT709;
        CHECK(av_frame_get_buffer(frame.get(), 32) >= 0);
        std::memset(frame->data[0], luma, static_cast<size_t>(frame->linesize[0]) * height);
        const int chromaRows = AV_CEIL_RSHIFT(height, 1);
        std::memset(frame->data[1], chroma, static_cast<size_t>(frame->linesize[1]) * chromaRows);
        return frame;
    }
}

TEST(converter_converts_full_range_10bit_and_nv12_to_limited_range) {
    Yuv420Converter converter;
    FramePointer destination(av_frame_alloc());

    for (const AVPixelFormat format: {AV_PIX_FMT_YUV420P10, AV_PIX_FMT_YUV422P10}) {
        const FramePointer white = makeYuv10Frame(format, 16, 16, 1023, 512);
        converter.convert(white.get(), destination.get());
        CHECK(destination->color_range == AVCOL_RANGE_MPEG);
        CHECK(near(lastLuma(destination.get()), 235, 3));

        const FramePointer black = makeYuv10Frame(format, 16, 16, 0, 512);
        converter.convert(black.get(), destination.get());
        CHECK(destination->color_range == AVCOL_RANGE_MPEG);
        CHECK(near(lastLuma(destination.get()), 16, 3));
    }

    const FramePointer nv12White = makeNv12Frame(16, 16, 255, 128);
    converter.convert(nv12White.get(), destination.get());
    CHECK(destination->color_range == AVCOL_RANGE_MPEG);
    CHECK(near(lastLuma(destination.get()), 235, 3));

    const FramePointer nv12Black = makeNv12Frame(16, 16, 0, 128);
    converter.convert(nv12Black.get(), destination.get());
    CHECK(destination->color_range == AVCOL_RANGE_MPEG);
    CHECK(near(lastLuma(destination.get()), 16, 3));
}

TEST(converter_tags_pal8_hd_sources_as_bt601_limited_and_preserves_color) {
    Yuv420Converter converter;
    FramePointer destination(av_frame_alloc());

    for (const AVColorRange range: {AVCOL_RANGE_UNSPECIFIED, AVCOL_RANGE_JPEG}) {
        FramePointer pal(av_frame_alloc());
        pal->format = AV_PIX_FMT_PAL8;
        pal->width = 16;
        pal->height = 720;
        pal->color_range = range;
        CHECK(av_frame_get_buffer(pal.get(), 32) >= 0);
        auto *palette = reinterpret_cast<uint32_t *>(pal->data[1]);
        std::fill(palette, palette + 256, 0xFFFF0000u);
        std::memset(pal->data[0], 0, static_cast<size_t>(pal->linesize[0]) * 720);

        converter.convert(pal.get(), destination.get());
        CHECK(destination->colorspace == AVCOL_SPC_SMPTE170M);
        CHECK(destination->color_range == AVCOL_RANGE_MPEG);
        CHECK(near(lastLuma(destination.get()), 81, 4));
        CHECK(near(lastChroma(destination.get(), 1), 90, 4));
        CHECK(near(lastChroma(destination.get(), 2), 240, 4));
    }
}

TEST(color_matrix_supports_bt2020) {
    CHECK(resolve_colorspace(AVCOL_SPC_BT2020_NCL, 480) == AVCOL_SPC_BT2020_NCL);
    CHECK(resolve_colorspace(AVCOL_SPC_BT2020_CL, 480) == AVCOL_SPC_BT2020_NCL);
    roundTripColors(0.2627, 0.0593, false, AVCOL_SPC_BT2020_NCL, 2160);
    roundTripColors(0.2627, 0.0593, true, AVCOL_SPC_BT2020_NCL, 2160);
    roundTripColors(0.2627, 0.0593, false, AVCOL_SPC_BT2020_CL, 1080);
}
