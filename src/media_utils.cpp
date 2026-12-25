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

#include "media_utils.h"

#include <stdexcept>

extern "C" {
#include <libavutil/opt.h>
#include <libavutil/pixdesc.h>
#include <libavutil/pixfmt.h>
#include <libavutil/samplefmt.h>
#include <libswresample/swresample.h>
#include <libswscale/swscale.h>
}

static_assert(COLORSPACE_UNSPECIFIED == AVCOL_SPC_UNSPECIFIED);
static_assert(COLOR_RANGE_UNSPECIFIED == AVCOL_RANGE_UNSPECIFIED);

namespace {
    constexpr int ALIGNMENT = 32;
    constexpr int SWS_FIXED_POINT_ONE = 1 << 16;

    constexpr double LIMITED_LUMA_OFFSET = 16.0 / 255.0;
    constexpr double LIMITED_LUMA_SCALE = 255.0 / 219.0;
    constexpr double LIMITED_CHROMA_SCALE = 255.0 / 224.0;

    constexpr double KR_601 = 0.299;
    constexpr double KB_601 = 0.114;
    constexpr double KR_709 = 0.2126;
    constexpr double KB_709 = 0.0722;
    constexpr double KR_2020 = 0.2627;
    constexpr double KB_2020 = 0.0593;

    constexpr int HD_MINIMUM_HEIGHT = 720;

    bool isFullRangeFormat(const int format) {
        switch (format) {
            case AV_PIX_FMT_YUVJ420P:
            case AV_PIX_FMT_YUVJ422P:
            case AV_PIX_FMT_YUVJ444P:
            case AV_PIX_FMT_YUVJ440P:
                return true;
            default:
                return false;
        }
    }

    bool isRgbFormat(const int format) {
        const AVPixFmtDescriptor *descriptor = av_pix_fmt_desc_get(static_cast<AVPixelFormat>(format));
        return descriptor && (descriptor->flags & (AV_PIX_FMT_FLAG_RGB | AV_PIX_FMT_FLAG_PAL));
    }
}

int output_channel_count(const int input_channels) {
    return input_channels == 1 ? 1 : 2;
}

Yuv420Converter::~Yuv420Converter() {
    release();
}

void Yuv420Converter::release() {
    if (sws) {
        sws_freeContext(sws);
        sws = nullptr;
    }
    key = Key{};
}

void Yuv420Converter::rebuild(const AVFrame *src, const Key &wanted) {
    release();
    SwsContext *context = sws_alloc_context();
    if (!context) {
        throw std::runtime_error("Could not allocate sws context");
    }

    const bool rgbSource = isRgbFormat(src->format);
    const int colorspace = rgbSource ? AVCOL_SPC_SMPTE170M : resolve_colorspace(src->colorspace, src->height);
    const int sourceRange =
            (!rgbSource && (src->color_range == AVCOL_RANGE_JPEG || isFullRangeFormat(src->format))) ? 1 : 0;

    if (av_opt_set_int(context, "srcw", src->width, 0) < 0 ||
        av_opt_set_int(context, "srch", src->height, 0) < 0 ||
        av_opt_set_int(context, "src_format", src->format, 0) < 0 ||
        av_opt_set_int(context, "dstw", src->width, 0) < 0 ||
        av_opt_set_int(context, "dsth", src->height, 0) < 0 ||
        av_opt_set_int(context, "dst_format", AV_PIX_FMT_YUV420P, 0) < 0 ||
        av_opt_set_int(context, "sws_flags", SWS_BILINEAR, 0) < 0 ||
        av_opt_set_int(context, "src_range", sourceRange, 0) < 0 ||
        av_opt_set_int(context, "dst_range", 0, 0) < 0 ||
        sws_init_context(context, nullptr, nullptr) < 0) {
        sws_freeContext(context);
        throw std::runtime_error("Could not initialize sws context");
    }

    const int *table = sws_getCoefficients(colorspace);
    if (sws_setColorspaceDetails(context, table, sourceRange, table, 0, 0, SWS_FIXED_POINT_ONE, SWS_FIXED_POINT_ONE) <
        0) {
        sws_freeContext(context);
        throw std::runtime_error("Could not configure sws colorspace details");
    }

    sws = context;
    key = wanted;
    ++rebuild_count;
}

void Yuv420Converter::prepareDestination(AVFrame *dst, const int width, const int height) {
    if (dst->buf[0] && dst->format == AV_PIX_FMT_YUV420P && dst->width == width && dst->height == height) {
        if (av_frame_make_writable(dst) < 0) {
            throw std::runtime_error("Could not make frame writable");
        }
        return;
    }
    av_frame_unref(dst);
    dst->format = AV_PIX_FMT_YUV420P;
    dst->width = width;
    dst->height = height;
    if (av_frame_get_buffer(dst, ALIGNMENT) < 0) {
        throw std::runtime_error("Could not allocate YUV420 buffer");
    }
}

void Yuv420Converter::convert(const AVFrame *src, AVFrame *dst) {
    const Key wanted{src->width, src->height, src->format, src->colorspace, src->color_range};
    if (!sws || !(wanted == key)) {
        rebuild(src, wanted);
    }
    prepareDestination(dst, src->width, src->height);
    sws_scale(sws, src->data, src->linesize, 0, src->height, dst->data, dst->linesize);

    const bool rgbSource = isRgbFormat(src->format);
    dst->colorspace = static_cast<AVColorSpace>(
        rgbSource ? AVCOL_SPC_SMPTE170M : resolve_colorspace(src->colorspace, src->height));
    dst->color_range = AVCOL_RANGE_MPEG;
    dst->pts = src->pts;
    dst->best_effort_timestamp = src->best_effort_timestamp;
}

AudioResampler::~AudioResampler() {
    release();
}

void AudioResampler::release() {
    swr_free(&swr);
    av_channel_layout_uninit(&input_layout);
    av_channel_layout_uninit(&output_layout);
    sample_rate = 0;
    sample_format = -1;
}

bool AudioResampler::matches(const AVFrame *src) const {
    return swr
           && src->sample_rate == sample_rate
           && src->format == sample_format
           && av_channel_layout_compare(&src->ch_layout, &input_layout) == 0;
}

bool AudioResampler::rebuild(const AVFrame *src) {
    release();
    const int channels = src->ch_layout.nb_channels;

    AVChannelLayout input{};
    if (av_channel_layout_copy(&input, &src->ch_layout) < 0) {
        return false;
    }
    AVChannelLayout resolvedInput{};
    if (input.order == AV_CHANNEL_ORDER_UNSPEC) {
        av_channel_layout_default(&resolvedInput, channels);
    } else if (av_channel_layout_copy(&resolvedInput, &input) < 0) {
        av_channel_layout_uninit(&input);
        return false;
    }
    AVChannelLayout output{};
    av_channel_layout_default(&output, output_channel_count(channels));

    const int ret = swr_alloc_set_opts2(
        &swr,
        &output, AV_SAMPLE_FMT_S16, src->sample_rate,
        &resolvedInput, static_cast<AVSampleFormat>(src->format), src->sample_rate,
        0, nullptr);
    av_channel_layout_uninit(&resolvedInput);
    if (ret < 0 || !swr || swr_init(swr) < 0) {
        swr_free(&swr);
        av_channel_layout_uninit(&input);
        av_channel_layout_uninit(&output);
        return false;
    }

    input_layout = input;
    output_layout = output;
    sample_rate = src->sample_rate;
    sample_format = src->format;
    ++rebuild_count;
    return true;
}

bool AudioResampler::resample(const AVFrame *src, AVFrame *dst) {
    if (src->ch_layout.nb_channels <= 0 || src->sample_rate <= 0) {
        return false;
    }
    if (!matches(src) && !rebuild(src)) {
        return false;
    }
    av_frame_unref(dst);
    dst->format = AV_SAMPLE_FMT_S16;
    if (av_channel_layout_copy(&dst->ch_layout, &output_layout) < 0) {
        return false;
    }
    dst->sample_rate = src->sample_rate;
    dst->nb_samples = src->nb_samples;
    if (av_frame_get_buffer(dst, 0) < 0) {
        return false;
    }
    const int converted = swr_convert(
        swr, dst->data, dst->nb_samples,
        const_cast<const uint8_t **>(src->extended_data), src->nb_samples);
    if (converted < 0) {
        return false;
    }
    dst->nb_samples = converted;
    dst->pts = src->pts;
    dst->best_effort_timestamp = src->best_effort_timestamp;
    return true;
}

int resolve_colorspace(const int colorspace, const int height) {
    if (colorspace == AVCOL_SPC_BT2020_NCL || colorspace == AVCOL_SPC_BT2020_CL) {
        return AVCOL_SPC_BT2020_NCL;
    }
    if (colorspace == AVCOL_SPC_BT709 || colorspace == AVCOL_SPC_BT470BG || colorspace == AVCOL_SPC_SMPTE170M) {
        return colorspace;
    }
    return height >= HD_MINIMUM_HEIGHT ? AVCOL_SPC_BT709 : AVCOL_SPC_SMPTE170M;
}

YuvToRgbParameters select_yuv_to_rgb(const int colorspace, const int color_range, const int height) {
    const int resolved = resolve_colorspace(colorspace, height);
    double kr = KR_601;
    double kb = KB_601;
    if (resolved == AVCOL_SPC_BT709) {
        kr = KR_709;
        kb = KB_709;
    } else if (resolved == AVCOL_SPC_BT2020_NCL) {
        kr = KR_2020;
        kb = KB_2020;
    }
    const double kg = 1.0 - kr - kb;
    const double redFromV = 2.0 * (1.0 - kr);
    const double blueFromU = 2.0 * (1.0 - kb);
    const double greenFromU = 2.0 * kb * (1.0 - kb) / kg;
    const double greenFromV = 2.0 * kr * (1.0 - kr) / kg;

    YuvToRgbParameters parameters{};
    // Columns: y, u, v.
    const float matrix[9] = {
        1.0f, 1.0f, 1.0f,
        0.0f, static_cast<float>(-greenFromU), static_cast<float>(blueFromU),
        static_cast<float>(redFromV), static_cast<float>(-greenFromV), 0.0f
    };
    for (int i = 0; i < 9; ++i) {
        parameters.matrix[i] = matrix[i];
    }
    if (color_range == AVCOL_RANGE_JPEG) {
        parameters.lumaOffset = 0.0f;
        parameters.lumaScale = 1.0f;
        parameters.chromaScale = 1.0f;
    } else {
        parameters.lumaOffset = static_cast<float>(LIMITED_LUMA_OFFSET);
        parameters.lumaScale = static_cast<float>(LIMITED_LUMA_SCALE);
        parameters.chromaScale = static_cast<float>(LIMITED_CHROMA_SCALE);
    }
    return parameters;
}

void yuv_to_rgb(const YuvToRgbParameters &parameters, const float y, const float u, const float v, float rgb[3]) {
    const float yy = (y - parameters.lumaOffset) * parameters.lumaScale;
    const float uu = (u - 0.5f) * parameters.chromaScale;
    const float vv = (v - 0.5f) * parameters.chromaScale;
    for (int row = 0; row < 3; ++row) {
        rgb[row] = parameters.matrix[row] * yy + parameters.matrix[3 + row] * uu + parameters.matrix[6 + row] * vv;
    }
}

LateFrameAction decide_late_frame_action(const double lagSec, const int consecutiveDrops,
                                         const double secondsSinceLastPresent) {
    if (lagSec <= DROP_THRESHOLD_SEC) {
        return LateFrameAction::Present;
    }
    const bool forced = consecutiveDrops >= MAX_CONSECUTIVE_DROPS || secondsSinceLastPresent >= MAX_PRESENT_INTERVAL_SEC;
    if (!forced) {
        return LateFrameAction::Drop;
    }
    return lagSec > REBASE_LAG_SEC ? LateFrameAction::PresentAndRebase : LateFrameAction::Present;
}
