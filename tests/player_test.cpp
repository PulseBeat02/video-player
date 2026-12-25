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

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include "player_cpu.h"
#include "player_gpu.h"
#include "test_support.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}

namespace {
    using Clock = std::chrono::steady_clock;

    constexpr std::chrono::milliseconds PAUSE_OBSERVATION{200};

    double secondsSince(const Clock::time_point start) {
        return std::chrono::duration<double>(Clock::now() - start).count();
    }

    // A listener that lives on the test's stack, like the one in main.cpp, and records what it is told.
    struct Recorder {
        PlayerEventAdapter adapter;
        Y4mSpec spec;

        std::atomic<int> starts{0};
        std::atomic<int> pauses{0};
        std::atomic<int> resumes{0};
        std::atomic<int> stops{0};
        std::atomic<int> seeks{0};
        std::atomic<int> frames{0};
        std::atomic<int> redraws{0};
        std::atomic<int> audioChunks{0};
        std::atomic<bool> stopRequested{false};
        std::thread::id stopThread;

        std::vector<int> frameNumbers;
        std::vector<double> times;

        // Called for every frame with its index, on the playback thread.
        std::function<void(int)> frameHook;
        // Called for every frame, to inspect the buffer.
        std::function<void(const VideoPixelBuffer &)> bufferHook;
        std::function<double()> clock;

        explicit Recorder(const Y4mSpec &specification) : spec(specification) {
            adapter.onStart = [this] { ++starts; };
            adapter.onPause = [this] { ++pauses; };
            adapter.onResume = [this] { ++resumes; };
            adapter.onStop = [this] {
                ++stops;
                stopThread = std::this_thread::get_id();
            };
            adapter.onSeek = [this](double) { ++seeks; };
            adapter.onRedraw = [this] { ++redraws; };
            adapter.onAudio = [this](const AudioSampleBuffer &) { ++audioChunks; };
            adapter.shouldStopPlayback = [this] { return stopRequested.load(); };
            adapter.onFrame = [this](const VideoPixelBuffer &buffer) { onFrame(buffer); };
        }

        void onFrame(const VideoPixelBuffer &buffer) {
            if (bufferHook) {
                bufferHook(buffer);
            }
            const int index = frames.load();
            frameNumbers.push_back(frame_number_from_luma(spec, buffer.getYPlaneBuffer()[0]));
            times.push_back(clock ? clock() : 0.0);
            ++frames;
            if (frameHook) {
                frameHook(index);
            }
        }
    };

    template<class PlayerType>
    void expectConstructionToFail(const std::string &path) {
        bool thrown = false;
        try {
            PlayerType player(path.c_str());
        } catch (const std::runtime_error &) {
            thrown = true;
        }
        CHECK(thrown);
    }

    template<class PlayerType>
    void checkConstructionFailsCleanly() {
        const TemporaryDirectory directory;
        expectConstructionToFail<PlayerType>(directory.path("missing.y4m"));
        expectConstructionToFail<PlayerType>(directory.writeFile("garbage.y4m", "this is not a video"));
        expectConstructionToFail<PlayerType>(directory.writeFile("header-only.y4m", "YUV4MPEG2 W0 H0 F25:1 C420\n"));
    }

    template<class PlayerType>
    void checkControlMethodsWithoutAListener() {
        const TemporaryDirectory directory;
        const Y4mSpec spec;
        PlayerType player(directory.writeY4m("video.y4m", spec).c_str());
        Recorder recorder(spec);

        player.pause();
        player.resume();
        player.stop();
        player.seek(0.0);
        CHECK(recorder.pauses == 0 && recorder.resumes == 0);

        player.play(recorder.adapter);
        CHECK(recorder.stops == 1);

        const int seeksAfterPlay = recorder.seeks;
        player.pause();
        player.resume();
        player.stop();
        player.seek(0.0);
        CHECK(recorder.pauses == 0 && recorder.resumes == 0);
        CHECK(recorder.seeks == seeksAfterPlay);
        CHECK(recorder.stops == 1);
    }

    template<class PlayerType>
    void checkStopFiresOnceOnThePlaybackThread() {
        const TemporaryDirectory directory;
        Y4mSpec spec;
        spec.frames = 200;

        {
            Y4mSpec shortSpec;
            PlayerType player(directory.writeY4m("short.y4m", shortSpec).c_str());
            Recorder recorder(shortSpec);
            player.play(recorder.adapter);
            CHECK(recorder.starts == 1);
            CHECK(recorder.stops == 1);
            CHECK(recorder.stopThread == std::this_thread::get_id());
            CHECK(recorder.frames > 0 && recorder.frames <= shortSpec.frames);
        }
        {
            PlayerType player(directory.writeY4m("long.y4m", spec).c_str());
            Recorder recorder(spec);
            recorder.frameHook = [&](const int index) {
                if (index == 2) {
                    player.stop();
                }
            };
            player.play(recorder.adapter);
            CHECK(recorder.stops == 1);
            CHECK(recorder.frames <= 4);
            CHECK(player.isStopped());
        }
        {
            PlayerType player(directory.writeY4m("long2.y4m", spec).c_str());
            Recorder recorder(spec);
            std::thread stopper([&] {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                player.stop();
            });
            const auto start = Clock::now();
            player.play(recorder.adapter);
            stopper.join();
            CHECK(recorder.stops == 1);
            CHECK(secondsSince(start) < 1.5);
        }
    }

    template<class PlayerType>
    void checkStopRequestWhilePaused() {
        const TemporaryDirectory directory;
        Y4mSpec spec;
        spec.frames = 100;
        PlayerType player(directory.writeY4m("video.y4m", spec).c_str());
        Recorder recorder(spec);
        std::thread controller;
        recorder.frameHook = [&](const int index) {
            if (index == 2) {
                player.pause();
                controller = std::thread([&] {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    recorder.stopRequested = true;
                });
            }
        };

        const auto start = Clock::now();
        player.play(recorder.adapter);
        controller.join();
        CHECK(secondsSince(start) < 3.0);
        CHECK(recorder.stops == 1);
    }

    template<class PlayerType>
    void checkPositionIsFrozenWhilePaused() {
        const TemporaryDirectory directory;
        Y4mSpec spec;
        spec.frames = 100;
        PlayerType player(directory.writeY4m("video.y4m", spec).c_str());
        Recorder recorder(spec);
        double before = -1.0;
        double after = -1.0;
        std::thread controller;
        recorder.frameHook = [&](const int index) {
            if (index == 5) {
                player.pause();
                controller = std::thread([&] {
                    before = player.getCurrentTime();
                    std::this_thread::sleep_for(PAUSE_OBSERVATION);
                    after = player.getCurrentTime();
                    player.resume();
                });
            }
        };

        player.play(recorder.adapter);
        controller.join();
        CHECK(before > 0.02 && before < 0.2);
        CHECK(std::fabs(after - before) < 0.02);
    }

    template<class PlayerType>
    void checkSeekMovesThePosition(const int seekFrame, const double seekSeconds, const int expectedFrame) {
        const TemporaryDirectory directory;
        Y4mSpec spec;
        spec.frames = 100;
        spec.lumaStep = 2;
        PlayerType player(directory.writeY4m("video.y4m", spec).c_str());
        Recorder recorder(spec);
        recorder.clock = [&] { return player.getCurrentTime(); };
        recorder.frameHook = [&](const int index) {
            if (index == seekFrame) {
                player.seek(seekSeconds);
            }
        };

        const auto start = Clock::now();
        player.play(recorder.adapter);
        const double elapsed = secondsSince(start);

        const size_t afterSeek = static_cast<size_t>(seekFrame) + 1;
        CHECK(recorder.frameNumbers.size() > afterSeek);
        // No packet read before the seek may reach the decoder after it.
        CHECK(std::abs(recorder.frameNumbers[afterSeek] - expectedFrame) <= 2);
        CHECK(std::fabs(recorder.times[afterSeek] - seekSeconds) < 0.1);
        CHECK(recorder.seeks == 1);
        CHECK(recorder.stops == 1);
        CHECK(elapsed < 3.0);
    }

    template<class PlayerType>
    void checkSeekForwardDoesNotStall() {
        const TemporaryDirectory directory;
        Y4mSpec spec;
        spec.frames = 100;
        PlayerType player(directory.writeY4m("video.y4m", spec).c_str());
        Recorder recorder(spec);
        recorder.frameHook = [&](const int index) {
            if (index == 2) {
                player.seek(0.5);
            }
        };

        const auto start = Clock::now();
        player.play(recorder.adapter);
        CHECK(secondsSince(start) < 0.9);
    }

    template<class PlayerType>
    void checkOddChromaPlanesAreComplete() {
        const TemporaryDirectory directory;
        Y4mSpec spec;
        spec.width = 5;
        spec.height = 5;
        spec.frames = 3;
        PlayerType player(directory.writeY4m("odd.y4m", spec).c_str());
        Recorder recorder(spec);
        recorder.bufferHook = [](const VideoPixelBuffer &buffer) {
            CHECK(buffer.getWidth() == 5 && buffer.getHeight() == 5);
            CHECK(buffer.getUPlaneBuffer().size() >= static_cast<size_t>(buffer.getUPitch()) * 3);
            CHECK(buffer.getVPlaneBuffer().size() >= static_cast<size_t>(buffer.getVPitch()) * 3);
            CHECK(buffer.getURow(2)[2] == 77);
            CHECK(buffer.getVRow(2)[2] == 88);
        };

        player.play(recorder.adapter);
        CHECK(recorder.frames > 0);
    }

    template<class PlayerType>
    void checkPauseAndResumeFromAnotherThread() {
        const TemporaryDirectory directory;
        Y4mSpec spec;
        spec.frames = 60;
        PlayerType player(directory.writeY4m("video.y4m", spec).c_str());
        Recorder recorder(spec);
        std::atomic<bool> done{false};
        std::thread controller([&] {
            while (!done.load()) {
                player.pause();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                player.resume();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            player.resume();
        });

        const auto start = Clock::now();
        player.play(recorder.adapter);
        done = true;
        controller.join();
        CHECK(recorder.frames > 0);
        CHECK(recorder.stops == 1);
        CHECK(!player.isPaused());
        CHECK(secondsSince(start) < 10.0);
    }
}

TEST(cpu_player_construction_fails_cleanly) {
    checkConstructionFailsCleanly<Player>();
}

TEST(gpu_player_construction_fails_cleanly) {
    checkConstructionFailsCleanly<PlayerGPU>();
}

TEST(cpu_player_control_methods_without_a_listener) {
    checkControlMethodsWithoutAListener<Player>();
}

TEST(gpu_player_control_methods_without_a_listener) {
    checkControlMethodsWithoutAListener<PlayerGPU>();
}

TEST(cpu_player_stop_fires_once) {
    checkStopFiresOnceOnThePlaybackThread<Player>();
}

TEST(gpu_player_stop_fires_once) {
    checkStopFiresOnceOnThePlaybackThread<PlayerGPU>();
}

TEST(cpu_player_honours_a_stop_request_while_paused) {
    checkStopRequestWhilePaused<Player>();
}

TEST(gpu_player_honours_a_stop_request_while_paused) {
    checkStopRequestWhilePaused<PlayerGPU>();
}

TEST(cpu_player_position_is_frozen_while_paused) {
    checkPositionIsFrozenWhilePaused<Player>();
}

TEST(gpu_player_position_is_frozen_while_paused) {
    checkPositionIsFrozenWhilePaused<PlayerGPU>();
}

TEST(cpu_player_seek_forward) {
    checkSeekMovesThePosition<Player>(2, 0.5, 50);
}

TEST(gpu_player_seek_forward) {
    checkSeekMovesThePosition<PlayerGPU>(2, 0.5, 50);
}

TEST(cpu_player_seek_backward) {
    checkSeekMovesThePosition<Player>(40, 0.1, 10);
}

TEST(gpu_player_seek_backward) {
    checkSeekMovesThePosition<PlayerGPU>(40, 0.1, 10);
}

TEST(cpu_player_seek_forward_does_not_stall) {
    checkSeekForwardDoesNotStall<Player>();
}

TEST(gpu_player_seek_forward_does_not_stall) {
    checkSeekForwardDoesNotStall<PlayerGPU>();
}

TEST(cpu_player_odd_chroma) {
    checkOddChromaPlanesAreComplete<Player>();
}

TEST(gpu_player_odd_chroma) {
    checkOddChromaPlanesAreComplete<PlayerGPU>();
}

TEST(cpu_player_pause_and_resume_from_another_thread) {
    checkPauseAndResumeFromAnotherThread<Player>();
}

TEST(gpu_player_pause_and_resume_from_another_thread) {
    checkPauseAndResumeFromAnotherThread<PlayerGPU>();
}

TEST(gpu_player_redraws_instead_of_presenting_again_while_paused) {
    const TemporaryDirectory directory;
    Y4mSpec spec;
    spec.frames = 100;
    PlayerGPU player(directory.writeY4m("video.y4m", spec).c_str());
    Recorder recorder(spec);
    int framesBefore = -1;
    int framesAfter = -1;
    int redrawsBefore = -1;
    int redrawsAfter = -1;
    std::thread controller;
    recorder.frameHook = [&](const int index) {
        if (index == 3) {
            player.pause();
            controller = std::thread([&] {
                framesBefore = recorder.frames;
                redrawsBefore = recorder.redraws;
                std::this_thread::sleep_for(PAUSE_OBSERVATION);
                framesAfter = recorder.frames;
                redrawsAfter = recorder.redraws;
                player.resume();
            });
        }
    };

    player.play(recorder.adapter);
    controller.join();
    CHECK(framesAfter == framesBefore);
    CHECK(redrawsAfter > redrawsBefore);
}

TEST(gpu_player_falls_back_to_the_frame_callback_without_a_redraw_callback) {
    const TemporaryDirectory directory;
    Y4mSpec spec;
    spec.frames = 100;
    PlayerGPU player(directory.writeY4m("video.y4m", spec).c_str());
    Recorder recorder(spec);
    recorder.adapter.onRedraw = nullptr;
    int framesBefore = -1;
    int framesAfter = -1;
    std::thread controller;
    recorder.frameHook = [&](const int index) {
        if (index == 3) {
            player.pause();
            controller = std::thread([&] {
                framesBefore = recorder.frames;
                std::this_thread::sleep_for(PAUSE_OBSERVATION);
                framesAfter = recorder.frames;
                player.resume();
            });
        }
    };

    player.play(recorder.adapter);
    controller.join();
    CHECK(framesAfter > framesBefore);
}

namespace {
    template<class PlayerType>
    void checkStopFromStartAndPlay() {
        const TemporaryDirectory directory;
        const Y4mSpec spec;
        const std::string path = directory.writeY4m("video.y4m", spec);
        {
            PlayerType player(path.c_str());
            Recorder recorder(spec);
            recorder.adapter.onStart = [&] {
                ++recorder.starts;
                player.stop();
            };
            player.play(recorder.adapter);
            CHECK(recorder.frames == 0);
            CHECK(recorder.stops == 1);
        }
        {
            PlayerType player(path.c_str());
            Recorder recorder(spec);
            recorder.adapter.onPlay = [&] { player.stop(); };
            player.play(recorder.adapter);
            CHECK(recorder.frames == 0);
            CHECK(recorder.stops == 1);
        }
    }

    // MPEG-2 video at 25 fps. Its decoder holds the last frame back until it is drained.
    std::string writeDelayedNut(const TemporaryDirectory &directory, const int frames) {
        const std::string path = directory.path("delayed.nut");
        const AVCodec *encoderCodec = avcodec_find_encoder(AV_CODEC_ID_MPEG2VIDEO);
        if (!encoderCodec) {
            throw TestSkipped("no MPEG-2 encoder available");
        }
        AVCodecContext *encoder = avcodec_alloc_context3(encoderCodec);
        CHECK(encoder != nullptr);
        encoder->width = 64;
        encoder->height = 64;
        encoder->pix_fmt = AV_PIX_FMT_YUV420P;
        encoder->time_base = AVRational{1, 25};
        encoder->framerate = AVRational{25, 1};
        encoder->max_b_frames = 0;
        CHECK(avcodec_open2(encoder, encoderCodec, nullptr) >= 0);

        AVFormatContext *fmt = nullptr;
        CHECK(avformat_alloc_output_context2(&fmt, nullptr, "nut", path.c_str()) >= 0 && fmt != nullptr);
        AVStream *stream = avformat_new_stream(fmt, nullptr);
        CHECK(stream != nullptr);
        stream->time_base = encoder->time_base;
        CHECK(avcodec_parameters_from_context(stream->codecpar, encoder) >= 0);
        CHECK(avio_open(&fmt->pb, path.c_str(), AVIO_FLAG_WRITE) >= 0);
        CHECK(avformat_write_header(fmt, nullptr) >= 0);

        AVFrame *picture = av_frame_alloc();
        AVPacket *pkt = av_packet_alloc();
        CHECK(picture != nullptr && pkt != nullptr);
        picture->format = encoder->pix_fmt;
        picture->width = encoder->width;
        picture->height = encoder->height;
        CHECK(av_frame_get_buffer(picture, 0) >= 0);

        const auto writePackets = [&] {
            while (avcodec_receive_packet(encoder, pkt) >= 0) {
                pkt->stream_index = stream->index;
                av_packet_rescale_ts(pkt, encoder->time_base, stream->time_base);
                CHECK(av_interleaved_write_frame(fmt, pkt) >= 0);
            }
        };
        for (int i = 0; i < frames; ++i) {
            CHECK(av_frame_make_writable(picture) >= 0);
            for (int plane = 0; plane < 3; ++plane) {
                const int rows = plane == 0 ? picture->height : picture->height / 2;
                std::fill(picture->data[plane], picture->data[plane] + picture->linesize[plane] * rows,
                          static_cast<uint8_t>(128));
            }
            picture->pts = i;
            CHECK(avcodec_send_frame(encoder, picture) >= 0);
            writePackets();
        }
        CHECK(avcodec_send_frame(encoder, nullptr) >= 0);
        writePackets();

        CHECK(av_write_trailer(fmt) >= 0);
        av_packet_free(&pkt);
        av_frame_free(&picture);
        avcodec_free_context(&encoder);
        avio_closep(&fmt->pb);
        avformat_free_context(fmt);
        return path;
    }

    template<class PlayerType>
    void checkSeekDuringDrain() {
        const TemporaryDirectory directory;
        constexpr int frames = 5;
        PlayerType player(writeDelayedNut(directory, frames).c_str());
        Recorder recorder{Y4mSpec{}};
        std::atomic<bool> sought{false};
        recorder.frameHook = [&](const int index) {
            // The last frame only leaves the decoder while it is being drained.
            if (index == frames - 1 && !sought.exchange(true)) {
                player.seek(0.0);
            }
        };
        player.play(recorder.adapter);
        CHECK(recorder.seeks == 1);
        CHECK(recorder.frames > frames);
    }

    // Raw video at 100 fps starting at startPts hundredths of a second, optionally followed by 10 ms audio packets.
    std::string writeNut(const TemporaryDirectory &directory, const int frames, const int64_t startPts,
                         const int audioPackets = 0) {
        const std::string path = directory.path("video.nut");
        AVFormatContext *fmt = nullptr;
        CHECK(avformat_alloc_output_context2(&fmt, nullptr, "nut", path.c_str()) >= 0 && fmt != nullptr);
        AVStream *stream = avformat_new_stream(fmt, nullptr);
        CHECK(stream != nullptr);
        stream->time_base = AVRational{1, 100};
        stream->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
        stream->codecpar->codec_id = AV_CODEC_ID_RAWVIDEO;
        stream->codecpar->codec_tag = avcodec_pix_fmt_to_codec_tag(AV_PIX_FMT_YUV420P);
        stream->codecpar->format = AV_PIX_FMT_YUV420P;
        // A frame is larger than NUT's sync point spacing, so that every frame can be sought to.
        constexpr int side = 160;
        stream->codecpar->width = side;
        stream->codecpar->height = side;
        AVStream *audio = nullptr;
        if (audioPackets > 0) {
            audio = avformat_new_stream(fmt, nullptr);
            CHECK(audio != nullptr);
            audio->time_base = AVRational{1, 100};
            audio->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
            audio->codecpar->codec_id = AV_CODEC_ID_PCM_S16LE;
            audio->codecpar->format = AV_SAMPLE_FMT_S16;
            audio->codecpar->sample_rate = 8000;
            av_channel_layout_default(&audio->codecpar->ch_layout, 1);
        }
        CHECK(avio_open(&fmt->pb, path.c_str(), AVIO_FLAG_WRITE) >= 0);
        CHECK(avformat_write_header(fmt, nullptr) >= 0);

        AVPacket *pkt = av_packet_alloc();
        CHECK(pkt != nullptr);
        constexpr int ySize = side * side;
        constexpr int uvSize = ySize / 4;
        const int totalSize = ySize + 2 * uvSize;
        for (int i = 0; i < frames; ++i) {
            CHECK(av_new_packet(pkt, totalSize) >= 0);
            std::fill(pkt->data, pkt->data + ySize, static_cast<uint8_t>(16 + i * 5));
            std::fill(pkt->data + ySize, pkt->data + totalSize, static_cast<uint8_t>(128));
            pkt->stream_index = stream->index;
            pkt->pts = startPts + i;
            pkt->dts = startPts + i;
            pkt->duration = 1;
            // The muxer picks its own time base when it writes the header.
            av_packet_rescale_ts(pkt, AVRational{1, 100}, stream->time_base);
            pkt->flags |= AV_PKT_FLAG_KEY;
            CHECK(av_interleaved_write_frame(fmt, pkt) >= 0);
            av_packet_unref(pkt);
        }
        for (int i = 0; i < audioPackets; ++i) {
            constexpr int bytes = 80 * 2;
            CHECK(av_new_packet(pkt, bytes) >= 0);
            std::fill(pkt->data, pkt->data + bytes, static_cast<uint8_t>(0));
            pkt->stream_index = audio->index;
            pkt->pts = startPts + i;
            pkt->dts = startPts + i;
            pkt->duration = 1;
            av_packet_rescale_ts(pkt, AVRational{1, 100}, audio->time_base);
            pkt->flags |= AV_PKT_FLAG_KEY;
            CHECK(av_interleaved_write_frame(fmt, pkt) >= 0);
            av_packet_unref(pkt);
        }
        av_packet_free(&pkt);
        CHECK(av_write_trailer(fmt) >= 0);
        avio_closep(&fmt->pb);
        avformat_free_context(fmt);
        return path;
    }

    double videoStartSeconds(const std::string &path) {
        AVFormatContext *fmt = nullptr;
        CHECK(avformat_open_input(&fmt, path.c_str(), nullptr, nullptr) == 0);
        CHECK(avformat_find_stream_info(fmt, nullptr) >= 0);
        const AVStream *stream = fmt->streams[0];
        const double seconds = static_cast<double>(stream->start_time) * av_q2d(stream->time_base);
        avformat_close_input(&fmt);
        return seconds;
    }

    template<class PlayerType>
    void checkNonZeroStartTime() {
        const TemporaryDirectory directory;
        const std::string path = writeNut(directory, 20, 1000);
        CHECK(videoStartSeconds(path) > 5.0);
        PlayerType player(path.c_str());
        CHECK(std::fabs(player.getCurrentTime()) < 0.05);

        Y4mSpec spec;
        spec.lumaBase = 16;
        spec.lumaStep = 5;
        Recorder recorder(spec);
        recorder.clock = [&] { return player.getCurrentTime(); };
        bool sought = false;
        recorder.frameHook = [&](const int index) {
            if (index == 2 && !sought) {
                sought = true;
                player.seek(0.10);
            }
        };
        player.play(recorder.adapter);
        CHECK(recorder.seeks == 1);
        CHECK(recorder.times.size() > 3);
        CHECK(recorder.times[0] < 1.0);
        CHECK(std::fabs(recorder.times[3] - 0.10) < 0.05);
        CHECK(std::abs(recorder.frameNumbers[3] - 10) <= 2);
    }

    // Once the video has ended, as with cover art, only audio packets are left to read.
    template<class PlayerType>
    void checkAudioIsNotReadWhilePaused() {
        const TemporaryDirectory directory;
        PlayerType player(writeNut(directory, 1, 0, 50).c_str());
        Recorder recorder{Y4mSpec{}};
        int chunksBefore = -1;
        int chunksAfter = -1;
        std::thread controller;
        recorder.frameHook = [&](const int index) {
            if (index == 0) {
                player.pause();
                controller = std::thread([&] {
                    chunksBefore = recorder.audioChunks;
                    std::this_thread::sleep_for(PAUSE_OBSERVATION);
                    chunksAfter = recorder.audioChunks;
                    player.resume();
                });
            }
        };

        player.play(recorder.adapter);
        controller.join();
        CHECK(chunksAfter == chunksBefore);
        CHECK(recorder.audioChunks > chunksAfter);
    }
}

TEST(cpu_player_stop_from_on_start_and_on_play) {
    checkStopFromStartAndPlay<Player>();
}

TEST(gpu_player_stop_from_on_start_and_on_play) {
    checkStopFromStartAndPlay<PlayerGPU>();
}

TEST(cpu_player_stop_and_seek_return_quickly_on_slow_video) {
    const TemporaryDirectory directory;
    Y4mSpec spec;
    spec.frames = 5;
    spec.framesPerSecond = 1;
    const std::string path = directory.writeY4m("slow.y4m", spec);

    {
        Player player(path.c_str());
        Recorder recorder(spec);
        std::thread stopper;
        recorder.frameHook = [&](const int index) {
            if (index == 0) {
                stopper = std::thread([&] {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    player.stop();
                });
            }
        };
        const auto start = Clock::now();
        player.play(recorder.adapter);
        stopper.join();
        CHECK(secondsSince(start) < 0.5);
        CHECK(recorder.frames == 1);
    }
    {
        Player player(path.c_str());
        Recorder recorder(spec);
        std::thread seeker;
        recorder.frameHook = [&](const int index) {
            if (index == 0) {
                seeker = std::thread([&] {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    player.seek(0.0);
                });
            } else if (index == 1) {
                player.stop();
            }
        };
        const auto start = Clock::now();
        player.play(recorder.adapter);
        seeker.join();
        CHECK(secondsSince(start) < 0.5);
        CHECK(recorder.seeks == 1);
    }
}

TEST(cpu_player_seek_during_final_drain) {
    checkSeekDuringDrain<Player>();
}

TEST(gpu_player_seek_during_final_drain) {
    checkSeekDuringDrain<PlayerGPU>();
}

TEST(cpu_player_on_seek_fires_on_playback_thread_after_seek) {
    const TemporaryDirectory directory;
    Y4mSpec spec;
    spec.frames = 30;
    Player player(directory.writeY4m("video.y4m", spec).c_str());
    Recorder recorder(spec);
    const std::thread::id playThread = std::this_thread::get_id();
    std::thread::id seekCallbackThread;
    recorder.adapter.onSeek = [&](double) {
        ++recorder.seeks;
        seekCallbackThread = std::this_thread::get_id();
    };
    std::thread seeker;
    recorder.frameHook = [&](const int index) {
        if (index == 2) {
            seeker = std::thread([&] { player.seek(0.05); });
        }
    };
    player.play(recorder.adapter);
    seeker.join();
    CHECK(recorder.seeks == 1);
    CHECK(seekCallbackThread == playThread);
}

TEST(cpu_player_does_not_read_audio_while_paused) {
    checkAudioIsNotReadWhilePaused<Player>();
}

TEST(gpu_player_does_not_read_audio_while_paused) {
    checkAudioIsNotReadWhilePaused<PlayerGPU>();
}

TEST(cpu_player_nonzero_start_time) {
    checkNonZeroStartTime<Player>();
}

TEST(gpu_player_nonzero_start_time) {
    checkNonZeroStartTime<PlayerGPU>();
}
