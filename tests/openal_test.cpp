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
#include <cstdint>
#include <span>
#include <thread>
#include <vector>

#include "al_renderer.h"
#include "test_support.h"

// These tests run against the OpenAL Soft null device (ALSOFT_DRIVERS=null is set by CTest).
namespace {
    constexpr int SAMPLE_RATE = 8000;
    constexpr int INITIAL_BUFFERS = 4;

    // Silence, one second long by default.
    struct Chunk {
        std::vector<uint8_t> bytes;
        AudioSampleBuffer buffer;

        explicit Chunk(const int channels, const int samples = SAMPLE_RATE, const int rate = SAMPLE_RATE)
            : bytes(static_cast<size_t>(samples) * channels * 2),
              buffer(0.0, std::span<const uint8_t>(bytes), rate, channels, samples) {
        }
    };

    struct Renderer {
        Renderer() {
            init_openal_renderer();
            if (openal_buffer_count() == 0) {
                destroy_openal_renderer();
                throw TestSkipped("no OpenAL device available");
            }
        }

        ~Renderer() { destroy_openal_renderer(); }
    };
}

TEST(openal_queues_more_than_four_buffers) {
    const Renderer renderer;
    const Chunk chunk(2, SAMPLE_RATE / 5);

    pause_openal();
    for (int i = 0; i < 10; ++i) {
        play_openal(chunk.buffer);
    }

    CHECK(openal_queued_buffer_count() == 10);
    CHECK(openal_buffer_count() == 10);
    CHECK(openal_free_buffer_count() == 0);
}

TEST(openal_flush_returns_every_buffer) {
    const Renderer renderer;
    const Chunk chunk(2, SAMPLE_RATE / 5);
    for (int i = 0; i < 10; ++i) {
        play_openal(chunk.buffer);
    }

    flush_openal();

    CHECK(openal_queued_buffer_count() == 0);
    CHECK(openal_free_buffer_count() == openal_buffer_count());

    play_openal(chunk.buffer);
    CHECK(openal_queued_buffer_count() == 1);
}

TEST(openal_ignores_unsupported_channel_counts_without_using_a_buffer) {
    const Renderer renderer;
    const int unsupported[] = {0, 3, 6, 8};

    for (const int channels: unsupported) {
        const Chunk chunk(channels, SAMPLE_RATE / 10);
        play_openal(chunk.buffer);
    }
    const Chunk empty(2, 0);
    play_openal(empty.buffer);

    CHECK(openal_queued_buffer_count() == 0);
    CHECK(openal_free_buffer_count() == INITIAL_BUFFERS);
    CHECK(openal_buffer_count() == INITIAL_BUFFERS);
}

TEST(openal_queue_is_bounded) {
    const Renderer renderer;
    const Chunk chunk(1);

    for (int i = 0; i < 10; ++i) {
        play_openal(chunk.buffer, [] { return true; });
    }

    CHECK(openal_queued_buffer_count() == 3);
}

// CTest also fails this test if the overflow is logged twice.
TEST(openal_reports_a_sustained_overflow_once) {
    const Renderer renderer;
    const Chunk tiny(1, 40, 48000);
    // A paused queue ignores the duration bound, so it fills up to the buffer count limit.
    const auto overflow = [&] {
        pause_openal();
        for (int i = 0; i < 4097; ++i) {
            play_openal(tiny.buffer);
        }
        CHECK(openal_queued_buffer_count() == 4096);
    };

    overflow();
    resume_openal();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    overflow();
}

TEST(openal_short_frames_exceed_128_buffers) {
    const Renderer renderer;
    const Chunk tiny(2, 40, 48000);
    for (int i = 0; i < 1200; ++i) {
        play_openal(tiny.buffer);
    }

    CHECK(openal_buffer_count() > 128);
    CHECK(openal_queued_buffer_count() > 0);
    drain_openal(3.0);
}

TEST(openal_backpressure_waits_and_queues_all_audio) {
    const Renderer renderer;
    const Chunk chunk(1);
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 4; ++i) {
        play_openal(chunk.buffer);
    }
    drain_openal(5.0);
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    CHECK(elapsed >= 3.5);
}

TEST(openal_abort_predicate_stops_wait_and_drain) {
    const Renderer renderer;
    const Chunk chunk(1);
    for (int i = 0; i < 3; ++i) {
        play_openal(chunk.buffer);
    }

    const auto waitStart = std::chrono::steady_clock::now();
    play_openal(chunk.buffer, [] { return true; });
    CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - waitStart).count() < 0.2);

    const auto drainStart = std::chrono::steady_clock::now();
    drain_openal(2.0, [] { return true; });
    CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - drainStart).count() < 0.2);
}

TEST(openal_pause_before_first_play_and_after_flush_stays_paused) {
    const Renderer renderer;
    const Chunk chunk(1);

    pause_openal();
    play_openal(chunk.buffer);
    CHECK(openal_queued_buffer_count() == 1);

    // If the source had started, drain_openal(0.3) would block for 0.3s; paused returns immediately.
    const auto start1 = std::chrono::steady_clock::now();
    drain_openal(0.3);
    CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - start1).count() < 0.1);
    CHECK(openal_queued_buffer_count() == 1);

    resume_openal();
    const auto resumed = std::chrono::steady_clock::now();
    drain_openal(2.0);
    CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - resumed).count() > 0.5);

    flush_openal();
    pause_openal();
    play_openal(chunk.buffer);
    CHECK(openal_queued_buffer_count() == 1);
    const auto start2 = std::chrono::steady_clock::now();
    drain_openal(0.3);
    CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - start2).count() < 0.1);
    resume_openal();
    drain_openal(2.0);
}

TEST(openal_flush_while_paused_before_the_first_start_returns_every_buffer) {
    const Renderer renderer;
    const Chunk chunk(1, SAMPLE_RATE / 5);

    pause_openal();
    play_openal(chunk.buffer);
    play_openal(chunk.buffer);
    flush_openal();

    CHECK(openal_queued_buffer_count() == 0);
    CHECK(openal_free_buffer_count() == openal_buffer_count());
    play_openal(chunk.buffer);
    CHECK(openal_queued_buffer_count() == 1);
}

TEST(openal_keeps_audio_queued_while_paused_after_a_flush) {
    const Renderer renderer;
    const Chunk chunk(1, SAMPLE_RATE / 5);
    play_openal(chunk.buffer);
    flush_openal();

    pause_openal();
    for (int i = 0; i < 3; ++i) {
        play_openal(chunk.buffer);
    }

    CHECK(openal_queued_buffer_count() == 3);
}

TEST(openal_resume_does_not_replay_finished_audio) {
    const Renderer renderer;
    const Chunk chunk(1, SAMPLE_RATE / 2);
    play_openal(chunk.buffer);
    drain_openal(3.0);

    pause_openal();
    resume_openal();

    const auto start = std::chrono::steady_clock::now();
    drain_openal(3.0);
    CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < 0.2);
}

TEST(openal_pause_and_resume_keep_the_queue) {
    const Renderer renderer;
    // Seven chunks stay under the queue bound, and none finishes before the pause.
    const Chunk chunk(2, SAMPLE_RATE * 2 / 5);
    for (int i = 0; i < 6; ++i) {
        play_openal(chunk.buffer);
    }

    pause_openal();
    play_openal(chunk.buffer);
    resume_openal();

    CHECK(openal_queued_buffer_count() == 7);
}
