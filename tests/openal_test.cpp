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

#include <cstdint>
#include <span>
#include <vector>

#include "al_renderer.h"
#include "test_support.h"

// These tests run against the OpenAL Soft null device (ALSOFT_DRIVERS=null is set by CTest).
namespace {
    constexpr int SAMPLE_RATE = 8000;
    constexpr int INITIAL_BUFFERS = 4;
    constexpr int BUFFER_BOUND_LOWER_LIMIT = 100;

    // One second of silence, so no buffer finishes playing while a test runs.
    struct Chunk {
        std::vector<uint8_t> bytes;
        AudioSampleBuffer buffer;

        explicit Chunk(const int channels, const int samples = SAMPLE_RATE)
            : bytes(static_cast<size_t>(samples) * channels * 2),
              buffer(0.0, std::span<const uint8_t>(bytes), SAMPLE_RATE, channels, samples) {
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
    const Chunk chunk(2);

    for (int i = 0; i < 10; ++i) {
        play_openal(chunk.buffer);
    }

    CHECK(openal_queued_buffer_count() == 10);
    CHECK(openal_buffer_count() == 10);
    CHECK(openal_free_buffer_count() == 0);
}

TEST(openal_flush_returns_every_buffer) {
    const Renderer renderer;
    const Chunk chunk(2);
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

    for (int i = 0; i < 300; ++i) {
        play_openal(chunk.buffer);
    }

    CHECK(openal_buffer_count() >= BUFFER_BOUND_LOWER_LIMIT);
    CHECK(openal_buffer_count() <= 128);
    CHECK(openal_queued_buffer_count() == openal_buffer_count());
}

TEST(openal_pause_and_resume_keep_the_queue) {
    const Renderer renderer;
    const Chunk chunk(2);
    for (int i = 0; i < 6; ++i) {
        play_openal(chunk.buffer);
    }

    pause_openal();
    play_openal(chunk.buffer);
    resume_openal();

    CHECK(openal_queued_buffer_count() == 7);
}
