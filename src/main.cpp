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

#include <cstdio>
#include <exception>

#include "al_renderer.h"
#include "gl_renderer.h"
#include "logging.h"
#include "player_gpu.h"
#include "window.h"

constexpr double MAX_AUDIO_DRAIN_SECONDS = 5.0;

bool poll_and_should_stop() {
    glfwPollEvents();
    return should_stop();
}

void setup() {
    init_gl_window();
    init_openal_renderer();
}

void teardown() {
    if (!should_stop()) {
        drain_openal(MAX_AUDIO_DRAIN_SECONDS, poll_and_should_stop);
    }
    destroy_openal_renderer();
    destroy_gl_window();
}

void flush_audio_on_seek(double) {
    flush_openal();
}

int main(const int argc, char *argv[]) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <video_file>\n", argv[0]);
        return 1;
    }
    try {
        PlayerGPU player(argv[1]);
        PlayerEventAdapter adapter;
        adapter.onStart = setup;
        adapter.onStop = teardown;
        adapter.onFrame = display_opengl;
        adapter.onRedraw = redraw_opengl;
        adapter.onAudio = [](const AudioSampleBuffer &buffer) {
            play_openal(buffer, poll_and_should_stop);
        };
        adapter.onPause = pause_openal;
        adapter.onResume = resume_openal;
        adapter.onSeek = flush_audio_on_seek;
        adapter.shouldStopPlayback = should_stop;
        player.play(adapter);
    } catch (const std::exception &e) {
        log_error("%s", e.what());
        return 1;
    }
    return 0;
}
