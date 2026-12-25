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
