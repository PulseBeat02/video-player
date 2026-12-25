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

#pragma once

#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

// Thrown by CHECK. main() turns it into a non-zero exit code, so the checks also work in Release builds.
struct TestFailure : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// Thrown by tests that cannot run here (no audio device, no decoder); main() returns the CTest skip code.
struct TestSkipped : std::runtime_error {
    using std::runtime_error::runtime_error;
};

[[noreturn]] void fail_check(const char *file, int line, const char *expression);

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            fail_check(__FILE__, __LINE__, #condition); \
        } \
    } while (0)

using TestFunction = void (*)();

struct TestRegistrar {
    TestRegistrar(const char *name, TestFunction function);
};

#define TEST(name) \
    static void name(); \
    static const TestRegistrar registrar_##name(#name, name); \
    static void name()

// Writes small Y4M files. Y4M is a text header followed by raw planes, so intra-only video of any size and chroma
// format needs no encoder or muxer.
struct Y4mSpec {
    int width = 16;
    int height = 16;
    int frames = 10;
    int framesPerSecond = 100;
    // "420mpeg2" or "444".
    std::string chroma = "420mpeg2";
    // The luma of frame n is lumaBase + lumaStep * n.
    // frame_number_from_luma is only valid while lumaBase + lumaStep * frame <= 255.
    int lumaBase = 10;
    int lumaStep = 5;
    int uValue = 77;
    int vValue = 88;
};

// Creates a unique temporary directory that is removed with the object.
class TemporaryDirectory {
public:
    TemporaryDirectory();

    ~TemporaryDirectory();

    TemporaryDirectory(const TemporaryDirectory &) = delete;

    TemporaryDirectory &operator=(const TemporaryDirectory &) = delete;

    [[nodiscard]] std::string path(const std::string &name) const;

    // Writes a Y4M file and returns its path.
    [[nodiscard]] std::string writeY4m(const std::string &name, const Y4mSpec &spec) const;

    [[nodiscard]] std::string writeFile(const std::string &name, const std::string &content) const;

private:
    std::string directory;
};

// The frame number encoded in the luma of a frame written by writeY4m.
int frame_number_from_luma(const Y4mSpec &spec, int luma);
