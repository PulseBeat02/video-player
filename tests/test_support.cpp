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

#include "test_support.h"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>

namespace {
    std::vector<std::pair<std::string, TestFunction>> &registry() {
        static std::vector<std::pair<std::string, TestFunction>> tests;
        return tests;
    }

    int chromaDimension(const int size, const std::string &chroma) {
        return chroma == "444" ? size : (size + 1) / 2;
    }
}

void fail_check(const char *file, const int line, const char *expression) {
    throw TestFailure(std::string(file) + ":" + std::to_string(line) + ": check failed: " + expression);
}

TestRegistrar::TestRegistrar(const char *name, const TestFunction function) {
    registry().emplace_back(name, function);
}

TestFunction find_test(const std::string &name) {
    for (const auto &[testName, function]: registry()) {
        if (testName == name) {
            return function;
        }
    }
    return nullptr;
}

TemporaryDirectory::TemporaryDirectory() {
    static int counter = 0;
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto name = "pulse-test-" + std::to_string(ticks) + "-" + std::to_string(counter++);
    const auto full = std::filesystem::temp_directory_path() / name;
    std::filesystem::create_directories(full);
    directory = full.string();
}

TemporaryDirectory::~TemporaryDirectory() {
    std::error_code ignored;
    std::filesystem::remove_all(directory, ignored);
}

std::string TemporaryDirectory::path(const std::string &name) const {
    return (std::filesystem::path(directory) / name).string();
}

std::string TemporaryDirectory::writeFile(const std::string &name, const std::string &content) const {
    const std::string file = path(name);
    std::ofstream out(file, std::ios::binary);
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    return file;
}

std::string TemporaryDirectory::writeY4m(const std::string &name, const Y4mSpec &spec) const {
    std::string content = "YUV4MPEG2 W" + std::to_string(spec.width) + " H" + std::to_string(spec.height)
                          + " F" + std::to_string(spec.framesPerSecond) + ":1 Ip A1:1 C" + spec.chroma + "\n";
    const int chromaWidth = chromaDimension(spec.width, spec.chroma);
    const int chromaHeight = chromaDimension(spec.height, spec.chroma);
    for (int frame = 0; frame < spec.frames; ++frame) {
        content += "FRAME\n";
        const int luma = spec.lumaBase + spec.lumaStep * frame;
        content.append(static_cast<size_t>(spec.width) * static_cast<size_t>(spec.height), static_cast<char>(luma));
        const auto chromaSize = static_cast<size_t>(chromaWidth) * static_cast<size_t>(chromaHeight);
        content.append(chromaSize, static_cast<char>(spec.uValue));
        content.append(chromaSize, static_cast<char>(spec.vValue));
    }
    return writeFile(name, content);
}

int frame_number_from_luma(const Y4mSpec &spec, const int luma) {
    return (luma - spec.lumaBase) / spec.lumaStep;
}
