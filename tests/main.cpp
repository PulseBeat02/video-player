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
#include <string>

#include "test_support.h"

TestFunction find_test(const std::string &name);

constexpr int SKIPPED_EXIT_CODE = 77;

int main(const int argc, char *argv[]) {
    if (argc != 2) {
        std::fprintf(stderr, "Usage: %s <test name>\n", argv[0]);
        return 2;
    }
    const TestFunction test = find_test(argv[1]);
    if (!test) {
        std::fprintf(stderr, "Unknown test %s\n", argv[1]);
        return 2;
    }
    try {
        test();
    } catch (const TestSkipped &skipped) {
        std::fprintf(stderr, "SKIPPED: %s\n", skipped.what());
        return SKIPPED_EXIT_CODE;
    } catch (const std::exception &exception) {
        std::fprintf(stderr, "FAILED: %s\n", exception.what());
        return 1;
    }
    return 0;
}
