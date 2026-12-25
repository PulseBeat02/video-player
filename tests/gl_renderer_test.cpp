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

#include <cstring>
#include <stdexcept>
#include <string>

#include <glad/glad.h>

#include "gl_renderer.h"
#include "test_support.h"

// There is no GL context in the tests, so the glad function pointers are pointed at stubs that report whatever the
// test wants the driver to say.
namespace {
    GLint compileStatus = GL_TRUE;
    GLint linkStatus = GL_TRUE;

    void copyLog(GLchar *log, const char *text) {
        std::strcpy(log, text);
    }

    GLuint APIENTRY stubCreateShader(GLenum) { return 1; }

    void APIENTRY stubShaderSource(GLuint, GLsizei, const GLchar *const *, const GLint *) {}

    void APIENTRY stubCompileShader(GLuint) {}

    void APIENTRY stubGetShaderiv(GLuint, GLenum name, GLint *parameters) {
        *parameters = name == GL_COMPILE_STATUS ? compileStatus : 0;
    }

    void APIENTRY stubGetShaderInfoLog(GLuint, GLsizei, GLsizei *length, GLchar *log) {
        copyLog(log, "stub shader log");
        if (length) {
            *length = 0;
        }
    }

    void APIENTRY stubDeleteShader(GLuint) {}

    GLuint APIENTRY stubCreateProgram() { return 2; }

    void APIENTRY stubAttachShader(GLuint, GLuint) {}

    void APIENTRY stubLinkProgram(GLuint) {}

    void APIENTRY stubGetProgramiv(GLuint, GLenum name, GLint *parameters) {
        *parameters = name == GL_LINK_STATUS ? linkStatus : 0;
    }

    void APIENTRY stubGetProgramInfoLog(GLuint, GLsizei, GLsizei *length, GLchar *log) {
        copyLog(log, "stub program log");
        if (length) {
            *length = 0;
        }
    }

    void APIENTRY stubDeleteProgram(GLuint) {}

    void APIENTRY stubGenTextures(GLsizei count, GLuint *textures) {
        for (GLsizei i = 0; i < count; ++i) {
            textures[i] = static_cast<GLuint>(i + 1);
        }
    }

    void APIENTRY stubBindTexture(GLenum, GLuint) {}

    void APIENTRY stubTexParameteri(GLenum, GLenum, GLint) {}

    void APIENTRY stubTexImage2D(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void *) {}

    void installStubs() {
        glad_glCreateShader = stubCreateShader;
        glad_glShaderSource = stubShaderSource;
        glad_glCompileShader = stubCompileShader;
        glad_glGetShaderiv = stubGetShaderiv;
        glad_glGetShaderInfoLog = stubGetShaderInfoLog;
        glad_glDeleteShader = stubDeleteShader;
        glad_glCreateProgram = stubCreateProgram;
        glad_glAttachShader = stubAttachShader;
        glad_glLinkProgram = stubLinkProgram;
        glad_glGetProgramiv = stubGetProgramiv;
        glad_glGetProgramInfoLog = stubGetProgramInfoLog;
        glad_glDeleteProgram = stubDeleteProgram;
        glad_glGenTextures = stubGenTextures;
        glad_glBindTexture = stubBindTexture;
        glad_glTexParameteri = stubTexParameteri;
        glad_glTexImage2D = stubTexImage2D;
    }

    std::string initializeAndCollectError() {
        try {
            init_opengl_renderer(16, 16);
        } catch (const std::runtime_error &error) {
            return error.what();
        }
        return "";
    }
}

TEST(shader_compile_failure_is_reported_with_the_driver_log) {
    installStubs();
    compileStatus = GL_FALSE;
    linkStatus = GL_TRUE;

    const std::string error = initializeAndCollectError();
    CHECK(error.find("compile") != std::string::npos);
    CHECK(error.find("stub shader log") != std::string::npos);
}

TEST(shader_link_failure_is_reported_with_the_driver_log) {
    installStubs();
    compileStatus = GL_TRUE;
    linkStatus = GL_FALSE;

    const std::string error = initializeAndCollectError();
    CHECK(error.find("link") != std::string::npos);
    CHECK(error.find("stub program log") != std::string::npos);
}
