/*
 * This file is part of Pulse Media Player, a media player written in C++
 * Copyright (C) Brandon Li <https://brandonli.me/>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once
#include <functional>
#include "utils.h"

void init_openal_renderer();

// Queues the samples. Only mono and stereo 16-bit buffers are supported; others are ignored without using a buffer.
// The queue grows on demand up to about 3 seconds of queued audio (with a safety cap on buffer count).
// When the queue is full and playback is active, play_openal waits for a processed buffer while polling should_abort;
// samples are dropped only if should_abort returns true, the wait times out, or the buffer count limit is hit.
void play_openal(const AudioSampleBuffer &audio_buffer, const std::function<bool()> &should_abort = {});

void pause_openal();

void resume_openal();

// Stops the source and returns every queued buffer, e.g. after a seek.
void flush_openal();

// Waits until the queued audio has been played, but at most max_seconds, or until should_abort returns true.
void drain_openal(double max_seconds, const std::function<bool()> &should_abort = {});

int openal_queued_buffer_count();

int openal_buffer_count();

int openal_free_buffer_count();

void destroy_openal_renderer();
