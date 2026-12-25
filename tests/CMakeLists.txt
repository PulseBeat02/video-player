# This file is part of Pulse Media Player, a media player written in C++
# Copyright (C) Brandon Li <https://brandonli.me/>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

file(GLOB PULSE_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp ${CMAKE_CURRENT_SOURCE_DIR}/*.h)
file(GLOB PULSE_APP_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/src/*.cpp ${CMAKE_SOURCE_DIR}/src/*.h)
list(FILTER PULSE_APP_SOURCES EXCLUDE REGEX "/main\\.cpp$")

add_executable(unit_tests ${PULSE_TEST_SOURCES} ${PULSE_APP_SOURCES})
target_include_directories(unit_tests PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(unit_tests PRIVATE ${PULSE_LIBRARIES})

set(PULSE_TESTS
        chroma_size_rounds_up
        converter_survives_resolution_and_format_changes
        converter_rebuilds_only_when_the_source_changes
        converter_converts_full_range_to_limited_range_and_tags_the_result
        converter_tags_rgb_sources_as_bt601_limited
        converter_rejects_frames_it_cannot_scale
        audio_output_channel_count
        resampler_downmixes_surround_to_stereo
        resampler_mixes_the_front_left_channel_into_the_left_output
        resampler_is_not_rebuilt_between_identical_frames
        resampler_sizes_the_buffer_for_every_frame
        resampler_rejects_frames_without_channels
        color_matrix_matches_the_encoding_matrix
        color_matrix_chooses_by_height_when_the_colorspace_is_unspecified
        color_matrix_honours_an_explicit_colorspace_over_the_height
        color_matrix_uses_the_range_of_the_frame
        color_matrix_coefficients_differ_between_709_and_601
        late_frames_are_dropped_but_never_forever
        late_frames_move_the_clock_only_for_a_large_lag
        permanently_slow_decoding_still_presents_frames
        one_long_stall_is_caught_up_and_then_the_clock_is_rebased
        normal_playback_never_drops
        shader_compile_failure_is_reported_with_the_driver_log
        shader_link_failure_is_reported_with_the_driver_log
        cpu_player_construction_fails_cleanly
        gpu_player_construction_fails_cleanly
        cpu_player_control_methods_without_a_listener
        gpu_player_control_methods_without_a_listener
        cpu_player_stop_fires_once
        gpu_player_stop_fires_once
        cpu_player_honours_a_stop_request_while_paused
        gpu_player_honours_a_stop_request_while_paused
        cpu_player_position_is_frozen_while_paused
        gpu_player_position_is_frozen_while_paused
        cpu_player_seek_forward
        gpu_player_seek_forward
        cpu_player_seek_backward
        gpu_player_seek_backward
        cpu_player_seek_forward_does_not_stall
        gpu_player_seek_forward_does_not_stall
        cpu_player_odd_chroma
        gpu_player_odd_chroma
        cpu_player_pause_and_resume_from_another_thread
        gpu_player_pause_and_resume_from_another_thread
        gpu_player_redraws_instead_of_presenting_again_while_paused
        gpu_player_falls_back_to_the_frame_callback_without_a_redraw_callback
)

foreach(test_name IN LISTS PULSE_TESTS)
    add_test(NAME ${test_name} COMMAND unit_tests ${test_name})
    set_tests_properties(${test_name} PROPERTIES TIMEOUT 60 SKIP_RETURN_CODE 77)
endforeach()

set(PULSE_OPENAL_TESTS
        openal_queues_more_than_four_buffers
        openal_flush_returns_every_buffer
        openal_ignores_unsupported_channel_counts_without_using_a_buffer
        openal_queue_is_bounded
        openal_pause_and_resume_keep_the_queue
)

foreach(test_name IN LISTS PULSE_OPENAL_TESTS)
    add_test(NAME ${test_name} COMMAND unit_tests ${test_name})
    set_tests_properties(${test_name} PROPERTIES
            TIMEOUT 60
            SKIP_RETURN_CODE 77
            ENVIRONMENT "ALSOFT_DRIVERS=null")
endforeach()

add_test(NAME graphics_reports_a_missing_file
        COMMAND ${CMAKE_COMMAND}
        -DGRAPHICS=$<TARGET_FILE:graphics>
        -DMISSING_FILE=${CMAKE_CURRENT_BINARY_DIR}/does-not-exist.mp4
        -P ${CMAKE_CURRENT_SOURCE_DIR}/missing_file.cmake)
set_tests_properties(graphics_reports_a_missing_file PROPERTIES TIMEOUT 60)
