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

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${PULSE_TEST_SOURCES})

foreach(test_source IN LISTS PULSE_TEST_SOURCES)
    if(test_source MATCHES "\\.cpp$")
        file(STRINGS "${test_source}" test_lines REGEX "^TEST\\(")
        foreach(test_line IN LISTS test_lines)
            if(test_line MATCHES "^TEST\\(([A-Za-z0-9_]+)\\)")
                set(test_name "${CMAKE_MATCH_1}")
                add_test(NAME ${test_name} COMMAND unit_tests ${test_name})
                if(test_name MATCHES "^openal_")
                    set_tests_properties(${test_name} PROPERTIES
                            TIMEOUT 60
                            SKIP_RETURN_CODE 77
                            ENVIRONMENT "ALSOFT_DRIVERS=null")
                else()
                    set_tests_properties(${test_name} PROPERTIES
                            TIMEOUT 60
                            SKIP_RETURN_CODE 77)
                endif()
            endif()
        endforeach()
    endif()
endforeach()

set_tests_properties(openal_reports_a_sustained_overflow_once PROPERTIES
        FAIL_REGULAR_EXPRESSION "Audio queue is full.*Audio queue is full")

add_test(NAME graphics_reports_a_missing_file
        COMMAND ${CMAKE_COMMAND}
        -DGRAPHICS=$<TARGET_FILE:graphics>
        -DMISSING_FILE=${CMAKE_CURRENT_BINARY_DIR}/does-not-exist.mp4
        -P ${CMAKE_CURRENT_SOURCE_DIR}/missing_file.cmake)
set_tests_properties(graphics_reports_a_missing_file PROPERTIES TIMEOUT 60)
