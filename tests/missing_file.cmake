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

# Runs graphics on a file that does not exist: it must print the error and exit with code 1, not abort.
execute_process(
        COMMAND ${GRAPHICS} ${MISSING_FILE}
        RESULT_VARIABLE exit_code
        ERROR_VARIABLE error_output
        OUTPUT_QUIET)

if(NOT exit_code STREQUAL "1")
    message(FATAL_ERROR "Expected exit code 1 but got '${exit_code}'. Output: ${error_output}")
endif()

if(NOT error_output MATCHES "Could not open input file")
    message(FATAL_ERROR "The error message is missing. Output: ${error_output}")
endif()
