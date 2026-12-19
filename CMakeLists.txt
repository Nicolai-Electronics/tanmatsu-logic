# SPDX-FileCopyrightText: 2027 Nicolai Electronics
# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.10)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(application)

# The zlib that robotman2412/pax-codecs brings along (PNG decoding for the key icons) uses pre-C99 K&R style
# function definitions, which GCC rejects under -Werror=old-style-definition. Silence just those warnings for
# zlib, as the launcher does.
foreach(zlib_target zlib zlibstatic)
    if(TARGET ${zlib_target})
        target_compile_options(${zlib_target} PRIVATE
            -Wno-error=old-style-definition
            -Wno-error=implicit-fallthrough
        )
    endif()
endforeach()
