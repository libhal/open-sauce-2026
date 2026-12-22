# Copyright 2024 - 2026 Khalil Estell and the libhal contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 4.5)

project(mimic LANGUAGES CXX)

find_package(LibhalCMakeUtil REQUIRED)
find_package(libhal REQUIRED)
find_package(libhal-util REQUIRED)
find_package(libhal-micromod REQUIRED)
find_package(libhal-actuator REQUIRED)
find_package(libhal-expander REQUIRED)
find_package(libhal-sensor REQUIRED)
find_package(libexcept REQUIRED)

libhal_project_init()

libhal_add_executable(mimic
    SOURCES
        src/main.cpp
        runtime.cpp
        exception_allocation.cpp
        platforms/micromod.cpp
    LINK_LIBRARIES
        libhal::libhal
        libhal::util
        libhal::micromod
        libhal::actuator
        libhal::expander
        libhal::sensor
        libexcept::libexcept
)

# resource_list.cppm declares the drivers the platform file supplies to the
# application.
target_sources(mimic PRIVATE
    FILE_SET CXX_MODULES
    TYPE CXX_MODULES
    FILES resource_list.cppm
)

# The firmware runs on one thread with no RTOS, so function-local statics don't
# need the C++ runtime's thread-safe guards.
target_compile_options(mimic PRIVATE -fno-threadsafe-statics)

libhal_apply_icf(mimic)

libhal_create_hex_file_from(mimic)
libhal_create_binary_file_from(mimic)
libhal_print_size_of(mimic)
libhal_create_disassembly_from(mimic)
