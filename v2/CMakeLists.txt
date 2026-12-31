# Copyright 2026 Khalil Estell and the libhal contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 4.5)

project(libhal-sensor LANGUAGES CXX)

# libhal cmake utilities from libhal-cmake-util
# Source: https://github.com/libhal/libhal-cmake-util
find_package(LibhalCMakeUtil REQUIRED)

find_package(libhal REQUIRED)
find_package(libhal-util REQUIRED)

libhal_project_init()
libhal_add_library(sensor
    MODULES
        modules/hal.sensor.cppm
        modules/as5600.cppm
        modules/bmp180.cppm
        modules/icm20948.cppm
        modules/mpl3115a2.cppm
        modules/mpu6050.cppm
        modules/tmp102.cppm
    SOURCES
        src/as5600.cpp
        src/bmp180.cpp
        src/icm20948.cpp
        src/mpl3115a2.cpp
        src/mpu6050.cpp
        src/tmp102.cpp
)

target_link_libraries(sensor
    PUBLIC
        libhal::libhal
        libhal::util
)

libhal_apply_compile_options(sensor)
libhal_install_library(sensor NAMESPACE libhal PACKAGE_NAME libhal-sensor)
libhal_add_tests(sensor
    TEST_NAMES
        as5600
        bmp180
        icm20948
        mpl3115a2
        mpu6050
        tmp102
    MODULES
        tests/fake_i2c.cppm
    LINK_LIBRARIES
        libhal::libhal
        libhal::util
    PACKAGES
        libhal
        libhal-util
)
