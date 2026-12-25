# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.13.1)

get_filename_component(PARENT_DIR "${CMAKE_CURRENT_SOURCE_DIR}" DIRECTORY)
include("${PARENT_DIR}/astro_custom_modules/modules.cmake")
list(APPEND ZEPHYR_EXTRA_MODULES "${ASTRO_MODULES_DIR}/drivers/sensors/iim42652")

# Include local credentials (Wi-Fi SSID/password, agent IP) without committing them.
# Copy local.conf.example -> local.conf and fill in your values.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/local.conf")
    list(APPEND OVERLAY_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/local.conf")
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(astro_mcu_software)
set(ASTRO_ROBOT_NAMESPACE "robot1")
if(DEFINED ENV{ASTRO_ROBOT_NAMESPACE} AND NOT "$ENV{ASTRO_ROBOT_NAMESPACE}" STREQUAL "")
    set(ASTRO_ROBOT_NAMESPACE "$ENV{ASTRO_ROBOT_NAMESPACE}")
endif()
if(NOT ASTRO_ROBOT_NAMESPACE MATCHES "^[A-Za-z][A-Za-z0-9_]*$")
    message(FATAL_ERROR "ASTRO_ROBOT_NAMESPACE must start with a letter and contain only letters, numbers, or underscores")
endif()
target_compile_definitions(app PRIVATE ASTRO_ROBOT_NAMESPACE="${ASTRO_ROBOT_NAMESPACE}")

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/FIRMWARE_VERSION")
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/FIRMWARE_VERSION" ASTRO_FIRMWARE_VERSION)
if(NOT ASTRO_FIRMWARE_VERSION MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
    message(FATAL_ERROR "FIRMWARE_VERSION must be MAJOR.MINOR.PATCH")
endif()
target_compile_definitions(app PRIVATE ASTRO_FIRMWARE_VERSION="${ASTRO_FIRMWARE_VERSION}")

if(DEFINED ENV{ASTRO_FIRMWARE_BUILD_ID} AND NOT "$ENV{ASTRO_FIRMWARE_BUILD_ID}" STREQUAL "")
    set(ASTRO_FIRMWARE_BUILD_ID "$ENV{ASTRO_FIRMWARE_BUILD_ID}")
    if(NOT ASTRO_FIRMWARE_BUILD_ID MATCHES "^[0-9a-f]+$")
        message(FATAL_ERROR "ASTRO_FIRMWARE_BUILD_ID must be lowercase hexadecimal")
    endif()
    string(LENGTH "${ASTRO_FIRMWARE_BUILD_ID}" ASTRO_FIRMWARE_BUILD_ID_LENGTH)
    if(NOT ASTRO_FIRMWARE_BUILD_ID_LENGTH EQUAL 32)
        message(FATAL_ERROR "ASTRO_FIRMWARE_BUILD_ID must contain 32 characters")
    endif()
    target_compile_definitions(app PRIVATE ASTRO_FIRMWARE_BUILD_ID="${ASTRO_FIRMWARE_BUILD_ID}")
endif()
if(CONFIG_PICOLIBC)
    add_compile_definitions(__STDC_WANT_LIB_EXT1__=1)
endif()

# The ESP32 WiFi adapter (libzephyr) and picolibc both define random().
# Allow the linker to pick the first definition (ESP32's) and ignore the duplicate.
if(CONFIG_WIFI_ESP32 AND CONFIG_PICOLIBC)
    zephyr_link_libraries(-Wl,--allow-multiple-definition)
endif()


target_sources(app PRIVATE src/node_main.cpp src/node_callbacks.cpp src/gnss_handler.cpp src/wifi_handler.cpp src/storage.cpp src/oled_wrapper.cpp src/oled_layout.cpp src/cfb_font_0608.c)
set_source_files_properties(src/wifi_handler.cpp PROPERTIES COMPILE_OPTIONS "-fpermissive")
message(board name is ${BOARD} \n\n)
if(BOARD STREQUAL "adafruit_feather_esp32s3")
    target_sources(app PRIVATE src/status_class.cpp)
endif()
