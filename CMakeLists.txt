cmake_minimum_required(VERSION 3.16.0)
# A release build names its version (.github/workflows/release.yml sets
# FIRMWARE_VERSION to the tag); it is what the app reports about itself and
# what the station shows as "Firmware que tiene". Without it ESP-IDF falls
# back to `git describe`. Must be set before project().
if(NOT "$ENV{FIRMWARE_VERSION}" STREQUAL "")
    set(PROJECT_VER "$ENV{FIRMWARE_VERSION}")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Which board this build is for goes into the app's own header
# (esp_app_desc_t.project_name), where the station reads it before writing
# anything: "CICG-trampa" or "CICG-gateway", so it never puts a trap's
# firmware on the gateway or the other way round. platformio.ini passes it
# per environment (board_build.cmake_extra_args = -DCICG_KIND=...); the bench
# tools build as plain "CICG".
if(DEFINED CICG_KIND AND NOT CICG_KIND STREQUAL "")
    project(CICG-${CICG_KIND})
else()
    project(CICG)
endif()
