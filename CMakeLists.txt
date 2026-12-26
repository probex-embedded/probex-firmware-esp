cmake_minimum_required(VERSION 3.16)

# Give a fresh checkout a C6 default; allow explicit sdkconfig selections.
if(NOT SDKCONFIG_DEFAULTS AND NOT DEFINED ENV{SDKCONFIG_DEFAULTS})
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.defaults.esp32c6")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Check the actual target resolved by IDF, including cached build directories.
if(NOT IDF_TARGET STREQUAL "esp32c6")
    message(FATAL_ERROR
        "ProbeX currently builds only for ESP32-C6; got '${IDF_TARGET}'. "
        "Select esp32c6 in a clean build directory.")
endif()

if(NOT DEFINED PROBEX_VERSION)
    set(PROBEX_VERSION "0.5.6")
endif()
set(PROJECT_VER "${PROBEX_VERSION}")
project(probex_esp)
