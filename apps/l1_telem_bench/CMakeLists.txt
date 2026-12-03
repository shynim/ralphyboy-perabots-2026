# L1 bench: WiFi/UDP debug telemetry cost and reliability (fake CTRL + IO load, nothing moves). PASSED 3 Dec.
# Debug (WiFi on), from this folder:
#   idf.py -D "SDKCONFIG_DEFAULTS=../../sdkconfig.defaults;../../sdkconfig.debug;../../sdkconfig.wifi" set-target esp32s3
#   idf.py -p COM14 flash monitor        then on the PC: python tools/telem_rx.py
# Baseline (radio not built in): same, with SDKCONFIG_DEFAULTS=../../sdkconfig.defaults only.
cmake_minimum_required(VERSION 3.16)

set(PERABOT_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "${PERABOT_ROOT}/sdkconfig.defaults")
endif()
set(EXTRA_COMPONENT_DIRS
    "${PERABOT_ROOT}/components/config"
    "${PERABOT_ROOT}/components/core"
    "${PERABOT_ROOT}/components/perabot_hal"
    "${PERABOT_ROOT}/components/drivers"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(l1_telem_bench)
