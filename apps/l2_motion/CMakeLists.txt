# L2 step 4c-2b: motion bench (profiled drive with heading + line hold, profiled turns, 10-turn spin, 0.5 m square,
# touch B7). PASSED 5 Dec: drives 1 m +-0.5 mm, side <= 2.6 mm (robot view), turns <= 0.5 deg, 3600 deg spin +0.27 deg
# and square by eye, square closes 4.8 mm. ROBOT ON THE FLOOR, ~1.3 m clear. Check: python tools/motion_check.py --plot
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
    "${PERABOT_ROOT}/components/control"
    "${PERABOT_ROOT}/components/estimation"
)

# The root sdkconfig.defaults names partitions.csv relative to the project: give this project a copy.
configure_file("${PERABOT_ROOT}/partitions.csv" "${CMAKE_CURRENT_LIST_DIR}/partitions.csv" COPYONLY)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(l2_motion)
