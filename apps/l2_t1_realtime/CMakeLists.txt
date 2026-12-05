# L2 Trial 1 real-time bench step 3: all Trial 1 tasks (CTRL on GPTimer, SENSOR_IO, IMU, LIDAR, fake PERCEPT/MISSION, TELEM). PASSED 4 Dec.
# WHEELS OFF THE GROUND.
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

# The root sdkconfig.defaults names partitions.csv relative to the project: give this project a copy.
configure_file("${PERABOT_ROOT}/partitions.csv" "${CMAKE_CURRENT_LIST_DIR}/partitions.csv" COPYONLY)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(l2_t1_realtime)
