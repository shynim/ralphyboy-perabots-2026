# L2 step 6b-2: LiDAR point timing bench (still 4 s, 2 turns CCW + 2 CW at 2 rad/s, still 4 s; touch B7). PASSED 5 Dec:
# offset CCW +18.9 / CW +17.5 ms -> tuning.h lidar_point_time_offset_us = 18200 (the BNO085 heading lags); walls
# 13 mm rms while spinning vs 6 mm still (UART read jitter); IMU heading after 4 turns +0.06 deg.
# Check: python tools/lidar_timing.py --plot. Log with the dashboard (Bench tab) or tools/telem_rx.py.
# Debug (WiFi on), from this folder:
#   idf.py -D "SDKCONFIG_DEFAULTS=../../sdkconfig.defaults;../../sdkconfig.debug;../../sdkconfig.wifi" set-target esp32s3
#   idf.py -p COM14 flash monitor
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
project(l2_lidar_timing)
