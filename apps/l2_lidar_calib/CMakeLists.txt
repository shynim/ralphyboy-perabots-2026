# L2 step 6b-1: LiDAR calibration bench (front + left wall, record A, drive 0.30 m, record B; touch B7). PASSED 5 Dec:
# LDS counts clockwise (sign -1), yaw offset -169.56 deg (halves agree 0.01 deg, tape 0.34 deg), LiDAR at x 9, y 11 mm
# -> geometry.h. The LiDAR read the 0.30 m drive 2.3 % long (encoders trusted). Check: python tools/lidar_calib.py
# --front-left <mm> --front-right <mm> --side <mm> --plot. Log with the dashboard (Bench tab) or tools/telem_rx.py.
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
project(l2_lidar_calib)
