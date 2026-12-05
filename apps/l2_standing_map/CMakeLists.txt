# L2 step 6b-3: standing map (robot still, 10 s of LiDAR into map_builder; touch B7). Done 5 Dec with the 5-cube
# layout 0.40,0 / 0.65,0.35 / 0.70,-0.30 / 1.00,0.10 (hidden) / 0.30,-0.35: BLACK cubes 1/5 seen (only face-on
# faces echo); white-faced 4/5, 0 phantom cells. Map ~2 cm left -> lidar_pose x/y refit from the 6b-2 spin log
# (tools/lidar_pose_spin.py): 7, 0 mm. Range scale still open.
# Check: python3 tools/map_view.py --cubes "x,y; ...". Log with the dashboard (Bench tab) or tools/telem_rx.py.
# Debug (WiFi on), from this folder:
#   idf.py -D "SDKCONFIG_DEFAULTS=../../sdkconfig.defaults;../../sdkconfig.debug;../../sdkconfig.wifi" set-target esp32s3
#   idf.py -p /dev/cu.usbmodem5CE52174731 flash monitor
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
    "${PERABOT_ROOT}/components/perception"
)

# The root sdkconfig.defaults names partitions.csv relative to the project: give this project a copy.
configure_file("${PERABOT_ROOT}/partitions.csv" "${CMAKE_CURRENT_LIST_DIR}/partitions.csv" COPYONLY)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(l2_standing_map)
