# L2 step 6b-4: moving map (touch B7: 3 s standing map, path (0,0)-(0.15,0)-(0.30,0.18)-(0.78,0.18) at 0.20 m/s,
# 360 deg spin at 0.8 rad/s, all mapped). PASSED 5 Dec with BLACK cubes (6b-3 layout): 4/5 seen, 0 phantom cells,
# 9.4 mm mean, path end 3 mm, cross-track 2.6 mm. Cube 2 is passed 12-14 cm away = inside the LiDAR's 15 cm minimum.
# Needed tuning::map_max_range_m 1.5 -> 0.6 (beams pass over black cubes past ~0.6 m and erased one).
# Check: python3 tools/map_view.py --cubes "0.40,0.00; 0.65,0.35; 0.70,-0.30; 1.00,0.10; 0.30,-0.35"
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
project(l2_moving_map)
