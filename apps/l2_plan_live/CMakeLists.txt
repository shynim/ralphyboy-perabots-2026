# L2 step 7b: plan on the live map (touch B7: 3 s standing map, 360 deg look-around, PLAN task: complete_cubes ->
# inflate 9 cm -> A* -> smooth_path (pivots 10.5 cm clear), drive to (0.95, -0.15) with replans on every snapshot).
# PASSED 6 Dec on run 2 (black cubes, 6b-3 layout): goal reached, closest true cube 82 mm. Run 1 stopped safely (a lone
# corner cell grown onto free cells: fixed by the min-free cube placement). Path ends now at the exact robot / goal.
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
    "${PERABOT_ROOT}/components/planning"
)

# The root sdkconfig.defaults names partitions.csv relative to the project: give this project a copy.
configure_file("${PERABOT_ROOT}/partitions.csv" "${CMAKE_CURRENT_LIST_DIR}/partitions.csv" COPYONLY)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(l2_plan_live)
