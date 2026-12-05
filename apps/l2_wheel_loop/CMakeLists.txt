# L2 step 4b: closed-loop wheel bench (wheel_pi x2 on trapezoid profiles, touch B7). PASSED 5 Dec (4b-2):
# L1 kp 14.5 ki 2268 chosen, end error <= 0.3 mm. ROBOT ON THE FLOOR, ~0.6 m clear. Analyse: python tools/wheel_loop_plot.py --plot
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
)

# The root sdkconfig.defaults names partitions.csv relative to the project: give this project a copy.
configure_file("${PERABOT_ROOT}/partitions.csv" "${CMAKE_CURRENT_LIST_DIR}/partitions.csv" COPYONLY)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(l2_wheel_loop)
