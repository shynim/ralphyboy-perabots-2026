# L1 bench: motors + encoders automatic sequence (signs, L/R mapping, rail, reversal handshake, deadband, brake, counts per turn)
# Build from this folder: idf.py set-target esp32s3 && idf.py -p COM14 flash monitor
cmake_minimum_required(VERSION 3.16)

set(PERABOT_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
set(SDKCONFIG_DEFAULTS "${PERABOT_ROOT}/sdkconfig.defaults")
set(EXTRA_COMPONENT_DIRS
    "${PERABOT_ROOT}/components/config"
    "${PERABOT_ROOT}/components/core"
    "${PERABOT_ROOT}/components/perabot_hal"
    "${PERABOT_ROOT}/components/drivers"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(l1_motors_encoders)
