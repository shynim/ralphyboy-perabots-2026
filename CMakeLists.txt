cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/components/config"
    "${CMAKE_CURRENT_SOURCE_DIR}/components/core"
    "${CMAKE_CURRENT_SOURCE_DIR}/components/perabot_hal"
    "${CMAKE_CURRENT_SOURCE_DIR}/components/drivers"
    "${CMAKE_CURRENT_SOURCE_DIR}/components/perception"
    # "${CMAKE_CURRENT_SOURCE_DIR}/components/estimation"
    # "${CMAKE_CURRENT_SOURCE_DIR}/components/control"
    # "${CMAKE_CURRENT_SOURCE_DIR}/components/planning"
    # "${CMAKE_CURRENT_SOURCE_DIR}/components/mission"
    # "${CMAKE_CURRENT_SOURCE_DIR}/components/system"
)

project(perabot)