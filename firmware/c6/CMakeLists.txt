cmake_minimum_required(VERSION 3.16)

# Enable ESP-IDF components we need
set(EXTRA_COMPONENT_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/components
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(nodehexa-c6-brain)
