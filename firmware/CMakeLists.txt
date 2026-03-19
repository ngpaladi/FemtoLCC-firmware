cmake_minimum_required(VERSION 3.16)

set(IDF_TARGET "esp32c6")

# Add the OpenMRN component from components/ directory
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_SOURCE_DIR}/components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(FemtoLCC)
