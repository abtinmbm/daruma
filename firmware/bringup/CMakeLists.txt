# A second firmware, only for the bench: one thing at a time, before the robot's own firmware may drive the motors.
cmake_minimum_required(VERSION 3.22)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../components")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(daruma_bringup)
