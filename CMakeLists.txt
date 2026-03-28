cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32_c6_matter_door_sensor)
idf_build_set_property(MINIMAL_BUILD ON)