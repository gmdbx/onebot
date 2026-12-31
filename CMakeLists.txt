cmake_minimum_required(VERSION 3.25)
project(OneBot VERSION 0.8.1 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT DEFINED ENV{GEODE_SDK})
    message(FATAL_ERROR "Set GEODE_SDK to the Geode SDK directory")
endif()
# The rolling Codegen binary targets newer SDK headers. Use the generator
# from the same bindings checkout as the game definitions.
set(SKIP_BUILDING_CODEGEN OFF CACHE BOOL "Use a preinstalled Geode Codegen")
add_subdirectory($ENV{GEODE_SDK} geode)
add_library(OneBot SHARED src/main.cpp)
setup_geode_mod(OneBot)
