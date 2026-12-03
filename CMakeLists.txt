# Top-level build for the Ride of Steel simulator.
cmake_minimum_required(VERSION 3.25)
project(amusement_park LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow)

enable_testing()
add_subdirectory(core)
add_subdirectory(trackgen)
add_subdirectory(tests)
