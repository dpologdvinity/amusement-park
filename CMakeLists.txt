# Top-level build for the Ride of Steel simulator.
cmake_minimum_required(VERSION 3.25)
project(amusement_park LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(EMSCRIPTEN)
  # Wasm exceptions must be enabled on every compile and the link, core included.
  add_compile_options(-fwasm-exceptions)
  add_link_options(-fwasm-exceptions)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow)

enable_testing()
add_subdirectory(core)
add_subdirectory(wasm)
# The generators, tools and tests only build natively; the wasm configure builds core and the ABI.
if(NOT EMSCRIPTEN)
  add_subdirectory(trackgen)
  add_subdirectory(tools)

  # Build-time bake of the real track: re-runs exactly when trackbuild, the profile or the OSM
  # export change. Tests that need it read RIDE_TRK_PATH and depend on ride_of_steel_trk.
  set(RIDE_TRK_PATH ${CMAKE_BINARY_DIR}/ride-of-steel.trk)
  add_custom_command(
    OUTPUT ${RIDE_TRK_PATH}
    COMMAND trackbuild --osm ${CMAKE_SOURCE_DIR}/docs/research/osm-track.geojson
            --profile ${CMAKE_SOURCE_DIR}/data/ride-of-steel/profile.json --out ${RIDE_TRK_PATH}
    DEPENDS trackbuild ${CMAKE_SOURCE_DIR}/data/ride-of-steel/profile.json
            ${CMAKE_SOURCE_DIR}/docs/research/osm-track.geojson
    COMMENT "Baking ride-of-steel.trk")
  add_custom_target(ride_of_steel_trk ALL DEPENDS ${RIDE_TRK_PATH})
  add_subdirectory(tests)
endif()
