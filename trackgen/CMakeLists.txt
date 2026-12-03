# Track generator: OSM plan fit, elevation profile and heartline baking. Native only; uses the
# vendored nlohmann/json for parsing, so it stays out of core/.
add_library(coaster_trackgen STATIC src/osm.cpp src/plan.cpp src/profile.cpp
                                     src/bake.cpp src/banking.cpp src/pipeline.cpp)
target_include_directories(coaster_trackgen PUBLIC include)
target_include_directories(coaster_trackgen SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
target_link_libraries(coaster_trackgen PUBLIC coaster_core)
target_compile_features(coaster_trackgen PUBLIC cxx_std_20)
