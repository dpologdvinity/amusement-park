# trackbuild: OSM geojson + profile.json -> baked .trk.
add_executable(trackbuild main.cpp)
target_link_libraries(trackbuild PRIVATE coaster_trackgen)
