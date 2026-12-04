# trackbuild: OSM geojson + profile.json -> baked .trk.
# trackbuild_io holds the file-publication helper so tests can link it without the tool.
add_library(trackbuild_io STATIC atomic_write.cpp)
target_include_directories(trackbuild_io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(trackbuild main.cpp)
target_link_libraries(trackbuild PRIVATE coaster_trackgen trackbuild_io)
