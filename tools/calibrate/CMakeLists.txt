# calibrate: build the track from the OSM export and profile in-process, simulate a full ride and
# print the section 8 scorecard.
# The scorecard is a library so the tests can run rides and score them in-process.
add_library(coaster_scorecard STATIC scorecard.cpp)
target_include_directories(coaster_scorecard SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
target_link_libraries(coaster_scorecard PUBLIC coaster_core)
target_include_directories(coaster_scorecard PUBLIC ${PROJECT_SOURCE_DIR}/tools)

add_executable(calibrate main.cpp)
target_link_libraries(calibrate PRIVATE coaster_scorecard coaster_trackgen)
