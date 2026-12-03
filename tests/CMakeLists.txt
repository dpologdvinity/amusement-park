# Unit tests (doctest). One executable, discovered per test case for ctest.
add_library(coaster_test_support STATIC support/test_tracks.cpp)
target_link_libraries(coaster_test_support PUBLIC coaster_core)
target_include_directories(coaster_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(coaster_tests core/test_vec3.cpp core/test_track.cpp core/test_baked.cpp
                              core/test_sim_gravity.cpp core/test_sim_dissipation.cpp
                              core/test_sim_zones.cpp core/test_rider.cpp)
target_link_libraries(coaster_tests PRIVATE coaster_core coaster_test_support)
target_include_directories(coaster_tests PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
include(${PROJECT_SOURCE_DIR}/third_party/doctest/doctest.cmake)
doctest_discover_tests(coaster_tests)
