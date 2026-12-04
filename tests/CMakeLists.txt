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

# trackgen tests read repository files (OSM export, profile.json) through REPO_ROOT.
# support/test_plans.cpp builds analytic plan curves, so it needs trackgen and lives here rather
# than in coaster_test_support (core only).
add_executable(trackgen_tests trackgen/fixtures.cpp trackgen/test_osm_plan.cpp
                              trackgen/test_profile.cpp trackgen/test_bake.cpp
                              trackgen/test_banking.cpp trackgen/test_pipeline.cpp
                              support/test_plans.cpp)
target_link_libraries(trackgen_tests PRIVATE coaster_trackgen coaster_test_support)
target_include_directories(trackgen_tests PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
target_compile_definitions(trackgen_tests PRIVATE REPO_ROOT="${CMAKE_SOURCE_DIR}")
doctest_discover_tests(trackgen_tests)

# The baked real track comes from the build-time custom target in the top-level CMakeLists.
# The scorecard tests also bake edited profiles in-process, so they share the trackgen fixtures.
add_executable(tools_tests tools/test_trackbuild.cpp tools/test_atomic_write.cpp
                           tools/test_scorecard.cpp tools/test_ride_invariants.cpp
                           trackgen/fixtures.cpp)
target_link_libraries(tools_tests PRIVATE coaster_scorecard coaster_trackgen coaster_test_support
                                          trackbuild_io)
target_include_directories(tools_tests PRIVATE ${PROJECT_SOURCE_DIR}/third_party
                                               ${CMAKE_CURRENT_SOURCE_DIR}/trackgen)
target_compile_definitions(tools_tests PRIVATE RIDE_TRK_PATH="${RIDE_TRK_PATH}"
                                               REPO_ROOT="${CMAKE_SOURCE_DIR}")
add_dependencies(tools_tests ride_of_steel_trk)
doctest_discover_tests(tools_tests)
