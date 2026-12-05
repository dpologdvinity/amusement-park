# Unit tests (doctest). One executable, discovered per test case for ctest.
add_library(coaster_test_support STATIC support/test_tracks.cpp)
target_link_libraries(coaster_test_support PUBLIC coaster_core)
target_include_directories(coaster_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(coaster_tests core/test_vec3.cpp core/test_track.cpp core/test_baked.cpp core/test_car_pose.cpp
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

# CLI contract of calibrate: it builds the track in-process from --osm and --profile (there is no
# --trk, so a stale .trk can never be scored against a newer profile), and a usage or validation
# error exits 2 with one line on stderr. A profile that isn't one (here the OSM export) must be
# rejected before the expensive plan fit.
set(REPO_OSM ${CMAKE_SOURCE_DIR}/docs/research/osm-track.geojson)
set(REPO_PROFILE ${CMAKE_SOURCE_DIR}/data/ride-of-steel/profile.json)
foreach(
  cli_case IN
  ITEMS "rejects --trk|--trk|ride.trk|--profile|${REPO_PROFILE}@unknown argument --trk"
        "needs --osm|--profile|${REPO_PROFILE}@usage: calibrate --osm <geojson> --profile <json>"
        "reports an unreadable file|--osm|no-such.geojson|--profile|${REPO_PROFILE}@cannot read"
        "rejects a malformed profile|--osm|${REPO_OSM}|--profile|${REPO_OSM}@calibrate: profile:")
  string(FIND "${cli_case}" "|" name_end)
  string(SUBSTRING "${cli_case}" 0 ${name_end} cli_name)
  math(EXPR args_begin "${name_end} + 1")
  string(SUBSTRING "${cli_case}" ${args_begin} -1 cli_rest)
  string(FIND "${cli_rest}" "@" args_end)
  string(SUBSTRING "${cli_rest}" 0 ${args_end} cli_args)
  math(EXPR regex_begin "${args_end} + 1")
  string(SUBSTRING "${cli_rest}" ${regex_begin} -1 cli_regex)
  add_test(NAME "calibrate cli: ${cli_name}"
           COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:calibrate> "-DARGS=${cli_args}"
                   -DEXPECT_EXIT=2 "-DEXPECT_STDERR=${cli_regex}" -P
                   ${CMAKE_CURRENT_SOURCE_DIR}/tools/expect_exit.cmake)
endforeach()
# Rejected by the up-front profile shape check, so it never reaches the plan fit (about 30 s
# under ASan); the cap is generous for a JSON parse.
set_tests_properties("calibrate cli: rejects a malformed profile" PROPERTIES TIMEOUT 10)

# C ABI (wasm/coaster_api.h) built natively; reads the baked real track like tools_tests.
add_executable(api_tests api/test_coaster_api.cpp)
target_link_libraries(api_tests PRIVATE coaster_api coaster_core)
target_include_directories(api_tests PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
target_compile_definitions(api_tests PRIVATE RIDE_TRK_PATH="${RIDE_TRK_PATH}")
add_dependencies(api_tests ride_of_steel_trk)
doctest_discover_tests(api_tests TEST_PREFIX "api: ")

# Pre-load behaviour needs a process that never loads a ride, so it is its own executable.
add_executable(api_preload_tests api/test_coaster_api_preload.cpp)
target_link_libraries(api_preload_tests PRIVATE coaster_api coaster_core)
target_include_directories(api_preload_tests PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
doctest_discover_tests(api_preload_tests TEST_PREFIX "api: ")

# scripts/build-wasm.sh must fail loudly when `emsdk construct_env` fails (fake emsdk, no network).
add_test(NAME "scripts: build-wasm stops on a failing construct_env"
         COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/scripts/test_build_wasm.sh ${PROJECT_SOURCE_DIR})
set_tests_properties("scripts: build-wasm stops on a failing construct_env" PROPERTIES TIMEOUT 30)
