# Unit tests (doctest). One executable, discovered per test case for ctest.
add_executable(coaster_tests core/test_vec3.cpp)
target_link_libraries(coaster_tests PRIVATE coaster_core)
target_include_directories(coaster_tests PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
include(${PROJECT_SOURCE_DIR}/third_party/doctest/doctest.cmake)
doctest_discover_tests(coaster_tests)
