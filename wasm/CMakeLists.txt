# C ABI over the physics core. `coaster_api` is built natively (for the tests) and as the
# `coaster_wasm` Emscripten module (configure with `emcmake cmake --preset wasm`).
add_library(coaster_api STATIC coaster_api.cpp)
target_link_libraries(coaster_api PUBLIC coaster_core)
target_include_directories(coaster_api PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

if(EMSCRIPTEN)
  set(coaster_exports
      coaster_load coaster_last_error coaster_reset coaster_dispatch coaster_step coaster_snapshot
      coaster_snapshot_len coaster_track_sample_count coaster_track_samples coaster_zone_count
      coaster_zones coaster_track_length coaster_heartline_height malloc free)
  list(TRANSFORM coaster_exports PREPEND "_")
  list(JOIN coaster_exports "," coaster_exports_arg)

  add_executable(coaster_wasm coaster_api.cpp)
  target_link_libraries(coaster_wasm PRIVATE coaster_core)
  set_target_properties(coaster_wasm PROPERTIES OUTPUT_NAME coaster SUFFIX ".mjs")
  target_compile_options(coaster_wasm PRIVATE -O3)
  # -fwasm-exceptions is set globally in the top-level CMakeLists (compile and link).
  target_link_options(
    coaster_wasm
    PRIVATE
    -O3
    -sMODULARIZE=1
    -sEXPORT_ES6=1
    -sENVIRONMENT=web,node
    -sALLOW_MEMORY_GROWTH=1
    "-sEXPORTED_FUNCTIONS=${coaster_exports_arg}"
    -sEXPORTED_RUNTIME_METHODS=HEAPU8,HEAPF64,UTF8ToString)
endif()
