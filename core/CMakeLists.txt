# Physics core: pure C++20, no I/O, no third-party runtime dependencies.
add_library(coaster_core INTERFACE)
target_include_directories(coaster_core INTERFACE include)
target_compile_features(coaster_core INTERFACE cxx_std_20)
