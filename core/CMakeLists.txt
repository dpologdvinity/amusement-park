# Physics core: pure C++20, no I/O, no third-party runtime dependencies.
add_library(coaster_core STATIC src/track.cpp src/baked.cpp src/sim.cpp src/zones.cpp src/rider.cpp
                               src/stall.cpp)
target_include_directories(coaster_core PUBLIC include)
target_compile_features(coaster_core PUBLIC cxx_std_20)
