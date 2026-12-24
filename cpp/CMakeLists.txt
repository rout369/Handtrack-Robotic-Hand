cmake_minimum_required(VERSION 3.20)
project(HandTrackCpp LANGUAGES CXX)

# Optimized build by default. Without this CMake compiles with NO optimization,
# which makes the JSON parsing several times slower and skews the benchmarks.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# third_party holds nlohmann/json.hpp
include_directories(include third_party)

enable_testing()

add_executable(test_vector3 ../tests/test_vector3.cpp)
add_test(NAME vector3 COMMAND test_vector3)

add_executable(test_loader ../tests/test_loader.cpp)
add_test(NAME loader COMMAND test_loader)

add_executable(handtrack_inspect src/main.cpp)

add_executable(test_geometry ../tests/test_geometry.cpp)
add_test(NAME geometry COMMAND test_geometry)

add_executable(angles_demo src/angles_demo.cpp)

add_executable(test_fingers ../tests/test_fingers.cpp)
add_test(NAME fingers COMMAND test_fingers)

add_executable(analyze_demo src/analyze_demo.cpp)

add_executable(trace_demo src/trace_demo.cpp)

add_executable(test_filter ../tests/test_filter.cpp)
add_test(NAME filter COMMAND test_filter)

add_executable(replay_demo src/replay_demo.cpp)

add_executable(stream_analyzer src/stream_analyzer.cpp)

add_executable(test_mapper ../tests/test_mapper.cpp)
add_test(NAME mapper COMMAND test_mapper)
