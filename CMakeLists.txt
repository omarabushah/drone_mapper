cmake_minimum_required(VERSION 3.22)
project(drone_mapper LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Dependencies via FetchContent (no vcpkg / root required)
# ---------------------------------------------------------------------------
include(FetchContent)

FetchContent_Declare(
    fmt
    GIT_REPOSITORY https://github.com/fmtlib/fmt.git
    GIT_TAG        10.2.1
    GIT_SHALLOW    TRUE
)

FetchContent_Declare(
    mp-units
    GIT_REPOSITORY https://github.com/mpusz/mp-units.git
    GIT_TAG        v2.5.0
    GIT_SHALLOW    TRUE
    SOURCE_SUBDIR  src
)

FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.15.2
    GIT_SHALLOW    TRUE
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)

set(MP_UNITS_API_CONTRACTS "NONE" CACHE STRING "")
FetchContent_MakeAvailable(fmt mp-units googletest)

# ---------------------------------------------------------------------------
# cpp_course headers
# The drone implements MockLidarSensor itself (src/lidar_sensor.cpp), so only
# the header tree from example_mock_lidar is needed — no VoxelGrid.cpp and
# therefore no TinyNPY dependency.
# ---------------------------------------------------------------------------
set(CPP_COURSE_INC "${CMAKE_CURRENT_SOURCE_DIR}/../example_mock_lidar/include")

# ---------------------------------------------------------------------------
# Main executable
# ---------------------------------------------------------------------------
add_executable(drone_mapper
    src/building_map.cpp
    src/config.cpp
    src/drone.cpp
    src/lidar_sensor.cpp
    src/main.cpp
    src/movement_driver.cpp
    src/position_sensor.cpp
)

target_compile_features(drone_mapper PRIVATE cxx_std_20)
target_compile_options(drone_mapper PRIVATE -Wall -Wextra)

target_include_directories(drone_mapper PRIVATE
    src
    ${CPP_COURSE_INC}
)

target_link_libraries(drone_mapper PRIVATE mp-units::mp-units)

# ---------------------------------------------------------------------------
# Test suite
# ---------------------------------------------------------------------------
enable_testing()

add_executable(drone_tests
    tests/test_lidar.cpp
    tests/test_adapters.cpp
    tests/test_building_map.cpp
    src/building_map.cpp
    src/lidar_sensor.cpp
    src/position_sensor.cpp
)

target_compile_features(drone_tests PRIVATE cxx_std_20)
target_compile_options(drone_tests PRIVATE -Wall -Wextra)

target_include_directories(drone_tests PRIVATE
    src
    ${CPP_COURSE_INC}
)

target_link_libraries(drone_tests PRIVATE
    mp-units::mp-units
    GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(drone_tests)
