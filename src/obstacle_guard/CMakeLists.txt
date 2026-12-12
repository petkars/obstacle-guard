cmake_minimum_required(VERSION 3.16)
project(obstacle_guard CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

option(OBSTACLE_GUARD_COVERAGE "Instrument for gcov/gcovr coverage" OFF)
if(OBSTACLE_GUARD_COVERAGE)
  add_compile_options(--coverage -O0 -g)
  add_link_options(--coverage)
endif()

# ---------------------------------------------------------------------------
# Core library: no ROS dependency. Builds and tests with plain CMake, which is
# what the fast "core" CI job and local coverage runs use.
# ---------------------------------------------------------------------------
add_library(obstacle_guard_core
  src/detector.cpp
  src/safety_monitor.cpp
  src/degradation.cpp
  src/io.cpp)
target_include_directories(obstacle_guard_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(obstacle_guard_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(obstacle_guard_cli src/obstacle_guard_cli.cpp)
target_link_libraries(obstacle_guard_cli obstacle_guard_core)
add_executable(envelope_sweep src/envelope_sweep.cpp)
target_link_libraries(envelope_sweep obstacle_guard_core)

set(CORE_TEST_SOURCES
  test/test_detector.cpp
  test/test_safety_monitor.cpp
  test/test_io.cpp
  test/test_degradation.cpp
  test/test_golden_regression.cpp
  test/test_envelope_regression.cpp)
set(TEST_DATA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/test/data")

find_package(ament_cmake QUIET)

if(NOT ament_cmake_FOUND)
  # ------------------------- plain CMake mode ------------------------------
  message(STATUS "ament_cmake not found: building core library and tests only")
  include(CTest)
  if(BUILD_TESTING)
    # Prefer a system GoogleTest (apt: libgtest-dev); fall back to download.
    find_package(GTest QUIET)
    if(NOT GTest_FOUND)
      include(FetchContent)
      FetchContent_Declare(googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
      set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
      FetchContent_MakeAvailable(googletest)
    endif()
    add_executable(core_tests ${CORE_TEST_SOURCES})
    target_link_libraries(core_tests obstacle_guard_core GTest::gtest_main)
    target_compile_definitions(core_tests PRIVATE TEST_DATA_DIR="${TEST_DATA_DIR}")
    include(GoogleTest)
    gtest_discover_tests(core_tests)
  endif()
  return()
endif()

# ----------------------------- ROS 2 mode ----------------------------------
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(obstacle_guard_node src/obstacle_guard_node.cpp)
target_link_libraries(obstacle_guard_node obstacle_guard_core)
ament_target_dependencies(obstacle_guard_node rclcpp sensor_msgs std_msgs)

add_executable(degradation_injector_node src/degradation_injector_node.cpp)
target_link_libraries(degradation_injector_node obstacle_guard_core)
ament_target_dependencies(degradation_injector_node rclcpp sensor_msgs)

install(TARGETS obstacle_guard_core obstacle_guard_node degradation_injector_node obstacle_guard_cli envelope_sweep
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(core_tests ${CORE_TEST_SOURCES})
  target_link_libraries(core_tests obstacle_guard_core)
  target_compile_definitions(core_tests PRIVATE TEST_DATA_DIR="${TEST_DATA_DIR}")

  # Integration: real node process, synthetic clouds, asserts on /stop.
  # IT-01 gets its own file so it always starts from a node with no input.
  add_launch_test(test/test_node_startup.py TIMEOUT 60)
  add_launch_test(test/test_node_integration.py TIMEOUT 120)
endif()

ament_package()
