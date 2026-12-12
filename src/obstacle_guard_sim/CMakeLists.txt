cmake_minimum_required(VERSION 3.16)
project(obstacle_guard_sim NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY worlds launch scenarios DESTINATION share/${PROJECT_NAME})

# Simulator tests are NOT registered with colcon test: they need Gazebo with
# rendering and take minutes. Run them explicitly:
#   RUN_SIM_TESTS=1 python3 -m pytest src/obstacle_guard_sim/test -v
ament_package()
