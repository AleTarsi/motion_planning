cmake_minimum_required(VERSION 3.8)
project(grasp_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ------------------------------------------------------------------------------
# Dependencies
# ------------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)

# ROS packages (used through ament_target_dependencies)
set(ROS_DEPENDS
  rclcpp
  geometry_msgs
  sensor_msgs
  planning_interfaces
  backward_ros  # stack traces on crashes
)
foreach(dep ${ROS_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# Plain CMake packages (linked through their imported targets)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)

# ------------------------------------------------------------------------------
# Parameters: scoring and selection, defaults compiled into the node.
# The end effector (end_effector_id, finger_joints, ee_depth) is passed by launch/grasp_planner.launch.py
# from the setup: config/<setup_name>/pipeline.yaml and config/end_effectors.yaml.
# ------------------------------------------------------------------------------
generate_parameter_library(
  grasp_planner_parameters
  config/grasp_planner_parameters.yaml
)

# ------------------------------------------------------------------------------
# Grasp planning service node
# ------------------------------------------------------------------------------
add_executable(srv_grasp_planner
  src/srv_grasp_planner.cpp
  src/parse_qd_archive.cpp
)
target_include_directories(srv_grasp_planner PRIVATE
  ${PROJECT_SOURCE_DIR}/include
)
ament_target_dependencies(srv_grasp_planner ${ROS_DEPENDS})
target_link_libraries(srv_grasp_planner
  grasp_planner_parameters
  Eigen3::Eigen
  nlohmann_json::nlohmann_json
)

# ------------------------------------------------------------------------------
# Installation
# ------------------------------------------------------------------------------
# Executables go to lib/<pkg> so `ros2 run` and launch files can find them
install(TARGETS srv_grasp_planner
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS grasp_planner_parameters
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Example client: ros2 run grasp_planner grasp_plan_client.py --object mug 0.5 0 0.1
install(PROGRAMS
  scripts/grasp_plan_client.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
