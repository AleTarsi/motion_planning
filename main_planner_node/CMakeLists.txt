cmake_minimum_required(VERSION 3.8...3.20)
project(main_planner_node)


# ------------------------------------------------------------------------------
# 1. Set Global Options: C++ Standard, etc.
# ------------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


# ------------------------------------------------------------------------------
# 2. Define Dependency Groups (for documentation and later use if needed)
# ------------------------------------------------------------------------------

# ROS 2 Core and Build Dependencies
set(ROS_CORE_DEPENDS
  ament_cmake
  rclcpp
  backward_ros
)

set(ROS_WORKSPACE_DEPENDS
  motion_planner
  planning_scene_manager
)

# ------------------------------------------------------------------------------
# 3. Find Packages 
# ------------------------------------------------------------------------------

foreach(dep ${ROS_CORE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

foreach(dep ${ROS_WORKSPACE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# ------------------------------------------------------------------------------
# 4. Define Targets Using Per-Target Commands
# ------------------------------------------------------------------------------

add_executable(main_planner_node src/main_planner_node.cpp)
ament_target_dependencies(main_planner_node
  ${ROS_CORE_DEPENDS}
  ${ROS_WORKSPACE_DEPENDS}
)

# ------------------------------------------------------------------------------
# 5. Install Targets
# ------------------------------------------------------------------------------
install(TARGETS 
  main_planner_node
  DESTINATION lib/${PROJECT_NAME}
)


# ------------------------------------------------------------------------------
# 6. Python Install (if needed)
# ------------------------------------------------------------------------------



# ------------------------------------------------------------------------------
# 7. Share directories
# ------------------------------------------------------------------------------
install(

DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
