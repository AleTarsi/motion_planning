cmake_minimum_required(VERSION 3.5...3.20)
project(planning_scene_manager VERSION 1.0 LANGUAGES CXX)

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
  geometry_msgs
  sensor_msgs
  shape_msgs
  std_msgs
  visualization_msgs
  rosidl_default_runtime
)

# MoveIt Dependencies 
set(MOVEIT_DEPENDS
  moveit_core
  moveit_visual_tools
  moveit_ros_planning_interface
  moveit_ros_planning
  moveit_msgs
)

# Computer Vision Dependencies
set(CV_DEPENDS
  octomap
  octomap_msgs
)

# Utility Dependencies
set(UTILITY_DEPENDS
  Eigen3
  backward_ros
)

# Dependencies specific to this ROS workspace
set(ROS_WORKSPACE_DEPENDS
  motion_interfaces
  motion_planner
  planning_interfaces
)

# ------------------------------------------------------------------------------
# 3. Find Packages 
# ------------------------------------------------------------------------------

foreach(dep ${ROS_CORE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

foreach(dep ${MOVEIT_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

foreach(dep ${CV_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

foreach(dep ${UTILITY_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

foreach(dep ${ROS_WORKSPACE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# PCL: link only non-GUI parts to avoid VTK/Qt
find_package(PCL REQUIRED COMPONENTS
  common
  filters
  registration
  # io            # intentionally excluded
  # visualization # intentionally excluded
)

# ROS pcl_conversions: headers only (do NOT link it)
find_package(pcl_conversions REQUIRED)
find_package(assimp REQUIRED)    # mesh loading (common.hpp)
find_package(yaml-cpp REQUIRED)  # config files (utils.hpp, *.cpp)
message(STATUS "pcl_conversions include dirs: ${pcl_conversions_INCLUDE_DIRS}")

# Common PCL libs we *do* use
set(COMMON_PCL_LIBS
  pcl_common
  pcl_filters
  pcl_registration
#   $<TARGET_NAME:pcl_io>
)

# ------------------------------------------------------------------------------
# 4. Build the main library
# ------------------------------------------------------------------------------

## Planning Scene Monitor Library
add_library(planning_scene_monitor
  src/planning_scene_monitor.cpp
)

target_include_directories(planning_scene_monitor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${pcl_conversions_INCLUDE_DIRS}
)

ament_target_dependencies(
  planning_scene_monitor
  ${ROS_CORE_DEPENDS}
  ${MOVEIT_DEPENDS}
  ${CV_DEPENDS}
  ${UTILITY_DEPENDS}
  ${ROS_WORKSPACE_DEPENDS}
)

target_link_libraries(planning_scene_monitor
  ${COMMON_PCL_LIBS}
  assimp::assimp
  yaml-cpp::yaml-cpp
)

## CollisionCheck Library
add_library(collision_check
  src/collision_check.cpp
)

target_include_directories(collision_check PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${pcl_conversions_INCLUDE_DIRS}
)

ament_target_dependencies(
  collision_check
  ${ROS_CORE_DEPENDS}
  ${MOVEIT_DEPENDS}
  ${UTILITY_DEPENDS}
  ${ROS_WORKSPACE_DEPENDS}
)

target_link_libraries(collision_check
  ${COMMON_PCL_LIBS}
  assimp::assimp
  yaml-cpp::yaml-cpp
)

# ------------------------------------------------------------------------------
# 5. Install and Export
# ------------------------------------------------------------------------------

# Install headers
install(
  DIRECTORY include/
  DESTINATION include
)

# Install library + create an export group
install(
  TARGETS planning_scene_monitor
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  TARGETS collision_check
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Export for downstream packages
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(${ROS_CORE_DEPENDS} ${MOVEIT_DEPENDS} ${CV_DEPENDS} ${UTILITY_DEPENDS} ${ROS_WORKSPACE_DEPENDS} PCL pcl_conversions assimp yaml-cpp)

# ------------------------------------------------------------------------------
# 6. Share launch/config files
# ------------------------------------------------------------------------------
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# ------------------------------------------------------------------------------
# 8. Package Declaration
# ------------------------------------------------------------------------------
ament_package()