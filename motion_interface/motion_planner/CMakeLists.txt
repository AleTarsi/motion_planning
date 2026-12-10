cmake_minimum_required(VERSION 3.5...3.20)
project(motion_planner VERSION 1.0 LANGUAGES CXX)

# ------------------------------------------------------------------------------
# 1. Global Build Settings
# ------------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ------------------------------------------------------------------------------
# 2. Define Dependency Groups
# ------------------------------------------------------------------------------

set(ROS_CORE_DEPENDS
  ament_cmake
  rclcpp
  rclcpp_action
  pluginlib
  backward_ros
  geometry_msgs
  shape_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
)

set(ROS_CONTROL_DEPENDS
  controller_manager_msgs
)

set(MOVEIT_DEPENDS
  moveit_core
  moveit_visual_tools
  rviz_visual_tools
  motion_interfaces
  moveit_ros_planning_interface
  moveit_ros_planning
  moveit_msgs
)

set(UTILITY_DEPENDS
  yaml_cpp_vendor
  backward_ros
)

set(PARAMETER_DEPENDS
  generate_parameter_library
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

foreach(dep ${ROS_CONTROL_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

foreach(dep ${UTILITY_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

foreach(dep ${PARAMETER_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# ------------------------------------------------------------------------------
# 4. Build the main library
# ------------------------------------------------------------------------------

# Base MoveIt Planner Class
add_library(base_moveit_planner
  src/base_moveit_planner.cpp
)

target_include_directories(base_moveit_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(
  base_moveit_planner
  ${ROS_CORE_DEPENDS}
  ${MOVEIT_DEPENDS}
  ${UTILITY_DEPENDS}
)

# PILZ Planner Library
add_library(pilz_planner
  src/pilz_planner.cpp
)

target_include_directories(pilz_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  pilz_planner
  ${ROS_CORE_DEPENDS}
  ${MOVEIT_DEPENDS}
  ${UTILITY_DEPENDS}
)

# Motion Planner Library - OMPL
add_library(ompl_planner
  src/ompl_planner.cpp
)

target_include_directories(ompl_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  ompl_planner
  ${ROS_CORE_DEPENDS}
  ${MOVEIT_DEPENDS}
  ${UTILITY_DEPENDS}
)

# CRISP Planner Library
add_library(crisp_planner
  src/crisp_planner.cpp
)

target_include_directories(crisp_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  crisp_planner
  ${ROS_CORE_DEPENDS}
  ${MOVEIT_DEPENDS}
  ${ROS_CONTROL_DEPENDS}
  ${UTILITY_DEPENDS}
  ${PARAMETER_DEPENDS}
)

# CRISP parameters of the setup (SETUP_NAME at build time), or of Default when the setup has none
set(CRISP_PARAMETERS_FILE config/$ENV{SETUP_NAME}/crisp_planner.yaml)
if(NOT EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${CRISP_PARAMETERS_FILE})
  set(CRISP_PARAMETERS_FILE config/Default/crisp_planner.yaml)
endif()
generate_parameter_library(
  crisp_planner_parameters
  ${CRISP_PARAMETERS_FILE}
)

target_link_libraries(
    crisp_planner
    crisp_planner_parameters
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
  TARGETS base_moveit_planner
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  TARGETS pilz_planner
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  TARGETS ompl_planner
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  TARGETS crisp_planner crisp_planner_parameters
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)


# Export for downstream packages
ament_export_targets(export_${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_dependencies(${ROS_CORE_DEPENDS} ${MOVEIT_DEPENDS} ${UTILITY_DEPENDS} ${ROS_CONTROL_DEPENDS})

# ------------------------------------------------------------------------------
# 6. Python Install (if needed)
# ------------------------------------------------------------------------------

ament_python_install_package(${PROJECT_NAME})

# Install Python scripts
install(PROGRAMS
  motion_planner/robot_abstract.py
  DESTINATION lib/${PROJECT_NAME}
)

# ------------------------------------------------------------------------------
# 7. Share directories
# ------------------------------------------------------------------------------
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# ------------------------------------------------------------------------------
# 8. Package Declaration
# ------------------------------------------------------------------------------
ament_package()
