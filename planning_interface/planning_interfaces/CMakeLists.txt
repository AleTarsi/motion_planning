cmake_minimum_required(VERSION 3.5...3.20)
project(planning_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # Grasp Planning Services  
  "srv/grasp/GraspPlan.srv"
  # Scene Management Services
  "srv/scene/SceneUpdate.srv"
  "srv/scene/GraspCollisionCheck.srv"

  #Msg Definitions
  "msg/Grasp.msg"
  "msg/GraspInfo.msg"
  "msg/RobotTrajectories.msg"

  DEPENDENCIES geometry_msgs moveit_msgs std_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_export_dependencies(geometry_msgs)
ament_export_dependencies(moveit_msgs)
ament_export_dependencies(std_msgs)
ament_export_dependencies(sensor_msgs)

ament_package()
