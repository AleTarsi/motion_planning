cmake_minimum_required(VERSION 3.5...3.20)
project(motion_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # OMPL Planning Services
  "srv/ompl/PlanToPose.srv"
  "srv/ompl/PlanToPoses.srv"
  "srv/ompl/PlanToTransCartesian.srv"
  "srv/ompl/PlanJogAlongAxis.srv"
  "srv/ompl/PlanToJointTarget.srv"
  "srv/ompl/ExecutePlan.srv"
  # Pilz Planning Services
  "srv/pilz/PilzPlanToPoses.srv"
  "srv/pilz/PilzExecutePlan.srv"

  # Execution
  "srv/execute/ExecuteTraj.srv"


  DEPENDENCIES geometry_msgs moveit_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_export_dependencies(geometry_msgs)
ament_export_dependencies(moveit_msgs)
ament_export_dependencies(std_msgs)

ament_package()
