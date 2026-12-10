#include "motion_planner/base_moveit_planner.hpp"
#include "motion_planner/utils/common.hpp"


static const rclcpp::Logger LOGGER = rclcpp::get_logger("srv_motion_planning");

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using MoveItVisualTools = moveit_visual_tools::MoveItVisualTools;
using PlanningSceneMonitor = planning_scene_monitor::PlanningSceneMonitor;

// Ref: https://github.com/moveit/moveit2_tutorials/blob/humble/doc/examples/motion_planning_pipeline/src/motion_planning_pipeline_tutorial.cpp

/**
 * @brief Constructor for the motion planning node
 * 
 * Creates all service endpoints for motion planning operations
 */
BaseMoveItPlanner::BaseMoveItPlanner(const rclcpp::NodeOptions &options) 
      : Node("my_move_group_interface", options) 
  { 
  RCLCPP_INFO(LOGGER, "New Move Group Interface Created.");
}

void BaseMoveItPlanner::init() {

  // Load parameters from ROS2 parameter server
  // Kinematic parameters
  this->get_parameter("planning_group", config_params_.PLANNING_GROUP);
  this->get_parameter("hand_planning_group", config_params_.HAND_PLANNING_GROUP);
  this->get_parameter("base_frame", config_params_.BASE_FRAME);
  this->get_parameter("end_effector_link", config_params_.END_EFFECTOR_LINK);
  
  // Planning pipeline
  this->get_parameter("planning_time", config_params_.PLANNING_TIME);
  this->get_parameter("num_planning_attempts", config_params_.NUM_PLANNING_ATTEMPTS);

  // Tolerances
  this->get_parameter("xyz_tolerance", config_params_.XYZ_TOLERANCE);
  this->get_parameter("rpy_tolerance", config_params_.RPY_TOLERANCE);

  // Scaling factors
  this->get_parameter("velocity_scaling_factor", config_params_.VELOCITY_SCALING_FACTOR);
  this->get_parameter("acceleration_scaling_factor", config_params_.ACCELERATION_SCALING_FACTOR);
  
  // Create the MoveIt MoveGroup Interface
  move_group_interface_ = std::make_shared<MoveGroupInterface>(shared_from_this(), 
    config_params_.PLANNING_GROUP);

  // Configure motion planning parameters
  move_group_interface_->setEndEffectorLink(config_params_.END_EFFECTOR_LINK);
  move_group_interface_->setPlanningTime(config_params_.PLANNING_TIME);
  move_group_interface_->setNumPlanningAttempts(config_params_.NUM_PLANNING_ATTEMPTS);
  move_group_interface_->setGoalTolerance(config_params_.XYZ_TOLERANCE);
  move_group_interface_->setGoalOrientationTolerance(config_params_.RPY_TOLERANCE);
  move_group_interface_->setMaxVelocityScalingFactor(config_params_.VELOCITY_SCALING_FACTOR);
  move_group_interface_->setMaxAccelerationScalingFactor(config_params_.ACCELERATION_SCALING_FACTOR);

  move_group_interface_->startStateMonitor(5.0); 

  moveit::core::RobotModelConstPtr robot_model_ = move_group_interface_->getRobotModel();

  moveit_visual_tools_ = std::make_shared<MoveItVisualTools>(shared_from_this(), 
    "base_link", rviz_visual_tools::RVIZ_MARKER_TOPIC, robot_model_);
  
  robot_model_loader::RobotModelLoaderPtr robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(
      shared_from_this(), "robot_description",
      true /* load_kinematics_solvers */);
  

  // Get robot model components
  kinematic_model = robot_model_loader_->getModel();
  
  // Create the Planning Scene Monitor
  planning_scene_monitor_ =
      std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
          shared_from_this(), robot_model_loader_, "custom_planning_scene");

  RCLCPP_INFO(LOGGER, "Planning Scene Monitor created. Update Frequency: %.2f Hz", 
      planning_scene_monitor_->getPlanningScenePublishingFrequency());

  planning_scene_monitor_->providePlanningSceneService();

  // Log configuration summary
  RCLCPP_INFO(LOGGER, "Planning group: %s", move_group_interface_->getName().c_str());
  RCLCPP_INFO(LOGGER, "Hand planning group: %s", config_params_.HAND_PLANNING_GROUP.c_str());
  RCLCPP_INFO(LOGGER, "End effector link: %s", move_group_interface_->getEndEffectorLink().c_str());
  RCLCPP_INFO(LOGGER, "Velocity scaling factor: %f", config_params_.VELOCITY_SCALING_FACTOR);
  RCLCPP_INFO(LOGGER, "Acceleration scaling factor: %f", config_params_.ACCELERATION_SCALING_FACTOR);
  RCLCPP_INFO(LOGGER, "Planning time: %f", config_params_.PLANNING_TIME);
  RCLCPP_INFO(LOGGER, "XYZ tolerance: %f", config_params_.XYZ_TOLERANCE);
  RCLCPP_INFO(LOGGER, "RPY tolerance: %f", config_params_.RPY_TOLERANCE);
  RCLCPP_INFO(LOGGER, "Motion planning solver ID: %s", config_params_.SOLVER_ID.c_str());
  
  RCLCPP_INFO_STREAM(LOGGER, motion_planner::utils::make_it_cool("New Move Group Interface and Planning Scene Monitor are Constructed.", "green"));

}



