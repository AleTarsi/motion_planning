#ifndef MOTION_PLANNING_HPP
#define MOTION_PLANNING_HPP

#include "motion_planner/base_moveit_planner.hpp"

// ROS2 includes
#include <rclcpp/rclcpp.hpp>

// MoveIt includes
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>

#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/planning_interface/planning_interface.h>

// TF2 includes
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

// Geometry message includes
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs//msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

// Service interfaces
#include <std_srvs/srv/trigger.hpp>
#include <motion_interfaces/srv/plan_to_pose.hpp>
#include <motion_interfaces/srv/plan_to_poses.hpp>
#include <motion_interfaces/srv/execute_traj.hpp>
#include <motion_interfaces/srv/plan_jog_along_axis.hpp>
#include <motion_interfaces/srv/plan_to_trans_cartesian.hpp>
#include <motion_interfaces/srv/plan_to_joint_target.hpp>


/**
 * @class OMPL_Planner
 * @brief Main ROS2 node for providing motion planning services via MoveIt interface
 * 
 * This class provides services for planning robot motions and executing trajectories
 * using the MoveIt motion planning framework. It offers several planning strategies
 * including pose targeting, jogging along axes, and Cartesian path planning.
 */
class OMPL_Planner : public rclcpp::Node {
public:
  /**
   * @brief Constructor for the OMPL_Planner class
   * 
   * Creates service endpoints for various motion planning operations
   */
  explicit OMPL_Planner(
    const rclcpp::NodeOptions &options =
            rclcpp::NodeOptions()
                .allow_undeclared_parameters(true)
                .automatically_declare_parameters_from_overrides(true));
  
  /**
   * @brief Initialize the node with parameters and MoveIt interfaces
   * 
   * Sets up planning parameters and initializes the MoveGroup interface
   */
  void init(std::shared_ptr<BaseMoveItPlanner> main_planner);

private:
  // Configuration parameters
  motion_planner_::ConfigParams config_params_;  ///< Configuration parameters for motion planning

  // MoveIt interfaces
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface_;  ///< MoveIt interface for motion planning
  std::shared_ptr<moveit_visual_tools::MoveItVisualTools> moveit_visual_tools_;  ///< Visualization tools for RViz
  moveit::planning_interface::MoveGroupInterface::Plan stored_plan_;  ///< Currently stored motion plan
  moveit::core::RobotModelConstPtr robot_model_;  ///< Robot model
  std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;  ///< Robot model loader
  std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor> planning_scene_monitor_;  ///< Planning scene monitor
  trajectory_processing::IterativeParabolicTimeParameterization iptp;
  
  // Service interfaces
  rclcpp::Service<motion_interfaces::srv::PlanToPose>::SharedPtr plan_to_pose_service_;  ///< Service for planning to a target pose
  rclcpp::Service<motion_interfaces::srv::PlanJogAlongAxis>::SharedPtr plan_jog_along_axis_service_;  ///< Service for jogging along an axis
  rclcpp::Service<motion_interfaces::srv::PlanToTransCartesian>::SharedPtr plan_to_trans_cartesian_service_;  ///< Service for Cartesian path planning
  rclcpp::Service<motion_interfaces::srv::PlanToJointTarget>::SharedPtr plan_to_joint_target_service_;  ///< Service for planning to joint targets
  rclcpp::Service<motion_interfaces::srv::PlanToPoses>::SharedPtr plan_to_poses_cart_approach_service_;  ///< Service for Cartesian approach planning
  rclcpp::Service<motion_interfaces::srv::ExecuteTraj>::SharedPtr execute_service_;  ///< Service for executing stored plans
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;  ///< Service for stopping execution

  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;  ///< TF broadcaster for visualizing targets

    /**
   * @brief Visualize the tool path of given trajectories
   * @param trajectories Vector of robot trajectories to visualize
   * @param ee_parent_link Pointer to the end-effector's parent link model
   */
  void drawTrajectoryToolPath(
    const std::vector<moveit_msgs::msg::RobotTrajectory> &trajectories,
    const moveit::core::LinkModel *ee_parent_link);

  /**
   * @brief Get the current pose of the end-effector
   * @return Current end-effector pose as geometry_msgs::msg::Pose
   */
  geometry_msgs::msg::Pose get_current_pose();

  /**
   * @brief Convert a moveit_msgs::msg::RobotTrajectory message to a RobotTrajectory object
   * 
   * @param robot_trajectory Output RobotTrajectory object
   * @param trajectory Input RobotTrajectory message
   */
  void robot_trajectory_from_msg(
    robot_trajectory::RobotTrajectory &robot_trajectory,
    const moveit_msgs::msg::RobotTrajectory &trajectory);
  
  /**
   * @brief Plan a trajectory to a target pose
   * 
   * @param request Contains target pose as a transform
   * @param response Contains success flag
   */
  void plan_to_pose_callback(const std::shared_ptr<motion_interfaces::srv::PlanToPose::Request> request,
                             std::shared_ptr<motion_interfaces::srv::PlanToPose::Response> response);
  
  /**
   * @brief Plan a trajectory jogging along a specified axis
   * 
   * @param request Contains axis direction and distance to jog
   * @param response Contains success flag
   */
  void plan_jog_along_axis_callback(const std::shared_ptr<motion_interfaces::srv::PlanJogAlongAxis::Request> request,
                                std::shared_ptr<motion_interfaces::srv::PlanJogAlongAxis::Response> response);
  
  /**
   * @brief Plan a Cartesian path to a specific translation
   * 
   * @param request Contains target translation coordinates
   * @param response Contains success flag
   */
  void plan_to_trans_cartesian_callback(const std::shared_ptr<motion_interfaces::srv::PlanToTransCartesian::Request> request,
                                        std::shared_ptr<motion_interfaces::srv::PlanToTransCartesian::Response> response);
  
  /**
   * @brief Plan a trajectory to specified joint angle targets
   * 
   * @param request Contains joint names and target values
   * @param response Contains success flag
   */
  void plan_to_joint_target_callback(
    const std::shared_ptr<motion_interfaces::srv::PlanToJointTarget::Request> request,
    std::shared_ptr<motion_interfaces::srv::PlanToJointTarget::Response> response);

  /**   * @brief Plan a Cartesian approach to a target pose
   * @param request Contains target pose as a transform
   * @param response Contains success flag
   */
  void plan_to_poses_cart_approach(const std::shared_ptr<motion_interfaces::srv::PlanToPoses::Request> request,
                                  std::shared_ptr<motion_interfaces::srv::PlanToPoses::Response> response);

  /**
   * @brief Execute a previously stored motion plan
   * 
   * @param request Contains sync_execute flag for synchronous/asynchronous execution
   * @param response Contains success flag
   */
  void execute_callback(const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Request> request,
                                    const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Response> response);
  
  /**
   * @brief Stop the currently executing trajectory
   * 
   * @param request Empty request
   * @param response Contains success flag
   */
  void stop_execution_callback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                               const std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  
};

#endif // MOTION_PLANNING_HPP