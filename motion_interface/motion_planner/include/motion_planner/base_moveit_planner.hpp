#ifndef BASE_MOVEIT_PLANNER_HPP
#define BASE_MOVEIT_PLANNER_HPP

// ROS2 includes
#include <rclcpp/rclcpp.hpp>

// Config Params struct
#include "motion_planner/utils/motion_planner_config.hpp"

// MoveIt includes
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_visual_tools/moveit_visual_tools.h>

class BaseMoveItPlanner : public rclcpp::Node {
public:
  /**
   * @brief Constructor for the BaseMoveItPlanner class
   * 
   * Creates service endpoints for various motion planning operations
   */
  explicit BaseMoveItPlanner(
    const rclcpp::NodeOptions &options =
            rclcpp::NodeOptions()
                .allow_undeclared_parameters(true)
                .automatically_declare_parameters_from_overrides(true));
  
  /**
   * @brief Initialize the node with parameters and MoveIt interfaces
   * 
   * Sets up planning parameters and initializes the MoveGroup interface
   */
  void init();
  
  // Return config parameters
  motion_planner_::ConfigParams get_config_params() const
  {
    return config_params_;
  }

  // MoveGroup interface getter
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface>
    get_move_group_interface() const
    {
        return move_group_interface_;
    }
  
  // Planning scene monitor getter
  std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor>
    get_planning_scene_monitor() const
    {
        return planning_scene_monitor_;
    }
  // Moveit Visual Tools getter
  std::shared_ptr<moveit_visual_tools::MoveItVisualTools>
    get_moveit_visual_tools() const
    {
        return moveit_visual_tools_;
    }

  std::shared_ptr<moveit::core::RobotModel> get_kinematic_model() const
    {
        return kinematic_model;
    }

private:

  // Configuration parameters
  motion_planner_::ConfigParams config_params_ = {};

  // MoveIt interfaces
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface_;  ///< MoveIt interface for motion planning
  std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor> planning_scene_monitor_; ///< Planning scene monitor
  std::shared_ptr<moveit_visual_tools::MoveItVisualTools> moveit_visual_tools_;  ///< MoveIt visual tools for RViz visualization
  std::shared_ptr<moveit::core::RobotModel> kinematic_model; ///< Kinematic model of the robot
};

#endif // BASE_MOVEIT_PLANNER_HPP