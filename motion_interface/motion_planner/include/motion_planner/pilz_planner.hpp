#pragma once

#include "motion_planner/base_moveit_planner.hpp"

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/action/move_group_sequence.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <motion_interfaces/srv/pilz_execute_plan.hpp>
#include <motion_interfaces/srv/pilz_plan_to_poses.hpp>

/**
 * Pose-sequence motions with the Pilz industrial motion planner.
 *
 * Services:
 *   /motion_planning/pilz/plan_to_poses  plan through a list of end-effector poses
 *                                        (optionally execute the result)
 *   /motion_planning/pilz/execute        execute previously planned trajectories
 *
 * Planning goes through move_group's /sequence_move_group action (plan only);
 * execution goes through the MoveGroupInterface shared by BaseMoveItPlanner.
 */
class PilzPlanner : public rclcpp::Node
{
public:
  using Sequence = moveit_msgs::action::MoveGroupSequence;
  using Trajectories = std::vector<moveit_msgs::msg::RobotTrajectory>;

  explicit PilzPlanner(
      const rclcpp::NodeOptions &options =
          rclcpp::NodeOptions()
              .allow_undeclared_parameters(true)
              .automatically_declare_parameters_from_overrides(true));

  /// Takes the shared MoveIt objects and connects to /sequence_move_group.
  void init(std::shared_ptr<BaseMoveItPlanner> base);

private:
  using PlanSrv = motion_interfaces::srv::PilzPlanToPoses;
  using ExecuteSrv = motion_interfaces::srv::PilzExecutePlan;

  /// What a planning or execution attempt produced.
  struct Outcome
  {
    std::string code = "ERROR!";
    Trajectories trajectories;
    bool ok() const { return code == "SUCCESS"; }
  };

  void on_plan_request(const std::shared_ptr<PlanSrv::Request> request,
                       std::shared_ptr<PlanSrv::Response> response);
  void on_execute_request(const std::shared_ptr<ExecuteSrv::Request> request,
                          std::shared_ptr<ExecuteSrv::Response> response);

  Sequence::Goal sequence_goal(const std::vector<geometry_msgs::msg::PoseStamped> &targets,
                               const moveit_msgs::msg::RobotState &start_state,
                               const std::string &planner_id) const;
  Outcome request_plan(const Sequence::Goal &goal);
  std::string run(Trajectories trajectories);

  void clear_markers();
  void caption(const std::string &text);

  motion_planner_::ConfigParams settings_{};
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::shared_ptr<moveit_visual_tools::MoveItVisualTools> visual_tools_;
  const moveit::core::JointModelGroup *arm_group_ = nullptr;
  const moveit::core::LinkModel *tool_link_ = nullptr;

  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp_action::Client<Sequence>::SharedPtr sequence_client_;
  rclcpp::Service<PlanSrv>::SharedPtr plan_srv_;
  rclcpp::Service<ExecuteSrv>::SharedPtr execute_srv_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_out_;

  bool show_goal_ = true;  ///< publish the last target as a TF frame and RViz captions
};
