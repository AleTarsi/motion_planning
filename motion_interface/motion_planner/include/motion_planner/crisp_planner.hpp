#ifndef MOTION_PLANNER_CRISP_PLANNER_HPP
#define MOTION_PLANNER_CRISP_PLANNER_HPP

#include "motion_planner/base_moveit_planner.hpp"
#include "motion_planner/utils/PI_controller.hpp"

// ROS, MoveIt, and Library Headers
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>

// Service interfaces
#include <motion_interfaces/srv/execute_traj.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>

// Parameter Headers generated using generate_parameter_library
#include <motion_planner/crisp_planner_parameters.hpp>

#include <tf2_ros/transform_broadcaster.h>

// -----------------------------------------------------------------------------
// Type Aliases
// -----------------------------------------------------------------------------
using ListControllers = controller_manager_msgs::srv::ListControllers;
using SwitchController = controller_manager_msgs::srv::SwitchController;
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

class CrispPlanner : public rclcpp::Node
{
public:
    explicit CrispPlanner(
        const rclcpp::NodeOptions &options =
            rclcpp::NodeOptions()
                .allow_undeclared_parameters(true)
                .automatically_declare_parameters_from_overrides(true));

    void init(std::shared_ptr<BaseMoveItPlanner> main_planner);
    
    void current_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg);

    std::string get_controller_states(const std::vector<std::string>& controller_names);

    bool switch_controllers(
        const std::vector<std::string>& start_controllers,
        const std::vector<std::string>& stop_controllers);

    bool check_target_pose(
        const geometry_msgs::msg::PoseStamped& target_pose,
        const rclcpp::Time& current_time);

    void execute_service_callback(
        const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Request> request,
        const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Response> response);

    void draw_traj_tool_path(
        const std::vector<moveit_msgs::msg::RobotTrajectory> &trajectories);

    bool target_reached(
        const geometry_msgs::msg::Pose& target_pose,
        const double pose_reached_thresh);

    geometry_msgs::msg::PoseStamped get_target_pose(
        const trajectory_msgs::msg::JointTrajectoryPoint& point,
        const std::vector<std::string>& joint_names,
        moveit::core::RobotState& robot_state,
        const rclcpp::Time& current_time);

    void publish_target_pose_and_wrench(
        geometry_msgs::msg::PoseStamped& target_pose_msg,
        const double z_target_wrench_value);

private:

    motion_planner::PIController pi_controller_;

    // Parameter use_crisp: CRISP needs ros2_control (controller manager). When false the node
    // creates no service, publisher or client, and init() does nothing.
    bool enabled_ = false;
    
    // Configuration parameters
    motion_planner_::ConfigParams config_params_ = {};

    // callback group for controller manager clients
    rclcpp::CallbackGroup::SharedPtr cb_grp;
    rclcpp::CallbackGroup::SharedPtr cb_grp_pose_sub;

    // MoveIt components
    std::shared_ptr<MoveGroupInterface> move_group_interface_;
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> moveit_visual_tools_;

    // ROS interfaces
    rclcpp::Service<motion_interfaces::srv::ExecuteTraj>::SharedPtr crisp_execute_service_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr crisp_pose_target_pub_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr crisp_wrench_target_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_sub_;
    rclcpp::Client<ListControllers>::SharedPtr list_controllers_client_;
    rclcpp::Client<SwitchController>::SharedPtr switch_controller_client_;

    // Kinematic model
    std::shared_ptr<moveit::core::RobotModel> kinematic_model;
    const moveit::core::JointModelGroup *arm_jmg;
    const moveit::core::LinkModel *ee_link;

    // TF broadcaster
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    geometry_msgs::msg::PoseStamped current_pose_;
    
    /** @brief Parameter listener for dynamic parameter updates */
    std::shared_ptr<crisp_planner::ParamListener>
        params_listener_;

    /** @brief Current parameter values */
    crisp_planner::Params params_;
};

#endif // MOTION_PLANNER_CRISP_PLANNER_HPP