// Project-Specific Headers
#include "motion_planner/crisp_planner.hpp"
#include "motion_planner/utils/common.hpp"

// MoveIt robot state (moveit::core::RobotState)
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/conversions.h>

#include <controller_manager_msgs/msg/controller_state.hpp>


// ROS, MoveIt, and Library Headers
#include "moveit/kinematic_constraints/utils.h"
#include "chrono"


// Sources:
// https://moveit.picknik.ai/main/doc/how_to_guides/pilz_industrial_motion_planner/pilz_industrial_motion_planner.html
// https://github.com/moveit/moveit2_tutorials/blob/main/doc/how_to_guides/pilz_industrial_motion_planner/src/pilz_sequence.cpp
// https://github.com/moveit/moveit2_tutorials/blob/main/doc/how_to_guides/pilz_industrial_motion_planner/src/pilz_move_group.cpp

using namespace std::chrono_literals;

static const rclcpp::Logger LOGGER = rclcpp::get_logger("crisp_planner");

CrispPlanner::CrispPlanner(const rclcpp::NodeOptions &options)
    : Node("crisp_planner", options)
{

  enabled_ = this->get_parameter_or("use_crisp", false);
  if (!enabled_)
  {
    RCLCPP_INFO_STREAM(LOGGER, "CRISP disabled (use_crisp is false): /motion_planning/crisp/execute is not offered.");
    return;
  }

  RCLCPP_INFO_STREAM(LOGGER, "Crisp Controller Created!");
  
  cb_grp = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cb_grp_pose_sub = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // Create the Traj Execution service
  crisp_execute_service_ = create_service<motion_interfaces::srv::ExecuteTraj>(
    "/motion_planning/crisp/execute",
    std::bind(
        &CrispPlanner::execute_service_callback, this, std::placeholders::_1,
        std::placeholders::_2), rmw_qos_profile_services_default, cb_grp);
  
  crisp_pose_target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/target_pose", 10);

  crisp_wrench_target_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>(
      "/target_wrench", 10);

  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = cb_grp_pose_sub;

  current_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/current_pose",1,
      std::bind(&CrispPlanner::current_pose_callback, this, std::placeholders::_1), sub_options);
  
  // Define controller manager clients
  list_controllers_client_ =
      create_client<ListControllers>(
          "/controller_manager/list_controllers");

  switch_controller_client_ =
      create_client<SwitchController>(
          "/controller_manager/switch_controller");
  
  // Do not block the process: the controller manager may start later, or not at all.
  // Each request times out on its own if it is still missing (see get_controller_states).
  if (!list_controllers_client_->wait_for_service(5s) or
      !switch_controller_client_->wait_for_service(1s))
  {
    RCLCPP_WARN_STREAM(LOGGER, "Controller manager services not available yet: "
                               "/motion_planning/crisp/execute will fail until they are.");
  }

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  RCLCPP_INFO(LOGGER, "Ready to receive target poses");
}

void CrispPlanner::init(std::shared_ptr<BaseMoveItPlanner> main_planner)
{
  if (!enabled_)
    return;

  move_group_interface_ = main_planner->get_move_group_interface();
  moveit_visual_tools_ = main_planner->get_moveit_visual_tools();
  kinematic_model = main_planner->get_kinematic_model();
  config_params_ = main_planner->get_config_params();

  ee_link = kinematic_model->getLinkModel(config_params_.END_EFFECTOR_LINK);
  arm_jmg = kinematic_model->getJointModelGroup(config_params_.PLANNING_GROUP);

  params_listener_ = std::make_shared<crisp_planner::ParamListener>(shared_from_this());
  params_listener_->refresh_dynamic_parameters();
  params_ = params_listener_->get_params();

  RCLCPP_INFO_STREAM(LOGGER, motion_planner::utils::make_it_cool("Ready to execute target traj.", "green"));
}

void CrispPlanner::current_pose_callback(
    const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg)
{
    current_pose_ = *msg;

    if (params_.verbose)
      RCLCPP_INFO_STREAM_THROTTLE(LOGGER, *get_clock(), 100,
                                  "Received current pose: "
                                  << current_pose_.pose.position.x << ", "
                                  << current_pose_.pose.position.y << ", "
                                  << current_pose_.pose.position.z);
}

std::string CrispPlanner::get_controller_states(const std::vector<std::string>& controller_name)
{

  auto list_controllers_request = std::make_shared<ListControllers::Request>();
  auto result = list_controllers_client_->async_send_request(list_controllers_request);

  std::future_status status;
  auto start_t = this->now();

  auto timeout = rclcpp::Duration::from_seconds(params_.controller_timeout);

  do {
    status = result.wait_for(0.1s);

    if (this->now() - start_t > timeout) {
      RCLCPP_WARN_STREAM(
        this->get_logger(),
        "Timeout while waiting for " << list_controllers_client_->get_service_name() <<
          " result");
      return "timeout";
    }
  } while(status != std::future_status::ready);

  const auto& result_get = result.get();

  for (unsigned int i = 0; i < controller_name.size(); ++i) {
    auto target_controller_name = controller_name[i];
    
    // print type of controller
    //find the target controller in the list using find_if
    auto controller_it = std::find_if(
        result_get->controller.begin(),
        result_get->controller.end(),
        [&target_controller_name](const controller_manager_msgs::msg::ControllerState& controller)
        {
          return controller.name == target_controller_name;
        });
    if (controller_it != result_get->controller.end()) {
      if (controller_it->state != "active") {
        RCLCPP_INFO_STREAM(LOGGER, "Controller " << target_controller_name << " is not active.");
        return "not_active";
      }
    }else {
      RCLCPP_WARN_STREAM(LOGGER, "Controller " << target_controller_name << " not found.");
      return "not_found";
    }
  }
  RCLCPP_INFO_STREAM(LOGGER, "All controllers are active.");
  return "active";
}

bool CrispPlanner::switch_controllers(
    const std::vector<std::string>& start_controllers,
    const std::vector<std::string>& stop_controllers)
{
  auto switch_controller_request = std::make_shared<SwitchController::Request>();
  switch_controller_request->activate_controllers = start_controllers;
  switch_controller_request->deactivate_controllers = stop_controllers;
  switch_controller_request->strictness = SwitchController::Request::STRICT;
  switch_controller_request->activate_asap = false;
  switch_controller_request->timeout = rclcpp::Duration::from_seconds(params_.controller_timeout);

  auto result = switch_controller_client_->async_send_request(switch_controller_request);

  RCLCPP_INFO_STREAM(LOGGER, "Switching controller states...");

  std::future_status status;
  auto start_t = this->now();
  auto timeout = rclcpp::Duration::from_seconds(params_.controller_timeout);

  do {
    status = result.wait_for(0.1s);
    if (this->now() - start_t > timeout) {
      RCLCPP_WARN_STREAM(
        this->get_logger(),
        "Timeout while waiting for " << switch_controller_client_->get_service_name() <<
          " result");
      return false;
    }
  } while(status != std::future_status::ready);

  auto response = result.get();
  if (!response->ok)
    RCLCPP_WARN_STREAM(this->get_logger(), "Failed to switch controllers.");

  return response->ok;
}

geometry_msgs::msg::PoseStamped CrispPlanner::get_target_pose(
    const trajectory_msgs::msg::JointTrajectoryPoint& point,
    const std::vector<std::string>& joint_names,
    moveit::core::RobotState& robot_state,
    const rclcpp::Time& current_time)
{
  robot_state.setVariablePositions(joint_names, point.positions);
  robot_state.update();
  Eigen::Isometry3d traj_pose = robot_state.getGlobalLinkTransform(config_params_.END_EFFECTOR_LINK);

  geometry_msgs::msg::PoseStamped target_pose_msg;
  target_pose_msg.header.frame_id = config_params_.BASE_FRAME;
  target_pose_msg.header.stamp = current_time;
  target_pose_msg.pose = motion_planner::utils::eigenToPoseMsg(traj_pose);

  return target_pose_msg;
}

bool CrispPlanner::check_target_pose(
    const geometry_msgs::msg::PoseStamped& target_pose,
    const rclcpp::Time& current_time)
  {

    Eigen::Isometry3d eig_target_pose = 
        motion_planner::utils::poseMsgToEigen(target_pose.pose);

    Eigen::Isometry3d eig_current_pose = 
        motion_planner::utils::poseMsgToEigen(current_pose_.pose);

    auto trans_diff = 
        (eig_target_pose.translation() - eig_current_pose.translation()).norm();
        
    auto rot_diff =
        Eigen::Quaterniond(eig_target_pose.rotation())
            .angularDistance(Eigen::Quaterniond(eig_current_pose.rotation()));

    // Check if current pose is up to date
    auto time_diff = this->now() - current_pose_.header.stamp;
    auto max_time_diff = rclcpp::Duration::from_seconds(params_.timestamp_thresh);

    // Check if target pose has timeout
    auto target_time_diff = this->now() - current_time;
    auto max_target_time_diff = rclcpp::Duration::from_seconds(params_.controller_timeout);

    if ((trans_diff <= params_.translation_thresh) &&                   // check  translation threshold
        (rot_diff <= params_.rotation_thresh)  &&                       // check rotation threshold
        (time_diff <= max_time_diff) &&                                 // check message timestamp  
        (target_time_diff <= max_target_time_diff) &&                   // check target pose timeout
        (current_pose_.header.frame_id == config_params_.BASE_FRAME))   // check frame id 
          return true;
    else
    {
      RCLCPP_WARN_STREAM(LOGGER, "| trans_diff: " << trans_diff
                              << "| rot_diff: " << rot_diff
                              << "| message_delay: " << time_diff.nanoseconds()
                              << "| target_pose_delay: " << target_time_diff.seconds()
                              << "| frame_id: " << current_pose_.header.frame_id);  
      return false;
    }
}

void CrispPlanner::publish_target_pose_and_wrench(
    geometry_msgs::msg::PoseStamped& target_pose_msg,
    const double z_target_wrench_value)
{ 
  // Update target time
  target_pose_msg.header.stamp = this->now();

  // Publish target wrench
  geometry_msgs::msg::WrenchStamped target_wrench_msg;
  target_wrench_msg.wrench.force.z = -z_target_wrench_value;
  target_wrench_msg.header = target_pose_msg.header;
  crisp_wrench_target_pub_->publish(target_wrench_msg);

  // Publish target pose
  crisp_pose_target_pub_->publish(target_pose_msg);

  if (params_.verbose)
    {
      auto transform_stamped = motion_planner::utils::pose_stamped_to_transform_stamped(target_pose_msg);
      motion_planner::utils::PublishTransformStamped(transform_stamped, tf_broadcaster_.get(), "crisp_goal_frame", config_params_.BASE_FRAME);
      double z_error;
      double z_integral;
      pi_controller_.getErrorState(z_error, z_integral);
      RCLCPP_INFO_STREAM(LOGGER, "target_wrench: " << -z_target_wrench_value 
                              << " | z_error: " << z_error 
                              << " | z_integral: " << z_integral);
    }
}

bool CrispPlanner::target_reached(
    const geometry_msgs::msg::Pose& target_pose,
    const double pose_reached_thresh)
{
  double distance = std::abs(current_pose_.pose.position.z - target_pose.position.z); 

  // Check if the target pose is reached within the threshold or if threshold is negative (disable check)
  if ((distance <= pose_reached_thresh) || (pose_reached_thresh < 0.0))
    return true;
  else
    return false;
}

void CrispPlanner::draw_traj_tool_path(
    const std::vector<moveit_msgs::msg::RobotTrajectory> &trajectories)
{

  motion_planner::utils::draw_traj_tool_path(trajectories,
                                   moveit_visual_tools_, ee_link, arm_jmg);
}

void CrispPlanner::execute_service_callback(
    const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Request> request,
    const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Response> response)
{

  params_listener_->refresh_dynamic_parameters();
  params_ = params_listener_->get_params();

  // Switch controllers before executing the trajectory  
  std::vector<std::string> stop_controllers = {"panda_arm_controller"};
  std::vector<std::string> start_controllers = {"cartesian_impedance_controller", "pose_broadcaster"};

  if (get_controller_states(stop_controllers) == "active" and
      get_controller_states(start_controllers) == "not_active") {
    this->switch_controllers(start_controllers, stop_controllers);
  }
  else{
    response->return_code = "Error! Failed to switch controllers!";
    return;
  }
  if (get_controller_states(stop_controllers) != "not_active" or
      get_controller_states(start_controllers) != "active") {
    response->return_code = "Error! Controllers are not running!";
    return;
  }

  this->draw_traj_tool_path(request->trajectories);

  // Initialize variables
  auto joint_names = request->trajectories.front().joint_trajectory.joint_names;
  moveit::core::RobotState robot_state(move_group_interface_->getRobotModel());
  auto time_previous_point = rclcpp::Duration(0,0);
  
  
  // Setup PI controller
  pi_controller_.reset();
  pi_controller_.setGains(params_.Kp_z_comp, params_.Ki_z_comp);
  pi_controller_.setOutputBound(params_.max_z_wrench);

  int i = 0; 
  auto time_last_update = this->now();
  geometry_msgs::msg::PoseStamped final_target_pose_msg;  
  int64_t final_control_freq = 0;
  for (const auto& traj : request->trajectories)
  {
    for (std::size_t idx = 0; idx < traj.joint_trajectory.points.size(); ++idx)
    {
      auto target_time = this->now();
      const auto& point = traj.joint_trajectory.points[idx];

      geometry_msgs::msg::PoseStamped target_pose_msg = 
            this->get_target_pose(point, joint_names, robot_state, target_time);

      if(!this->check_target_pose(target_pose_msg, target_time))
      {
        rclcpp::sleep_for(std::chrono::nanoseconds(params_.sleep_before_end));
        response->return_code = "Error! Target pose not valid!";
        this->switch_controllers(stop_controllers, start_controllers);
        return;
      }

      // Translational Z-axis error
      double z_error_i = target_pose_msg.pose.position.z - current_pose_.pose.position.z;

      auto current_time = this->now();
      auto elapsed_time = current_time - time_last_update;
      time_last_update = current_time;
      
      // PI controller to compute target wrench in Z direction
      double z_u = pi_controller_.update(z_error_i, elapsed_time.nanoseconds()*1e-9);
      this->publish_target_pose_and_wrench(target_pose_msg, z_u);

      // compute control frequency
      auto time_current_point = rclcpp::Duration(point.time_from_start.sec, point.time_from_start.nanosec);
      auto traj_control_freq = time_current_point - time_previous_point;
      time_previous_point = time_current_point;
      final_target_pose_msg = target_pose_msg;
      final_control_freq = traj_control_freq.nanoseconds();

      rclcpp::sleep_for(std::chrono::nanoseconds(traj_control_freq.nanoseconds()));
    }
  }
  if(params_.pose_reached_thresh > 0.0)
  {
    while(!this->target_reached(final_target_pose_msg.pose, params_.pose_reached_thresh))
    {

      if(!this->check_target_pose(final_target_pose_msg, final_target_pose_msg.header.stamp))
      {
        rclcpp::sleep_for(std::chrono::nanoseconds(params_.sleep_before_end));
        response->return_code = "Error! Could not reach final target pose!";
        this->switch_controllers(stop_controllers, start_controllers);
        return;
      }

      double z_error_i = final_target_pose_msg.pose.position.z - current_pose_.pose.position.z;

      auto current_time = this->now();
      auto elapsed_time = current_time - time_last_update;
      time_last_update = current_time;

      // PI controller to compute target wrench in Z direction
      double z_u = pi_controller_.update(z_error_i, elapsed_time.nanoseconds()*1e-9);
      this->publish_target_pose_and_wrench(final_target_pose_msg, z_u);

      rclcpp::sleep_for(std::chrono::nanoseconds(final_control_freq));
    }    
  } 
  rclcpp::sleep_for(std::chrono::nanoseconds(params_.sleep_before_end));
  response->return_code = "Trajectory executed successfully!";
  this->switch_controllers(stop_controllers, start_controllers);
  return;
}