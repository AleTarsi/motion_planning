#include "motion_planner/ompl_planner.hpp"
#include "motion_planner/utils/common.hpp"

#include "motion_planner/base_moveit_planner.hpp"

// #include <moveit_msgs/msg/motion_plan_request.hpp>
// #include <moveit_msgs/msg/constraints.hpp>
// #include <moveit_msgs/msg/position_constraint.hpp>
// #include <moveit_msgs/msg/orientation_constraint.hpp>
// #include <shape_msgs/msg/solid_primitive.hpp>
#include <moveit/utils/moveit_error_code.h>
#include <cmath>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("ompl_planner");
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

/**
 * @brief Constructor for the motion planning node
 * 
 * Creates all service endpoints for motion planning operations
 */
OMPL_Planner::OMPL_Planner(const rclcpp::NodeOptions &options) 
      : Node("ompl_planner", options) 
  { 
  // Create service for planning to a specific pose
  plan_to_pose_service_ = this->create_service<motion_interfaces::srv::PlanToPose>(
    "/motion_planning/ompl/plan_to_pose",
    std::bind(&OMPL_Planner::plan_to_pose_callback, this, std::placeholders::_1, std::placeholders::_2));
    
  // Create service for jogging along a specified axis
  plan_jog_along_axis_service_ = this->create_service<motion_interfaces::srv::PlanJogAlongAxis>(
    "/motion_planning/ompl/plan_jog_along_axis",
    std::bind(&OMPL_Planner::plan_jog_along_axis_callback, this, std::placeholders::_1, std::placeholders::_2));

  // Create service for Cartesian translation planning
  plan_to_trans_cartesian_service_ = this->create_service<motion_interfaces::srv::PlanToTransCartesian>(
    "/motion_planning/ompl/plan_to_trans_cartesian",
    std::bind(&OMPL_Planner::plan_to_trans_cartesian_callback, this, std::placeholders::_1, std::placeholders::_2));
  
  // Create service for planning to joint targets
  plan_to_joint_target_service_ = this->create_service<motion_interfaces::srv::PlanToJointTarget>(
    "/motion_planning/ompl/plan_to_joint_target",
    std::bind(&OMPL_Planner::plan_to_joint_target_callback, this, std::placeholders::_1, std::placeholders::_2));

  // Create service for Cartesian approach planning
  plan_to_poses_cart_approach_service_ = this->create_service<motion_interfaces::srv::PlanToPoses>(
    "/motion_planning/ompl/plan_to_poses_cart_approach",
    std::bind(&OMPL_Planner::plan_to_poses_cart_approach, this, std::placeholders::_1, std::placeholders::_2));

  // Create service for executing stored motion plans
  execute_service_ = this->create_service<motion_interfaces::srv::ExecuteTraj>(
    "/motion_planning/ompl/execute",
    std::bind(&OMPL_Planner::execute_callback, this, std::placeholders::_1, std::placeholders::_2));

  // Create service for stopping ongoing motion execution
  stop_service_ = this->create_service<std_srvs::srv::Trigger>(
    "/motion_planning/ompl/stop_execution", 
    std::bind(&OMPL_Planner::stop_execution_callback, this, std::placeholders::_1, std::placeholders::_2));
  
  tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

  RCLCPP_INFO(LOGGER, "Motion Planner initialized.");
}

/**
 * @brief Initialize the motion planning node
 * 
 * Loads parameters, sets up the MoveIt interface with appropriate settings
 */
void OMPL_Planner::init(std::shared_ptr<BaseMoveItPlanner> main_planner) {

  move_group_interface_ = main_planner->get_move_group_interface();
  moveit_visual_tools_ = main_planner->get_moveit_visual_tools();
  planning_scene_monitor_ = main_planner->get_planning_scene_monitor();
  config_params_ = main_planner->get_config_params();

  // Configure motion planning parameters
  robot_model_ = move_group_interface_->getRobotModel();
  RCLCPP_INFO_STREAM(LOGGER, motion_planner::utils::make_it_cool("Ready to take target goals.", "green"));
}

void OMPL_Planner::drawTrajectoryToolPath(
    const std::vector<moveit_msgs::msg::RobotTrajectory> &trajectories,
    const moveit::core::LinkModel *ee_parent_link)
{
  auto jmg = move_group_interface_->getRobotModel()->getJointModelGroup(config_params_.PLANNING_GROUP);
  for (const auto &trajectory : trajectories)
  {
    moveit_visual_tools_->publishTrajectoryLine(trajectory, ee_parent_link, jmg);
  }
  moveit_visual_tools_->trigger();
}

geometry_msgs::msg::Pose OMPL_Planner::get_current_pose()
{
  planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
  Eigen::Isometry3d ee_transform = scene->getCurrentState().getGlobalLinkTransform(
    move_group_interface_->getEndEffectorLink());
  geometry_msgs::msg::Pose current_pose = tf2::toMsg(ee_transform);
  geometry_msgs::msg::Pose target_pose = current_pose;
  return current_pose;
}

void OMPL_Planner::robot_trajectory_from_msg(
    robot_trajectory::RobotTrajectory &robot_trajectory,
    const moveit_msgs::msg::RobotTrajectory &trajectory)
{
  std::shared_ptr<moveit::core::RobotState> robot_state =
    std::make_shared<moveit::core::RobotState>(
      planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getCurrentState()
    );
  robot_trajectory.setRobotTrajectoryMsg(*robot_state, trajectory);
}

/**
 * @brief Service callback for planning to a target pose
 * 
 * @param request Contains target pose as a transform
 * @param response Contains success flag
 */
void OMPL_Planner::plan_to_pose_callback(
  const std::shared_ptr<motion_interfaces::srv::PlanToPose::Request> request,
  std::shared_ptr<motion_interfaces::srv::PlanToPose::Response> response
) {

  RCLCPP_INFO(this->get_logger(), "Received request to plan to pose.");

  move_group_interface_->setPlanningPipelineId("ompl");
  move_group_interface_->setPlannerId("RRTkConfigDefault");

  moveit_visual_tools_->deleteAllMarkers(); // Clear previously defined markers
  moveit_visual_tools_->trigger();
  tf_broadcaster_->sendTransform(request->tf_stamped);
  move_group_interface_->clearPoseTargets();
  move_group_interface_->setStartStateToCurrentState();
  move_group_interface_->setPoseReferenceFrame(request->tf_stamped.header.frame_id);

  geometry_msgs::msg::Pose target_pose;
  target_pose = motion_planner::utils::tf_stamped_to_pose_msg(request->tf_stamped);

  RCLCPP_INFO(LOGGER, "Target pose:");
  RCLCPP_INFO(LOGGER, "Position: [x: %f, y: %f, z: %f]", target_pose.position.x, target_pose.position.y, target_pose.position.z);
  RCLCPP_INFO(LOGGER, "Orientation: [x: %f, y: %f, z: %f, w: %f]", 
    target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
  RCLCPP_INFO(LOGGER, "Reference frame: %s", request->tf_stamped.header.frame_id.c_str());

  move_group_interface_->setPoseTarget(target_pose);
  MoveGroupInterface::Plan plan;
  moveit::core::MoveItErrorCode error_code = move_group_interface_->plan(plan);
  
  bool success = (error_code == moveit::core::MoveItErrorCode::SUCCESS);
  if (success) {
    stored_plan_ = plan;
    this->drawTrajectoryToolPath(std::vector<moveit_msgs::msg::RobotTrajectory>{plan.trajectory_}, robot_model_->getLinkModel(move_group_interface_->getEndEffectorLink()));
    response->success = true;
    RCLCPP_INFO(LOGGER, "Plan to pose succeeded");
  } else {
    RCLCPP_ERROR(LOGGER, "Plan to pose failed with error code: %d", error_code.val);
    response->success = false;
  }
}

/**
 * @brief Service callback for jogging along a specified axis
 * 
 * @param request Contains axis direction and distance
 * @param response Contains success flag
 */
void OMPL_Planner::plan_jog_along_axis_callback(
  const std::shared_ptr<motion_interfaces::srv::PlanJogAlongAxis::Request> request,
  std::shared_ptr<motion_interfaces::srv::PlanJogAlongAxis::Response> response
) {
  RCLCPP_INFO(this->get_logger(), "Received request to jog along axis.");

  move_group_interface_->setPlanningPipelineId("ompl");
  move_group_interface_->setPlannerId("RRTkConfigDefault");

  moveit_visual_tools_->deleteAllMarkers(); // Clear previously defined markers
  moveit_visual_tools_->trigger();
  move_group_interface_->clearPoseTargets();
  move_group_interface_->setStartStateToCurrentState();
  move_group_interface_->setPoseReferenceFrame(config_params_.BASE_FRAME);

  // Get current pose from planning scene monitor in a thread-safe manner
  geometry_msgs::msg::Pose current_pose = this->get_current_pose();
  geometry_msgs::msg::Pose target_pose = current_pose;

  // Calculate the target position by adding the displacement along the specified axis
  target_pose.position.x += request->axis[0] * request->distance;
  target_pose.position.y += request->axis[1] * request->distance;
  target_pose.position.z += request->axis[2] * request->distance;

  RCLCPP_INFO(LOGGER, "Current position: [x: %f, y: %f, z: %f]", 
              current_pose.position.x, current_pose.position.y, current_pose.position.z);
  RCLCPP_INFO(LOGGER, "Computed target position: [x: %f, y: %f, z: %f]", 
              target_pose.position.x, target_pose.position.y, target_pose.position.z);
  RCLCPP_INFO(LOGGER, "Planning along axis: [x: %f, y: %f, z: %f]", 
              request->axis[0], request->axis[1], request->axis[2]);
  RCLCPP_INFO(LOGGER, "Distance: %f", request->distance);
  RCLCPP_INFO(LOGGER, "Target position: [x: %f, y: %f, z: %f]", 
              target_pose.position.x, target_pose.position.y, target_pose.position.z);
  RCLCPP_INFO(LOGGER, "Collision enabled: %s", request->disable_collision ? "false" : "true");

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double jump_threshold = 0.0;  // Disable jump threshold checking
  const double eef_step = 0.01;       // 1cm resolution for Cartesian path

  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(target_pose);
  
  double fraction = move_group_interface_->computeCartesianPath(
    waypoints, eef_step, jump_threshold, trajectory, !request->disable_collision);
  RCLCPP_INFO(LOGGER, "Cartesian path computed with fraction: %.2f", fraction);

  robot_trajectory::RobotTrajectory temp_rt(robot_model_, config_params_.PLANNING_GROUP);
  this->robot_trajectory_from_msg(temp_rt, trajectory);

  iptp.computeTimeStamps(temp_rt, 
                        request->speed_scaling_factor*config_params_.VELOCITY_SCALING_FACTOR, 
                        request->speed_scaling_factor*config_params_.ACCELERATION_SCALING_FACTOR);
                          
  temp_rt.getRobotTrajectoryMsg(trajectory);

  if (fraction > 0.7) {
    stored_plan_.trajectory_ = trajectory;
    this->drawTrajectoryToolPath(std::vector<moveit_msgs::msg::RobotTrajectory>{trajectory}, robot_model_->getLinkModel(move_group_interface_->getEndEffectorLink()));
    response->success = true;
    RCLCPP_INFO(LOGGER, "Cartesian path computed successfully (%.2f%% achieved)", fraction * 100.0);

  } else {
    RCLCPP_ERROR(LOGGER, "Failed to compute Cartesian path (%.2f%% achieved)", fraction * 100.0);
    response->success = false;
  }
}

/**
 * @brief Service callback for planning a Cartesian path to a specific translation
 * 
 * @param request Contains target translation coordinates
 * @param response Contains success flag
 */
void OMPL_Planner::plan_to_trans_cartesian_callback(
  const std::shared_ptr<motion_interfaces::srv::PlanToTransCartesian::Request> request,
  std::shared_ptr<motion_interfaces::srv::PlanToTransCartesian::Response> response
) {
  RCLCPP_INFO(this->get_logger(), "Received request to plan to Cartesian translation.");

  move_group_interface_->setPlanningPipelineId("ompl");
  move_group_interface_->setPlannerId("RRTkConfigDefault");

  moveit_visual_tools_->deleteAllMarkers(); // Clear previously defined markers
  moveit_visual_tools_->trigger();

  move_group_interface_->clearPoseTargets();
  move_group_interface_->setStartStateToCurrentState();
  move_group_interface_->setPoseReferenceFrame(request->tf_stamped.header.frame_id);

  tf_broadcaster_->sendTransform(request->tf_stamped);

  // Get current pose from planning scene monitor in a thread-safe manner
  geometry_msgs::msg::Pose current_pose = this->get_current_pose();
  geometry_msgs::msg::Pose target_pose = current_pose;
  
  target_pose.position.x = request->tf_stamped.transform.translation.x;
  target_pose.position.y = request->tf_stamped.transform.translation.y;
  target_pose.position.z = request->tf_stamped.transform.translation.z;

  RCLCPP_INFO(LOGGER, "Planning to translation:");
  RCLCPP_INFO(LOGGER, "Translation: [x: %f, y: %f, z: %f]", 
              target_pose.position.x, target_pose.position.y, target_pose.position.z);
  RCLCPP_INFO(LOGGER, "Collision enabled: %s", request->disable_collision ? "false" : "true");
  RCLCPP_INFO(LOGGER, "Reference frame: %s", request->tf_stamped.header.frame_id.c_str());

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double jump_threshold = 0.0;  // Disable jump threshold checking
  const double eef_step = 0.01;       // 1cm resolution for Cartesian path

  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(target_pose);
  double fraction = move_group_interface_->computeCartesianPath(
    waypoints, eef_step, jump_threshold, trajectory, !request->disable_collision);
  RCLCPP_INFO(LOGGER, "Cartesian path computed with fraction: %.2f", fraction);

  robot_trajectory::RobotTrajectory temp_rt(robot_model_, config_params_.PLANNING_GROUP);
  this->robot_trajectory_from_msg(temp_rt, trajectory);

  iptp.computeTimeStamps(temp_rt, 0.5*config_params_.VELOCITY_SCALING_FACTOR, 0.5*config_params_.ACCELERATION_SCALING_FACTOR);
  temp_rt.getRobotTrajectoryMsg(trajectory);
  // Check if planning succeeded (requiring at least 99% of the path to be valid)
  if (fraction > request->success_ratio) {
    stored_plan_.trajectory_ = trajectory;
    response->success = true;
    RCLCPP_INFO(LOGGER, "Cartesian path computed successfully (%.2f%% achieved)", fraction * 100.0);
  } else {
    RCLCPP_ERROR(LOGGER, "Failed to compute Cartesian path (%.2f%% achieved)", fraction * 100.0);
    response->success = false;
  }
}

/**
 * @brief Service callback for planning to specified joint angle targets
 * 
 * @param request Contains joint names and target values
 * @param response Contains success flag
 */
void OMPL_Planner::plan_to_joint_target_callback(
  const std::shared_ptr<motion_interfaces::srv::PlanToJointTarget::Request> request,
  std::shared_ptr<motion_interfaces::srv::PlanToJointTarget::Response> response
) {
  // Clear any previous targets
  RCLCPP_INFO(this->get_logger(), "Received request to plan to joint targets.");

  move_group_interface_->setPlanningPipelineId("ompl");
  move_group_interface_->setPlannerId("RRTkConfigDefault");
  
  moveit_visual_tools_->deleteAllMarkers(); // Clear previously defined markers
  moveit_visual_tools_->trigger();

  move_group_interface_->clearPoseTargets();
  move_group_interface_->setStartStateToCurrentState();

  // Create a map from joint names to target values
  std::map<std::string, double> joint_targets;
  for (size_t i = 0; i < request->joint_names.size(); ++i) {
    joint_targets[request->joint_names[i]] = request->joint_values[i];
    RCLCPP_INFO(LOGGER, "Setting joint target: %s = %f", 
                request->joint_names[i].c_str(), request->joint_values[i]);
  }

  move_group_interface_->setJointValueTarget(joint_targets);

  MoveGroupInterface::Plan plan;
  moveit::core::MoveItErrorCode error_code = move_group_interface_->plan(plan);

  bool success = (error_code == moveit::core::MoveItErrorCode::SUCCESS);
  if (success) {
    stored_plan_ = plan;
    this->drawTrajectoryToolPath(std::vector<moveit_msgs::msg::RobotTrajectory>{plan.trajectory_}, robot_model_->getLinkModel(move_group_interface_->getEndEffectorLink()));
    response->success = true;
    RCLCPP_INFO(LOGGER, "Plan to joint targets succeeded");
    
  } else {
    RCLCPP_ERROR(LOGGER, "Plan to joint targets failed with error code: %d", error_code.val);
    response->success = false;
  }
}

void OMPL_Planner::plan_to_poses_cart_approach(
  const std::shared_ptr<motion_interfaces::srv::PlanToPoses::Request> request,
  std::shared_ptr<motion_interfaces::srv::PlanToPoses::Response> response
){

  /**
   * @brief Service callback for planning to multiple target poses with Cartesian approach
   * @param request Contains array of target poses
   * @param response Contains success flag
   */

  RCLCPP_INFO(LOGGER, "Received request to plan to multiple poses: %zu poses", request->tfs_stamped.size());

  move_group_interface_->setPlanningPipelineId("ompl");
  move_group_interface_->setPlannerId("RRTkConfigDefault");

  moveit_visual_tools_->deleteAllMarkers(); // Clear previously defined markers
  moveit_visual_tools_->trigger();
  
  move_group_interface_->clearPoseTargets();
  move_group_interface_->setStartStateToCurrentState();
  move_group_interface_->setPoseReferenceFrame(request->tfs_stamped[0].header.frame_id);
  
  for (const auto& tf_stamped : request->tfs_stamped) {
    tf_broadcaster_->sendTransform(tf_stamped);

    Eigen::Vector3d grasp_pos(
      tf_stamped.transform.translation.x,
      tf_stamped.transform.translation.y,
      tf_stamped.transform.translation.z
    );

    Eigen::Quaterniond grasp_quat(
      tf_stamped.transform.rotation.w,
      tf_stamped.transform.rotation.x,
      tf_stamped.transform.rotation.y,
      tf_stamped.transform.rotation.z
    );

    Eigen::Vector3d pregrasp_offset(0.0, 0.0, -0.07);
    // Eigen::Vector3d pregrasp_offset(-0.07, 0.0, 0.0);
    Eigen::Vector3d grasp_offset_orient = grasp_quat * pregrasp_offset;
    Eigen::Vector3d pregrasp_pos = grasp_pos + grasp_offset_orient;
    
    geometry_msgs::msg::PoseStamped pregrasp_pose;
    pregrasp_pose.header = tf_stamped.header;
    
    pregrasp_pose.pose.position.x = pregrasp_pos.x();
    pregrasp_pose.pose.position.y = pregrasp_pos.y();
    pregrasp_pose.pose.position.z = pregrasp_pos.z();
    pregrasp_pose.pose.orientation = tf_stamped.transform.rotation; 

    RCLCPP_INFO(LOGGER, "Computed pregrasp pose at [x: %f, y: %f, z: %f]", 
                pregrasp_pose.pose.position.x, pregrasp_pose.pose.position.y, pregrasp_pose.pose.position.z);
    move_group_interface_->setPoseTarget(pregrasp_pose);

    MoveGroupInterface::Plan pregrasp_plan;
    moveit::core::MoveItErrorCode error_code = move_group_interface_->plan(pregrasp_plan);

    bool success = (error_code == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) {
      RCLCPP_INFO(LOGGER, "Plan to pregrasp pose succeeded");

      // Extract the end state from the pregrasp plan trajectory
      moveit::core::RobotState pose_end_state(robot_model_);
      pose_end_state.setJointGroupPositions(
        config_params_.PLANNING_GROUP, pregrasp_plan.trajectory_.joint_trajectory.points.back().positions);
      move_group_interface_->setStartState(pose_end_state);

      geometry_msgs::msg::Pose grasp_pose;
      grasp_pose.position.x = tf_stamped.transform.translation.x;
      grasp_pose.position.y = tf_stamped.transform.translation.y;
      grasp_pose.position.z = tf_stamped.transform.translation.z;
      grasp_pose.orientation = tf_stamped.transform.rotation;

      // Compute Cartesian path from pregrasp to grasp pose
      std::vector<geometry_msgs::msg::Pose> waypoints;
      waypoints.push_back(grasp_pose);
    
      moveit_msgs::msg::RobotTrajectory cart_trajectory;
      const double eef_step = 0.005; 
      const double jump_threshold = 0.0; 
      double fraction = move_group_interface_->computeCartesianPath(
        waypoints, eef_step, jump_threshold, cart_trajectory, false);

      if (fraction > 0.95) {
        RCLCPP_INFO(LOGGER, "Cartesian path to final grasp pose succeeded (%.2f%% achieved)", fraction * 100.0);

        robot_trajectory::RobotTrajectory temp_rt(robot_model_, config_params_.PLANNING_GROUP);
        temp_rt.setRobotTrajectoryMsg(pose_end_state, cart_trajectory);
        
        iptp.computeTimeStamps(temp_rt, 0.5*config_params_.VELOCITY_SCALING_FACTOR, 0.5*config_params_.ACCELERATION_SCALING_FACTOR);
        temp_rt.getRobotTrajectoryMsg(cart_trajectory);

        // Combine pregrasp plan and Cartesian trajectory
        MoveGroupInterface::Plan combined_plan;
        
        combined_plan.start_state_ = pregrasp_plan.start_state_;
        combined_plan.trajectory_ = pregrasp_plan.trajectory_;
        
        robot_trajectory::RobotTrajectory pregrasp_rt(robot_model_, config_params_.PLANNING_GROUP);
        moveit::core::RobotState pose_end_state(robot_model_);
        pose_end_state.setJointGroupPositions(
          config_params_.PLANNING_GROUP, combined_plan.trajectory_.joint_trajectory.points.back().positions);
        pregrasp_rt.setRobotTrajectoryMsg(pose_end_state, combined_plan.trajectory_);
        
        robot_trajectory::RobotTrajectory cart_rt(robot_model_, config_params_.PLANNING_GROUP);
        cart_rt.setRobotTrajectoryMsg(pose_end_state, cart_trajectory);

        pregrasp_rt.append(cart_rt, 0.01);  // 0.01 seconds time between trajectories
        pregrasp_rt.getRobotTrajectoryMsg(combined_plan.trajectory_);
        
        stored_plan_ = combined_plan;
        this->drawTrajectoryToolPath(std::vector<moveit_msgs::msg::RobotTrajectory>{combined_plan.trajectory_}, robot_model_->getLinkModel(move_group_interface_->getEndEffectorLink()));
        response->success = true;
        response->trajectories = std::vector<moveit_msgs::msg::RobotTrajectory>{pregrasp_plan.trajectory_, cart_trajectory};
        return;
      }
     else {
      RCLCPP_ERROR(LOGGER, "Failed to compute Cartesian path (%.2f%% achieved)", fraction * 100.0);
      }
    }
  }

  RCLCPP_INFO(LOGGER, "No valid Cartesian path found for any pose");
  move_group_interface_->setStartStateToCurrentState();
}

/**
 * @brief Service callback for executing a stored plan
 * 
 * @param request Contains sync_execute flag
 * @param response Contains success flag
 */
void OMPL_Planner::execute_callback(
  const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Request> request,
  const std::shared_ptr<motion_interfaces::srv::ExecuteTraj::Response> response
) {
  moveit::core::MoveItErrorCode moveit_error_code;
  moveit_error_code.val = 0; // Initialize
  response->return_code = moveit::core::error_code_to_string(moveit_error_code); 
  
  // Check if there is a valid stored plan
  if(!request->trajectories.empty()) {
    stored_plan_.trajectory_ = request->trajectories[0];
  }

  if (!stored_plan_.trajectory_.joint_trajectory.points.empty()) {
    RCLCPP_INFO(LOGGER, "Executing the stored plan");
    bool sync_execute = true;
    // Execute synchronously or asynchronously based on request
    if (sync_execute) {
      // Synchronous execution - blocks until the motion is complete
      moveit_error_code = move_group_interface_->execute(stored_plan_);
      RCLCPP_INFO(LOGGER, "Sync execution completed with error code: %d", moveit_error_code);
    } else {
      // Asynchronous execution - returns immediately
      moveit_error_code = move_group_interface_->asyncExecute(stored_plan_);
      RCLCPP_INFO(LOGGER, "Async execution started");
    }
    
    // Clear the stored plan after execution
    stored_plan_ = MoveGroupInterface::Plan();
    response->success = true;
    response->return_code = moveit::core::error_code_to_string(moveit_error_code);
  } else {
    // No valid plan to execute
    RCLCPP_WARN(LOGGER, "Stored plan is empty, cannot execute");
    response->success = false;
    response->return_code = "No valid plan to execute";
  }
}

/**
 * @brief Service callback for stopping execution
 * 
 * @param request Empty trigger request
 * @param response Contains success flag
 */
void OMPL_Planner::stop_execution_callback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  const std::shared_ptr<std_srvs::srv::Trigger::Response> response
) {
  // Stop any ongoing trajectory execution
  move_group_interface_->stop();
  RCLCPP_INFO(LOGGER, "Execution stopped");
  response->success = true;
}
