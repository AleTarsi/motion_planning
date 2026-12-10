#ifndef MOTION_PLANNER_UTILS_COMMON_HPP
#define MOTION_PLANNER_UTILS_COMMON_HPP

// Small helpers used by the motion planners (paths, logging, Eigen <-> ROS
// conversions, TF publishing and trajectory drawing in RViz).

#include <cstdint>
#include <cstdlib>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace motion_planner::utils {

// ------------------------------------------------------------------------------
// Paths
// ------------------------------------------------------------------------------

inline std::string get_env_or_default(const std::string &variable_name,
                                      const std::string &default_value) {
  const char *value = std::getenv(variable_name.c_str());
  return value ? value : default_value;
}

inline std::string get_env_or_throw(const std::string &variable_name) {
  const char *value = std::getenv(variable_name.c_str());
  if (!value || !*value) {
    throw std::runtime_error("Environment variable " + variable_name +
                             " is not defined. Source env.sh or run through `pixi run`.");
  }
  return std::string(value);
}

// Directory from an environment variable, always ending with '/'.
// Looked up on first use, so a node only needs the variables it actually uses.
inline std::string env_dir(const std::string &variable_name) {
  std::string dir = get_env_or_throw(variable_name);
  if (dir.back() != '/') dir += '/';
  return dir;
}

inline const std::string SETUP_NAME = get_env_or_default("SETUP_NAME", "Default");

// This package's source folder (config/<SETUP_NAME>/*.yaml)
inline std::string motion_planner_dir() { return env_dir("MOTION_PLANNER_DIR"); }

// ------------------------------------------------------------------------------
// Logging
// ------------------------------------------------------------------------------

inline std::string get_color(const std::string &color_name) {
  if (color_name == "red") return "\033[1;31m";
  if (color_name == "green") return "\033[1;32m";
  if (color_name == "yellow") return "\033[1;33m";
  if (color_name == "blue") return "\033[1;34m";
  if (color_name == "magenta") return "\033[1;35m";
  if (color_name == "cyan") return "\033[1;36m";
  if (color_name == "white") return "\033[1;37m";
  if (color_name == "reset") return "\033[0m";
  throw std::invalid_argument("Unsupported color: " + color_name);
}

inline std::string make_it_cool(const std::string &text, const std::string &color_name) {
  return get_color(color_name) + text + get_color("reset");
}

inline const char *future_status_to_string(std::future_status status) {
  switch (status) {
  case std::future_status::ready:
    return "ready";
  case std::future_status::timeout:
    return "timeout";
  case std::future_status::deferred:
    return "deferred";
  default:
    return "unknown";
  }
}

// ------------------------------------------------------------------------------
// Conversions
// ------------------------------------------------------------------------------

inline Eigen::Matrix4d transformMsgToEigen(const geometry_msgs::msg::TransformStamped &msg) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform(0, 3) = msg.transform.translation.x;
  transform(1, 3) = msg.transform.translation.y;
  transform(2, 3) = msg.transform.translation.z;

  const Eigen::Quaterniond q(msg.transform.rotation.w, msg.transform.rotation.x,
                             msg.transform.rotation.y, msg.transform.rotation.z);
  transform.block<3, 3>(0, 0) = q.toRotationMatrix();
  return transform;
}

inline Eigen::Isometry3d poseMsgToEigen(const geometry_msgs::msg::Pose &pose) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() << pose.position.x, pose.position.y, pose.position.z;
  const Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x,
                             pose.orientation.y, pose.orientation.z);
  transform.linear() = q.toRotationMatrix();
  return transform;
}

inline geometry_msgs::msg::Pose eigenToPoseMsg(const Eigen::Isometry3d &transform) {
  geometry_msgs::msg::Pose pose_msg;
  const Eigen::Vector3d t = transform.translation();
  const Eigen::Quaterniond q(transform.rotation());

  pose_msg.position.x = t.x();
  pose_msg.position.y = t.y();
  pose_msg.position.z = t.z();

  pose_msg.orientation.w = q.w();
  pose_msg.orientation.x = q.x();
  pose_msg.orientation.y = q.y();
  pose_msg.orientation.z = q.z();
  return pose_msg;
}

inline geometry_msgs::msg::PoseStamped eigenToPoseStampMsg(const Eigen::Matrix4d &transform,
                                                           const std::string &frame_id = "base_link") {
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = rclcpp::Time(0);
  pose_msg.header.frame_id = frame_id;

  pose_msg.pose.position.x = transform(0, 3);
  pose_msg.pose.position.y = transform(1, 3);
  pose_msg.pose.position.z = transform(2, 3);

  const Eigen::Quaterniond q(Eigen::Matrix3d(transform.block<3, 3>(0, 0)));
  pose_msg.pose.orientation.w = q.w();
  pose_msg.pose.orientation.x = q.x();
  pose_msg.pose.orientation.y = q.y();
  pose_msg.pose.orientation.z = q.z();
  return pose_msg;
}

inline geometry_msgs::msg::Pose
tf_stamped_to_pose_msg(const geometry_msgs::msg::TransformStamped &tf_stamped) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = tf_stamped.transform.translation.x;
  pose.position.y = tf_stamped.transform.translation.y;
  pose.position.z = tf_stamped.transform.translation.z;
  pose.orientation = tf_stamped.transform.rotation;
  return pose;
}

inline geometry_msgs::msg::TransformStamped
pose_stamped_to_transform_stamped(const geometry_msgs::msg::PoseStamped &pose_stamped,
                                  const std::string &child_frame_id = "end_effector") {
  geometry_msgs::msg::TransformStamped tf_stamped;
  tf_stamped.header = pose_stamped.header;
  tf_stamped.child_frame_id = child_frame_id;
  tf_stamped.transform.translation.x = pose_stamped.pose.position.x;
  tf_stamped.transform.translation.y = pose_stamped.pose.position.y;
  tf_stamped.transform.translation.z = pose_stamped.pose.position.z;
  tf_stamped.transform.rotation = pose_stamped.pose.orientation;
  return tf_stamped;
}

// ------------------------------------------------------------------------------
// TF publishing
// ------------------------------------------------------------------------------

inline void PublishTransformStamped(const geometry_msgs::msg::TransformStamped &target_frame,
                                    tf2_ros::TransformBroadcaster *tf_broadcaster,
                                    const std::string &target_frame_id = "goal_frame",
                                    const std::string &source_frame_id = "base_link") {
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = rclcpp::Clock().now();
  t.header.frame_id = source_frame_id;
  t.child_frame_id = target_frame_id;
  t.transform = target_frame.transform;
  tf_broadcaster->sendTransform(t);
}

// ------------------------------------------------------------------------------
// RViz drawing
// ------------------------------------------------------------------------------

inline void draw_traj_tool_path(
    const std::vector<moveit_msgs::msg::RobotTrajectory> &trajectories,
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> moveit_visual_tools,
    const moveit::core::LinkModel *ee_link,
    const moveit::core::JointModelGroup *arm_jmg) {
  for (const auto &trajectory : trajectories) {
    moveit_visual_tools->publishTrajectoryLine(trajectory, ee_link, arm_jmg);
  }
  moveit_visual_tools->trigger();
}

inline void draw_title(const std::string &text,
                       std::shared_ptr<moveit_visual_tools::MoveItVisualTools> moveit_visual_tools) {
  Eigen::Isometry3d text_pose = Eigen::Isometry3d::Identity();
  text_pose.translation().z() = 1.0;
  moveit_visual_tools->publishText(text_pose, text, rviz_visual_tools::WHITE,
                                   rviz_visual_tools::XLARGE);
  moveit_visual_tools->trigger();
}

// Draws the tool path of each trajectory and numbers the target poses.
inline void draw_traj_list(
    const std::vector<moveit_msgs::msg::RobotTrajectory> &trajectories,
    const std::vector<geometry_msgs::msg::TransformStamped> &target_poses,
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> moveit_visual_tools,
    const moveit::core::LinkModel *ee_link,
    const moveit::core::JointModelGroup *arm_jmg) {
  if (trajectories.empty()) {
    return;
  }

  draw_traj_tool_path(trajectories, moveit_visual_tools, ee_link, arm_jmg);
  if (trajectories.size() != target_poses.size()) {
    return;
  }

  for (std::size_t i = 0; i < trajectories.size(); ++i) {
    Eigen::Isometry3d text_pose = Eigen::Isometry3d::Identity();
    text_pose.translation().x() = target_poses[i].transform.translation.x;
    text_pose.translation().y() = target_poses[i].transform.translation.y;
    text_pose.translation().z() = target_poses[i].transform.translation.z + 0.05;
    moveit_visual_tools->publishText(text_pose, std::to_string(i), rviz_visual_tools::WHITE,
                                     rviz_visual_tools::XLARGE);
    moveit_visual_tools->trigger();
  }
}

}  // namespace motion_planner::utils

#endif  // MOTION_PLANNER_UTILS_COMMON_HPP
