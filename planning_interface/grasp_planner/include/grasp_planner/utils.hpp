#ifndef GRASP_PLANNER_UTILS_HPP
#define GRASP_PLANNER_UTILS_HPP

// Small helpers used by the grasp planner (paths, logging, Eigen <-> ROS conversions).

#include <cstdlib>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/time.hpp>

namespace grasp_planner::utils {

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

// QD grasp archives: <QD_ARCHIVES_DIR>/<end_effector_id>/<label>.jsonl
inline std::string qd_archives_dir() { return env_dir("QD_ARCHIVES_DIR"); }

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

// ------------------------------------------------------------------------------
// Conversions
// ------------------------------------------------------------------------------

inline Eigen::Matrix4d Qt_to_eigen(const Eigen::Quaterniond &q, const Eigen::Vector3d &t) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = q.toRotationMatrix();
  transform.block<3, 1>(0, 3) = t;
  return transform;
}

inline Eigen::Matrix4d transformMsgToEigen(const geometry_msgs::msg::TransformStamped &msg) {
  const Eigen::Quaterniond q(msg.transform.rotation.w, msg.transform.rotation.x,
                             msg.transform.rotation.y, msg.transform.rotation.z);
  const Eigen::Vector3d t(msg.transform.translation.x, msg.transform.translation.y,
                          msg.transform.translation.z);
  return Qt_to_eigen(q, t);
}

inline geometry_msgs::msg::TransformStamped eigenToTransformMsg(const Eigen::Matrix4d &transform,
                                                                const std::string &frame_id,
                                                                const std::string &child_frame_id) {
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = rclcpp::Time(0);
  msg.header.frame_id = frame_id;
  msg.child_frame_id = child_frame_id;

  msg.transform.translation.x = transform(0, 3);
  msg.transform.translation.y = transform(1, 3);
  msg.transform.translation.z = transform(2, 3);

  const Eigen::Quaterniond q(Eigen::Matrix3d(transform.block<3, 3>(0, 0)));
  msg.transform.rotation.w = q.w();
  msg.transform.rotation.x = q.x();
  msg.transform.rotation.y = q.y();
  msg.transform.rotation.z = q.z();
  return msg;
}

}  // namespace grasp_planner::utils

#endif  // GRASP_PLANNER_UTILS_HPP
