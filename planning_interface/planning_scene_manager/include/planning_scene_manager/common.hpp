#ifndef PLANNING_SCENE_MANAGER_COMMON_HPP
#define PLANNING_SCENE_MANAGER_COMMON_HPP

// Small helpers shared by the planning scene monitor and the collision check node
// (paths, logging, ROS conversions, object meshes, RViz markers).

#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/mesh.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace planning_scene_manager::utils {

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
inline std::string planning_scene_manager_dir() { return env_dir("PLANNING_SCENE_MANAGER_DIR"); }
// Object models: <OBJ_DATA_DIR>/models/<label>/<label>.obj
inline std::string cad_dir() { return env_dir("OBJ_DATA_DIR") + "models/"; }
// Robot part meshes: <ROBOT_MODEL_DIR>/<name>/<name>.stl (in meters)
inline std::string robot_model_dir() { return env_dir("ROBOT_MODEL_DIR"); }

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

inline Eigen::Matrix4d poseMsgToEigen(const geometry_msgs::msg::Pose &pose) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = Eigen::Quaterniond(pose.orientation.w, pose.orientation.x,
                                                   pose.orientation.y, pose.orientation.z)
                                    .toRotationMatrix();
  transform.block<3, 1>(0, 3) << pose.position.x, pose.position.y, pose.position.z;
  return transform;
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
poseMsgToTransformMsg(const geometry_msgs::msg::Pose &pose,
                      const std::string &frame_id = "base_link",
                      const std::string &child_frame_id = "end_effector") {
  geometry_msgs::msg::TransformStamped tf_stamped;
  tf_stamped.header.stamp = rclcpp::Time(0);
  tf_stamped.header.frame_id = frame_id;
  tf_stamped.child_frame_id = child_frame_id;
  tf_stamped.transform.translation.x = pose.position.x;
  tf_stamped.transform.translation.y = pose.position.y;
  tf_stamped.transform.translation.z = pose.position.z;
  tf_stamped.transform.rotation = pose.orientation;
  return tf_stamped;
}

// ------------------------------------------------------------------------------
// Object meshes
// ------------------------------------------------------------------------------

inline std::shared_ptr<shape_msgs::msg::Mesh> loadMeshFromFile(const std::string &file_path,
                                                               const double scale = 0.001) {
  Assimp::Importer importer;
  const aiScene *scene =
      importer.ReadFile(file_path, aiProcess_Triangulate | aiProcess_JoinIdenticalVertices);
  if (!scene || scene->mNumMeshes == 0) {
    throw std::runtime_error("Failed to load mesh file: " + file_path);
  }
  const aiMesh *ai_mesh = scene->mMeshes[0];

  auto mesh_msg = std::make_shared<shape_msgs::msg::Mesh>();
  for (unsigned int i = 0; i < ai_mesh->mNumVertices; ++i) {
    const aiVector3D &ai_vert = ai_mesh->mVertices[i];
    geometry_msgs::msg::Point pt;
    pt.x = ai_vert.x * scale;
    pt.y = ai_vert.y * scale;
    pt.z = ai_vert.z * scale;
    mesh_msg->vertices.push_back(pt);
  }
  for (unsigned int i = 0; i < ai_mesh->mNumFaces; ++i) {
    const aiFace &face = ai_mesh->mFaces[i];
    if (face.mNumIndices != 3) continue;
    shape_msgs::msg::MeshTriangle tri;
    tri.vertex_indices[0] = face.mIndices[0];
    tri.vertex_indices[1] = face.mIndices[1];
    tri.vertex_indices[2] = face.mIndices[2];
    mesh_msg->triangles.push_back(tri);
  }
  return mesh_msg;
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

}  // namespace planning_scene_manager::utils

#endif  // PLANNING_SCENE_MANAGER_COMMON_HPP
