#ifndef PLANNING_SCENE_MANAGER_UTILS_HPP
#define PLANNING_SCENE_MANAGER_UTILS_HPP

#include "planning_scene_manager/common.hpp"

#include <filesystem>

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>
#include <moveit_msgs/msg/planning_scene.hpp>



namespace planning_ {

  // Per-setup config file of this package: <PLANNING_SCENE_MANAGER_DIR>/config/<SETUP_NAME>/<file_name>,
  // or config/Default/<file_name> when the setup has no own copy of it
  inline YAML::Node load_setup_config(const std::string &file_name)
  {
    namespace psm_utils = planning_scene_manager::utils;
    const std::string config_dir = psm_utils::planning_scene_manager_dir() + "config/";
    const std::string setup_file = config_dir + psm_utils::SETUP_NAME + "/" + file_name;
    return YAML::LoadFile(std::filesystem::exists(setup_file) ? setup_file : config_dir + "Default/" + file_name);
  }

  // Pose of the workspace frame in base_link (base_H_workspace in workspace.yaml)
  inline Eigen::Isometry3d get_workspace_frame()
  {
    const auto matrix = load_setup_config("workspace.yaml")["base_H_workspace"].as<std::vector<std::vector<double>>>();
    if (matrix.size() != 4) {
      throw std::runtime_error("workspace.yaml: base_H_workspace must be a 4x4 matrix.");
    }
    Eigen::Matrix4d base_H_workspace;
    for (size_t i = 0; i < 4; ++i) {
      if (matrix[i].size() != 4) {
        throw std::runtime_error("workspace.yaml: base_H_workspace must be a 4x4 matrix.");
      }
      for (size_t j = 0; j < 4; ++j) {
        base_H_workspace(i, j) = matrix[i][j];
      }
    }
    return Eigen::Isometry3d(base_H_workspace);
  }

  // Static obstacles of static_objects.yaml (poses in the workspace frame), added in base_link
  inline void get_static_planning_scene(std::shared_ptr<moveit_msgs::msg::PlanningScene>& planning_scene)
  {
    const YAML::Node config = load_setup_config("static_objects.yaml");
    if (!config["objects"]) {
      throw std::runtime_error("static_objects.yaml: no 'objects' list.");
    }

    const Eigen::Isometry3d base_H_workspace = get_workspace_frame();

    moveit_msgs::msg::CollisionObject collision_objects;
    collision_objects.header.frame_id = "base_link";
    std::string objs_name;

    for (const YAML::Node &obj : config["objects"]) {
      if (!obj["id"] || !obj["type"] || !obj["dimensions"] || !obj["position"]) {
        throw std::runtime_error("static_objects.yaml: object entry is missing required fields (id, type, dimensions, position).");
      }
      const std::string id = obj["id"].as<std::string>();

      if (obj["type"].as<int>() != 1) {
        std::cout << "Unsupported object type for " << id << ", skipping." << std::endl;
        continue;
      }

      // Box primitive
      shape_msgs::msg::SolidPrimitive primitive;
      primitive.type = primitive.BOX;
      const auto dims = obj["dimensions"].as<std::vector<double>>();
      if (dims.size() != 3) {
        throw std::runtime_error("static_objects.yaml: box '" + id + "' needs 3 dimensions [x, y, z].");
      }
      primitive.dimensions = {dims[0], dims[1], dims[2]};

      // Object pose in the workspace frame
      const auto p = obj["position"].as<std::vector<double>>();
      const auto q = obj["orientation"] ? obj["orientation"].as<std::vector<double>>()
                                        : std::vector<double>{1.0, 0.0, 0.0, 0.0};  // [w, x, y, z]
      Eigen::Isometry3d workspace_H_obj = Eigen::Isometry3d::Identity();
      workspace_H_obj.translation() = Eigen::Vector3d(p[0], p[1], p[2]);
      workspace_H_obj.linear() = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();

      const Eigen::Isometry3d base_H_obj = base_H_workspace * workspace_H_obj;
      const Eigen::Quaterniond base_q_obj(base_H_obj.rotation());

      geometry_msgs::msg::Pose primitive_pose;
      primitive_pose.position.x = base_H_obj.translation().x();
      primitive_pose.position.y = base_H_obj.translation().y();
      primitive_pose.position.z = base_H_obj.translation().z();
      primitive_pose.orientation.w = base_q_obj.w();
      primitive_pose.orientation.x = base_q_obj.x();
      primitive_pose.orientation.y = base_q_obj.y();
      primitive_pose.orientation.z = base_q_obj.z();

      collision_objects.primitives.push_back(primitive);
      collision_objects.primitive_poses.push_back(primitive_pose);
      objs_name += id + "_";
    }

    collision_objects.id = objs_name;
    collision_objects.operation = collision_objects.ADD;

    moveit_msgs::msg::PlanningSceneWorld psw;
    psw.collision_objects.push_back(collision_objects);
    planning_scene->world = psw;
  }

} // namespace planning_

#endif // PLANNING_SCENE_MANAGER_UTILS_HPP
