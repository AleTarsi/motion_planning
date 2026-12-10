#ifndef PLANNING_SCENE_MANAGER_PLANNINGSCENEMONITOR_HPP
#define PLANNING_SCENE_MANAGER_PLANNINGSCENEMONITOR_HPP

#include "motion_planner/base_moveit_planner.hpp"
#include "motion_planner/utils/motion_planner_config.hpp"
#include "planning_interfaces/srv/scene_update.hpp"

#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <octomap_msgs/msg/octomap_with_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/mesh.hpp>

#include <chrono>
#include <condition_variable>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

// Service update_planning_scene: puts the requested objects (collision meshes) and the octomap of a
// point cloud in the MoveIt planning scene, on top of the static obstacles of static_objects.yaml.
// Shares the MoveIt scene monitor of BaseMoveItPlanner with the collision check.
class PlanningSceneMonitor : public rclcpp::Node {
public:
    using SceneUpdate = planning_interfaces::srv::SceneUpdate;

    explicit PlanningSceneMonitor(
        const rclcpp::NodeOptions &options =
            rclcpp::NodeOptions()
                .allow_undeclared_parameters(true)
                .automatically_declare_parameters_from_overrides(true));

    // Starts the MoveIt scene monitor of main_planner and publishes the static obstacles.
    void init(std::shared_ptr<BaseMoveItPlanner> main_planner);

    // Blocks until the last scene change sent by this node is in the scene monitor, at most `timeout`.
    // Returns false on timeout.
    bool wait_for_scene(std::chrono::milliseconds timeout = std::chrono::milliseconds(1000));

    // Shared with the collision check
    planning_scene_monitor::PlanningSceneMonitorPtr scene_monitor() const { return scene_monitor_; }
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> visual_tools() const { return visual_tools_; }
    std::shared_ptr<moveit::core::RobotModel> robot_model() const { return robot_model_; }
    const motion_planner_::ConfigParams &motion_config() const { return motion_config_; }

private:
    // Objects of one update, grouped by label: one collision object per label
    struct Placement
    {
        std::string frame_id;
        std::vector<geometry_msgs::msg::Pose> poses;
    };

    void handle_update(const std::shared_ptr<SceneUpdate::Request> request,
                       std::shared_ptr<SceneUpdate::Response> response);

    // Collision mesh of a label, loaded once. nullptr, with the reason in `error`, if it cannot be loaded.
    std::shared_ptr<const shape_msgs::msg::Mesh> mesh_for(const std::string &label, std::string &error);

    // ADD for every placed label, REMOVE for labels of the previous update that are gone
    std::vector<moveit_msgs::msg::CollisionObject> object_changes(const std::map<std::string, Placement> &placements);

    // Octomap of the cloud; an empty cloud gives an octomap that replaces (clears) the previous one
    octomap_msgs::msg::OctomapWithPose octomap_from(const sensor_msgs::msg::PointCloud2 &cloud) const;

    // Sends a scene diff to MoveIt and marks it as pending until the scene monitor reports it
    void send(moveit_msgs::msg::PlanningScene diff, const std::string &what);

    // Called by the scene monitor on every change
    void on_scene_changed(planning_scene_monitor::PlanningSceneMonitor::SceneUpdateType type);

    double octomap_resolution_; // m

    // From main_planner
    planning_scene_monitor::PlanningSceneMonitorPtr scene_monitor_;
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> visual_tools_;
    std::shared_ptr<moveit::core::RobotModel> robot_model_;
    motion_planner_::ConfigParams motion_config_;

    rclcpp::Service<SceneUpdate>::SharedPtr service_;
    rclcpp::Publisher<moveit_msgs::msg::PlanningScene>::SharedPtr diff_pub_;

    std::map<std::string, std::shared_ptr<const shape_msgs::msg::Mesh>> mesh_cache_;
    std::set<std::string> labels_in_scene_; // collision objects added by the last update

    // Sent / applied scene changes: wait_for_scene waits until applied catches up with sent
    std::mutex revision_mutex_;
    std::condition_variable revision_applied_;
    uint64_t sent_revision_ = 0;
    uint64_t applied_revision_ = 0;
};

#endif // PLANNING_SCENE_MANAGER_PLANNINGSCENEMONITOR_HPP
