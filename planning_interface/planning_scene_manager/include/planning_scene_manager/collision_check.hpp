#ifndef PLANNING_SCENE_MANAGER_COLLISION_CHECK_HPP
#define PLANNING_SCENE_MANAGER_COLLISION_CHECK_HPP

#include "motion_interfaces/srv/pilz_plan_to_poses.hpp"
#include "planning_interfaces/msg/robot_trajectories.hpp"
#include "planning_interfaces/srv/grasp_collision_check.hpp"

#include <moveit/collision_detection/collision_common.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <Eigen/Core>

#include <array>
#include <optional>
#include <string>

class PlanningSceneMonitor;

// Service grasp_collision_check_service: from a list of candidate grasps (best first), keeps those
// the arm can reach without collision and returns, for each one, the trajectories to its pre-grasp
// pose and then to the grasp. Runs in the same process as PlanningSceneMonitor, whose MoveIt scene
// it reads.
class CollisionCheck : public rclcpp::Node
{
public:
    using GraspCollisionCheck = planning_interfaces::srv::GraspCollisionCheck;

    explicit CollisionCheck(
        const rclcpp::NodeOptions &options =
            rclcpp::NodeOptions()
                .allow_undeclared_parameters(true)
                .automatically_declare_parameters_from_overrides(true));

    // Takes the robot model, the visual tools and the scene monitor of the scene node.
    void init(std::shared_ptr<PlanningSceneMonitor> scene_node);

private:
    // Outcome of one candidate, counted per request to explain the result
    enum class Verdict { Valid, NoIK, BadFingers, InCollision, NoPlan, Count };

    // planning_scene.yaml
    struct Settings
    {
        bool verbose = false;
        bool debug = false;         // pause on each collision (RViz remote control)
        double ik_timeout = 0.0;    // seconds
        double approach_offset = 0.0; // pre-grasp: grasp pose moved along approach_axis by this distance [m]
        // Unit vector, in the end-effector frame, toward the object (ROS parameter approach_axis, from
        // config/end_effectors.yaml): +z for parallel grippers, the palm normal for the Allegro hand
        Eigen::Vector3d approach_axis = Eigen::Vector3d::UnitZ();
    };

    void handle_request(const std::shared_ptr<GraspCollisionCheck::Request> request,
                        std::shared_ptr<GraspCollisionCheck::Response> response);

    // IK + fingers + collision check at the grasp, then the 2 trajectories: PTP from travel_state (fingers in
    // their prepared state) to the pre-grasp pose, then LIN to the grasp with the fingers at `fingers`.
    Verdict evaluate_candidate(const geometry_msgs::msg::TransformStamped &w_h_ee,
                               const sensor_msgs::msg::JointState &fingers,
                               const moveit::core::RobotState &start_state,
                               const std::optional<moveit::core::RobotState> &travel_state,
                               planning_interfaces::msg::RobotTrajectories &plan);

    // Sets the named finger joints (mimic joints follow their master). False if a name is unknown.
    bool apply_fingers(const sensor_msgs::msg::JointState &fingers, moveit::core::RobotState &state) const;

    // Collision check against the current scene; fills contacts when verbose or debug.
    bool in_collision(const moveit::core::RobotState &state, collision_detection::CollisionResult &result) const;

    // One Pilz motion (PTP or LIN) from `from` to `goal`, planned by the motion service.
    std::optional<moveit_msgs::msg::RobotTrajectory> plan_motion(const geometry_msgs::msg::Pose &goal,
                                                                const moveit::core::RobotState &from,
                                                                const std::string &motion_type);

    // RViz: robot state (always), and contact points if any (verbose/debug)
    void show_state(const moveit::core::RobotState &state,
                    const collision_detection::CollisionResult *contacts = nullptr);

    static const char *describe(Verdict verdict);

    Settings settings_;

    // From the scene node
    std::shared_ptr<PlanningSceneMonitor> scene_node_;
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> visual_tools_;
    std::shared_ptr<moveit::core::RobotModel> robot_model_;
    const moveit::core::JointModelGroup *arm_group_ = nullptr;
    const moveit::core::LinkModel *tool_link_ = nullptr;

    // ROS interfaces
    rclcpp::Service<GraspCollisionCheck>::SharedPtr service_;
    rclcpp::CallbackGroup::SharedPtr planner_callbacks_; // lets plan_motion wait inside the service callback
    rclcpp::Client<motion_interfaces::srv::PilzPlanToPoses>::SharedPtr motion_planner_;
    rclcpp::Publisher<moveit_msgs::msg::DisplayRobotState>::SharedPtr state_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr contacts_pub_;
};

#endif // PLANNING_SCENE_MANAGER_COLLISION_CHECK_HPP
