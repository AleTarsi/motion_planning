#include "planning_scene_manager/collision_check.hpp"

#include "planning_scene_manager/common.hpp"
#include "planning_scene_manager/planning_scene_monitor.hpp"
#include "planning_scene_manager/utils.hpp"

#include <moveit/collision_detection/collision_tools.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_state/conversions.h>

#include <Eigen/Geometry>

#include <chrono>

namespace
{
const rclcpp::Logger LOG = rclcpp::get_logger("collision_check_node");

using Clock = std::chrono::steady_clock;
constexpr std::chrono::seconds MOTION_PLAN_TIMEOUT{30};
const std::string GRASP_MARKER_NS = "valid_grasps";

// Pose moved by `distance` along its own z axis (the approach axis of the end effector)
geometry_msgs::msg::Pose shifted_along_z(const geometry_msgs::msg::Pose &pose, const double distance)
{
    const Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const Eigen::Vector3d shift = q * (distance * Eigen::Vector3d::UnitZ());
    geometry_msgs::msg::Pose shifted = pose;
    shifted.position.x += shift.x();
    shifted.position.y += shift.y();
    shifted.position.z += shift.z();
    return shifted;
}

// Robot state at the last point of a trajectory, other joints as in `from`
moveit::core::RobotState final_state(const moveit::core::RobotState &from, const moveit_msgs::msg::RobotTrajectory &trajectory)
{
    moveit::core::RobotState state = from;
    const auto &joints = trajectory.joint_trajectory;
    if (!joints.points.empty())
        state.setVariablePositions(joints.joint_names, joints.points.back().positions);
    state.update();
    return state;
}

// Gripper mesh at the end-effector pose, for RViz
visualization_msgs::msg::Marker gripper_marker(const geometry_msgs::msg::TransformStamped &w_h_ee, const int id)
{
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = w_h_ee.header.frame_id.empty() ? "base_link" : w_h_ee.header.frame_id;
    marker.ns = GRASP_MARKER_NS;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    marker.mesh_resource = "file://" + planning_scene_manager::utils::robot_model_dir() + "panda_hand/panda_hand.stl";
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = planning_scene_manager::utils::tf_stamped_to_pose_msg(w_h_ee);
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0;
    marker.color.r = 0.2f;
    marker.color.g = 0.8f;
    marker.color.b = 0.2f;
    marker.color.a = 0.6f;
    return marker;
}
} // namespace

CollisionCheck::CollisionCheck(const rclcpp::NodeOptions &options)
    : Node("collision_check_node", options)
{
    const YAML::Node config = planning_::load_setup_config("planning_scene.yaml");
    settings_.verbose = config["verbose"].as<bool>();
    settings_.debug = config["debug"].as<bool>();
    settings_.ik_timeout = config["timeout_IK"].as<double>();
    settings_.approach_offset = config["approach_offset"].as<double>();

    service_ = create_service<GraspCollisionCheck>(
        "grasp_collision_check_service",
        [this](const std::shared_ptr<GraspCollisionCheck::Request> request,
               std::shared_ptr<GraspCollisionCheck::Response> response) { handle_request(request, response); });

    // The motion service is called from inside the service callback: its answer must be
    // processed by another thread, hence a separate reentrant group
    planner_callbacks_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    motion_planner_ = create_client<motion_interfaces::srv::PilzPlanToPoses>(
        "/motion_planning/pilz/plan_to_poses", rmw_qos_profile_services_default, planner_callbacks_);

    state_pub_ = create_publisher<moveit_msgs::msg::DisplayRobotState>("collision_check/robot_state", 10);
    contacts_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("collision_check/contacts", 10);
    grasps_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("collision_check/valid_grasps", 10);
}

void CollisionCheck::init(std::shared_ptr<PlanningSceneMonitor> scene_node)
{
    scene_node_ = scene_node;
    visual_tools_ = scene_node_->visual_tools();
    robot_model_ = scene_node_->robot_model();

    const auto &config = scene_node_->motion_config();
    arm_group_ = robot_model_->getJointModelGroup(config.PLANNING_GROUP);
    tool_link_ = robot_model_->getLinkModel(config.END_EFFECTOR_LINK);
    if (!arm_group_ || !tool_link_)
        throw std::runtime_error("Collision check: planning group '" + config.PLANNING_GROUP + "' or end-effector link '" +
                                 config.END_EFFECTOR_LINK + "' is not in the robot model.");

    if (settings_.debug)
        visual_tools_->loadRemoteControl();

    RCLCPP_INFO_STREAM(LOG, planning_scene_manager::utils::make_it_cool(
                                "Collision check ready on group '" + config.PLANNING_GROUP + "'.", "green"));
}

void CollisionCheck::handle_request(const std::shared_ptr<GraspCollisionCheck::Request> request,
                                    std::shared_ptr<GraspCollisionCheck::Response> response)
{
    const auto started = Clock::now();
    const size_t n_candidates = request->w_h_ee.size();
    response->success = false;

    if (request->q_fingers_pregrasp.size() != n_candidates)
    {
        response->message = "q_fingers_pregrasp has " + std::to_string(request->q_fingers_pregrasp.size()) +
                            " entries for " + std::to_string(n_candidates) + " poses in w_h_ee: one per pose is needed.";
        RCLCPP_ERROR_STREAM(LOG, response->message);
        return;
    }

    // Search limits: a negative time budget, or a non-positive pose limit, means no limit
    const float budget = request->time_budget.data;
    const std::optional<Clock::time_point> deadline =
        budget >= 0.0f ? std::optional<Clock::time_point>(started + std::chrono::duration_cast<Clock::duration>(
                                                                         std::chrono::duration<float>(budget)))
                       : std::nullopt;
    const int32_t wanted = request->max_grasp_poses.data;

    RCLCPP_INFO(LOG, "Collision check of %ld grasp candidates (time budget %.2f s, up to %d valid).", n_candidates,
                budget, wanted);

    // Every trajectory starts from the robot's current arm state, once the latest scene update is in; the fingers
    // are set per candidate to its pre-grasp configuration (evaluate_candidate)
    if (!scene_node_->wait_for_scene())
        RCLCPP_WARN(LOG, "The last scene update is not confirmed yet: checking against the current scene.");
    moveit::core::RobotState start_state = [this] {
        planning_scene_monitor::LockedPlanningSceneRO scene(scene_node_->scene_monitor());
        return scene->getCurrentState();
    }();

    visualization_msgs::msg::MarkerArray valid_markers;
    if (settings_.verbose)
    {
        visualization_msgs::msg::Marker clear;
        clear.ns = GRASP_MARKER_NS;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        valid_markers.markers.push_back(clear);
    }

    std::array<size_t, static_cast<size_t>(Verdict::Count)> tally{};
    size_t n_evaluated = 0;
    bool out_of_time = false;
    for (size_t idx = 0; idx < n_candidates; ++idx)
    {
        if (deadline && Clock::now() >= *deadline)
        {
            out_of_time = true;
            break;
        }

        planning_interfaces::msg::RobotTrajectories plan;
        const Verdict verdict = evaluate_candidate(request->w_h_ee[idx], request->q_fingers_pregrasp[idx], start_state, plan);
        ++n_evaluated;
        ++tally[static_cast<size_t>(verdict)];
        if (settings_.verbose)
            RCLCPP_INFO(LOG, "Candidate %ld: %s", idx, describe(verdict));
        if (verdict != Verdict::Valid)
            continue;

        std_msgs::msg::Int32 valid_idx;
        valid_idx.data = static_cast<int32_t>(idx);
        response->idxs.push_back(valid_idx);
        response->trajectories.push_back(plan);
        planning_scene_manager::utils::draw_traj_tool_path(plan.trajectory_list, visual_tools_, tool_link_, arm_group_);
        if (settings_.verbose)
            valid_markers.markers.push_back(gripper_marker(request->w_h_ee[idx], static_cast<int>(idx)));

        if (wanted > 0 && response->idxs.size() >= static_cast<size_t>(wanted))
            break;
    }

    if (settings_.verbose)
        grasps_pub_->publish(valid_markers);

    // Result and explanation
    response->success = !response->idxs.empty();
    std::string why;
    for (const Verdict verdict : {Verdict::NoIK, Verdict::BadFingers, Verdict::InCollision, Verdict::NoPlan})
    {
        const size_t count = tally[static_cast<size_t>(verdict)];
        if (count > 0)
            why += std::string(why.empty() ? "" : ", ") + describe(verdict) + ": " + std::to_string(count);
    }
    response->message = std::to_string(response->idxs.size()) + " valid of " + std::to_string(n_evaluated) +
                        " evaluated";
    if (out_of_time)
        response->message += ", time budget reached before the other " + std::to_string(n_candidates - n_evaluated);
    if (!why.empty())
        response->message += " (rejected: " + why + ")";
    response->message += ".";

    const double elapsed = std::chrono::duration<double>(Clock::now() - started).count();
    RCLCPP_INFO(LOG, "%s Took %.3f s.", response->message.c_str(), elapsed);
}

CollisionCheck::Verdict CollisionCheck::evaluate_candidate(const geometry_msgs::msg::TransformStamped &w_h_ee,
                                                           const sensor_msgs::msg::JointState &fingers,
                                                           const moveit::core::RobotState &start_state,
                                                           planning_interfaces::msg::RobotTrajectories &plan)
{
    const geometry_msgs::msg::Pose grasp = planning_scene_manager::utils::tf_stamped_to_pose_msg(w_h_ee);

    // 0. Fingers at the pre-grasp configuration: the collision check and both motions use it
    // (GraspPipeline opens the gripper in prepare(), but the scene may not show it yet)
    moveit::core::RobotState pregrasp_start = start_state;
    if (!apply_fingers(fingers, pregrasp_start))
        return Verdict::BadFingers;

    // 1. Arm at the grasp, fingers at the pre-grasp opening
    moveit::core::RobotState at_grasp = pregrasp_start;
    if (!at_grasp.setFromIK(arm_group_, grasp, settings_.ik_timeout))
        return Verdict::NoIK;

    // 2. Static collisions in that configuration
    collision_detection::CollisionResult contacts;
    if (in_collision(at_grasp, contacts))
    {
        if (settings_.debug)
        {
            show_state(at_grasp, &contacts);
            visual_tools_->prompt("Collision at this grasp: press 'next' in RViz to continue.");
        }
        return Verdict::InCollision;
    }
    if (settings_.verbose)
        show_state(at_grasp);

    // 3. Current arm state -> pre-grasp (PTP), then pre-grasp -> grasp (LIN), fingers at the pre-grasp opening
    const auto to_pre_grasp = plan_motion(shifted_along_z(grasp, settings_.approach_offset), pregrasp_start, "PTP");
    if (!to_pre_grasp)
        return Verdict::NoPlan;
    const auto to_grasp = plan_motion(grasp, final_state(pregrasp_start, *to_pre_grasp), "LIN");
    if (!to_grasp)
        return Verdict::NoPlan;

    plan.trajectory_list = {*to_pre_grasp, *to_grasp};
    return Verdict::Valid;
}

bool CollisionCheck::apply_fingers(const sensor_msgs::msg::JointState &fingers, moveit::core::RobotState &state) const
{
    if (fingers.name.size() != fingers.position.size())
    {
        RCLCPP_ERROR(LOG, "Finger state with %ld names and %ld positions.", fingers.name.size(), fingers.position.size());
        return false;
    }
    for (size_t j = 0; j < fingers.name.size(); ++j)
    {
        const moveit::core::JointModel *joint = robot_model_->getJointModel(fingers.name[j]);
        if (joint == nullptr)
        {
            RCLCPP_ERROR(LOG, "Finger joint '%s' is not in the robot model.", fingers.name[j].c_str());
            return false;
        }
        if (joint->getMimic() == nullptr) // a mimic joint follows the joint it copies
            state.setJointPositions(joint, &fingers.position[j]);
    }
    state.update();
    return true;
}

bool CollisionCheck::in_collision(const moveit::core::RobotState &state, collision_detection::CollisionResult &result) const
{
    collision_detection::CollisionRequest query;
    query.group_name = arm_group_->getName();
    if (settings_.verbose || settings_.debug)
    {
        query.contacts = true;
        query.max_contacts = 50;
        query.max_contacts_per_pair = 3;
    }
    planning_scene_monitor::LockedPlanningSceneRO scene(scene_node_->scene_monitor());
    scene->checkCollision(query, result, state);
    return result.collision;
}

std::optional<moveit_msgs::msg::RobotTrajectory> CollisionCheck::plan_motion(const geometry_msgs::msg::Pose &goal,
                                                                             const moveit::core::RobotState &from,
                                                                             const std::string &motion_type)
{
    if (!motion_planner_->service_is_ready())
    {
        RCLCPP_ERROR(LOG, "%s is not available: is the Pilz planner running?", motion_planner_->get_service_name());
        return std::nullopt;
    }

    auto query = std::make_shared<motion_interfaces::srv::PilzPlanToPoses::Request>();
    query->target_poses = {planning_scene_manager::utils::poseMsgToTransformMsg(goal)};
    query->planner_id = motion_type;
    query->execute = false;
    moveit::core::robotStateToRobotStateMsg(from, query->start_state);

    auto pending = motion_planner_->async_send_request(query);
    if (pending.wait_for(MOTION_PLAN_TIMEOUT) != std::future_status::ready)
    {
        RCLCPP_ERROR(LOG, "No answer from %s within %ld s.", motion_planner_->get_service_name(),
                     static_cast<long>(MOTION_PLAN_TIMEOUT.count()));
        motion_planner_->remove_pending_request(pending);
        return std::nullopt;
    }

    const auto answer = pending.get();
    if (answer->return_code != "SUCCESS" || answer->trajectories.empty())
    {
        if (settings_.verbose)
            RCLCPP_WARN(LOG, "%s motion not planned: %s", motion_type.c_str(), answer->return_code.c_str());
        return std::nullopt;
    }
    return answer->trajectories.front();
}

void CollisionCheck::show_state(const moveit::core::RobotState &state, const collision_detection::CollisionResult *contacts)
{
    moveit_msgs::msg::DisplayRobotState display;
    moveit::core::robotStateToRobotStateMsg(state, display.state);
    state_pub_->publish(display);

    if (contacts == nullptr || contacts->contacts.empty())
        return;

    visualization_msgs::msg::MarkerArray markers;
    std_msgs::msg::ColorRGBA orange;
    orange.r = 1.0f;
    orange.g = 0.5f;
    orange.a = 0.8f;
    collision_detection::getCollisionMarkersFromContacts(markers, "base_link", contacts->contacts, orange,
                                                         rclcpp::Duration(0, 0), 0.004);
    contacts_pub_->publish(markers);
    for (const auto &[bodies, points] : contacts->contacts)
        RCLCPP_INFO(LOG, "Contact: %s <-> %s (%ld points)", bodies.first.c_str(), bodies.second.c_str(), points.size());
}

const char *CollisionCheck::describe(const Verdict verdict)
{
    switch (verdict)
    {
    case Verdict::Valid:
        return "valid";
    case Verdict::NoIK:
        return "no IK solution";
    case Verdict::BadFingers:
        return "invalid finger state";
    case Verdict::InCollision:
        return "in collision";
    case Verdict::NoPlan:
        return "motion not planned";
    default:
        return "unknown";
    }
}
