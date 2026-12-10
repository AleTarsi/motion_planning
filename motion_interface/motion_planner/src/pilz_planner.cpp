#include "motion_planner/pilz_planner.hpp"
#include "motion_planner/utils/common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <numeric>

#include <moveit/kinematic_constraints/utils.h>
#include <moveit/utils/moveit_error_code.h>

// References:
// https://moveit.picknik.ai/main/doc/how_to_guides/pilz_industrial_motion_planner/pilz_industrial_motion_planner.html

using namespace std::chrono_literals;
namespace mu = motion_planner::utils;

namespace
{
const rclcpp::Logger kLog = rclcpp::get_logger("pilz");

constexpr char kPipeline[] = "pilz_industrial_motion_planner";
constexpr char kSequenceAction[] = "/sequence_move_group";
constexpr auto kServerWait = 10s;
constexpr auto kAcceptWait = 10s;
constexpr double kRestVelocity = 1e-5;
constexpr auto kMinStep = 10ms;

using Trajectories = PilzPlanner::Trajectories;
using Point = trajectory_msgs::msg::JointTrajectoryPoint;

bool at_rest(const Point &p)
{
  return std::none_of(p.velocities.begin(), p.velocities.end(),
                      [](double v) { return std::abs(v) >= kRestVelocity; });
}

/// Time between consecutive rest points of every trajectory, in order.
std::vector<double> segment_durations(const Trajectories &trajectories)
{
  std::vector<double> out;
  for (const auto &t : trajectories)
  {
    std::vector<double> rest_times;
    for (const auto &p : t.joint_trajectory.points)
      if (at_rest(p))
        rest_times.push_back(rclcpp::Duration(p.time_from_start).seconds());

    if (rest_times.size() < 2)
      continue;
    std::adjacent_difference(rest_times.begin(), rest_times.end(), rest_times.begin());
    out.insert(out.end(), rest_times.begin() + 1, rest_times.end());
  }
  return out;
}

/// Controllers reject points whose time_from_start goes backwards: push such
/// points just after their predecessor. Returns how many points were moved.
std::size_t make_time_monotonic(Trajectories &trajectories)
{
  std::size_t moved = 0;
  for (auto &t : trajectories)
  {
    rclcpp::Duration previous(0, 0);
    for (auto &p : t.joint_trajectory.points)
    {
      rclcpp::Duration now(p.time_from_start);
      if (now < previous)
      {
        now = previous + rclcpp::Duration(kMinStep);
        p.time_from_start = now;
        ++moved;
      }
      previous = now;
    }
  }
  return moved;
}
}  // namespace

PilzPlanner::PilzPlanner(const rclcpp::NodeOptions &options)
    : Node("pilz_planner", options)
{
  client_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  tf_out_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  plan_srv_ = create_service<PlanSrv>(
      "/motion_planning/pilz/plan_to_poses",
      [this](const std::shared_ptr<PlanSrv::Request> req, std::shared_ptr<PlanSrv::Response> res)
      { on_plan_request(req, res); });
  execute_srv_ = create_service<ExecuteSrv>(
      "/motion_planning/pilz/execute",
      [this](const std::shared_ptr<ExecuteSrv::Request> req, std::shared_ptr<ExecuteSrv::Response> res)
      { on_execute_request(req, res); });
}

void PilzPlanner::init(std::shared_ptr<BaseMoveItPlanner> base)
{
  settings_ = base->get_config_params();
  move_group_ = base->get_move_group_interface();
  visual_tools_ = base->get_moveit_visual_tools();

  const auto model = base->get_kinematic_model();
  arm_group_ = model->getJointModelGroup(settings_.PLANNING_GROUP);
  tool_link_ = model->getLinkModel(settings_.END_EFFECTOR_LINK);

  sequence_client_ = rclcpp_action::create_client<Sequence>(this, kSequenceAction, client_group_);
  if (!sequence_client_->wait_for_action_server(kServerWait))
  {
    RCLCPP_ERROR(kLog, "%s is not available after %lds: is move_group running with the "
                       "Pilz sequence capability? Shutting down.",
                 kSequenceAction, std::chrono::duration_cast<std::chrono::seconds>(kServerWait).count());
    rclcpp::shutdown();
    return;
  }
  RCLCPP_INFO_STREAM(kLog, mu::make_it_cool("Pilz planner ready.", "green"));
}

void PilzPlanner::on_plan_request(const std::shared_ptr<PlanSrv::Request> request,
                                  std::shared_ptr<PlanSrv::Response> response)
{
  clear_markers();
  response->return_code = "ERROR!";
  response->motion_durations.data = {0.0};

  if (request->target_poses.empty())
  {
    RCLCPP_ERROR(kLog, "plan_to_poses: no target poses given.");
    return;
  }

  move_group_->setPlanningPipelineId(kPipeline);
  move_group_->setPlannerId(request->planner_id);

  std::vector<geometry_msgs::msg::PoseStamped> targets;
  targets.reserve(request->target_poses.size());
  std::transform(request->target_poses.begin(), request->target_poses.end(),
                 std::back_inserter(targets), [](const auto &tf)
                 { return mu::eigenToPoseStampMsg(mu::transformMsgToEigen(tf)); });

  if (show_goal_)
    mu::PublishTransformStamped(mu::pose_stamped_to_transform_stamped(targets.back()), tf_out_.get());

  Outcome plan = request_plan(sequence_goal(targets, request->start_state, request->planner_id));
  response->return_code = plan.code;
  if (!plan.ok())
    return;

  response->motion_durations.data = segment_durations(plan.trajectories);
  mu::draw_traj_list(plan.trajectories, request->target_poses, visual_tools_, tool_link_, arm_group_);

  if (request->execute)
    response->return_code = run(plan.trajectories);
  response->trajectories = std::move(plan.trajectories);
}

void PilzPlanner::on_execute_request(const std::shared_ptr<ExecuteSrv::Request> request,
                                     std::shared_ptr<ExecuteSrv::Response> response)
{
  clear_markers();
  response->return_code = run(request->trajectories);
}

PilzPlanner::Sequence::Goal PilzPlanner::sequence_goal(
    const std::vector<geometry_msgs::msg::PoseStamped> &targets,
    const moveit_msgs::msg::RobotState &start_state,
    const std::string &planner_id) const
{
  Sequence::Goal goal;
  goal.planning_options.plan_only = true;
  goal.planning_options.planning_scene_diff.is_diff = true;
  goal.planning_options.planning_scene_diff.robot_state.is_diff = true;

  auto &items = goal.request.items;
  items.resize(targets.size());
  for (std::size_t k = 0; k < targets.size(); ++k)
  {
    auto &req = items[k].req;
    req.group_name = settings_.PLANNING_GROUP;
    // Pilz pipeline explicitly: otherwise move_group's default pipeline (often OMPL) gets the request
    req.pipeline_id = kPipeline;
    req.planner_id = planner_id;
    req.allowed_planning_time = 0.05;
    req.num_planning_attempts = 20;
    req.max_velocity_scaling_factor = settings_.VELOCITY_SCALING_FACTOR;
    req.max_acceleration_scaling_factor = settings_.ACCELERATION_SCALING_FACTOR;
    req.goal_constraints = {
        kinematic_constraints::constructGoalConstraints(settings_.END_EFFECTOR_LINK, targets[k])};
    items[k].blend_radius = 0.0;
  }
  // Later segments start where the previous one ends.
  items.front().req.start_state = start_state;

  RCLCPP_INFO(kLog, "Planning %s through %zu pose(s) (velocity x%.2f, acceleration x%.2f).",
              planner_id.c_str(), targets.size(),
              settings_.VELOCITY_SCALING_FACTOR, settings_.ACCELERATION_SCALING_FACTOR);
  return goal;
}

PilzPlanner::Outcome PilzPlanner::request_plan(const Sequence::Goal &goal)
{
  Outcome outcome;
  caption("Planning");

  auto accepted = sequence_client_->async_send_goal(goal);
  if (accepted.wait_for(kAcceptWait) != std::future_status::ready)
  {
    RCLCPP_ERROR(kLog, "%s did not answer the goal: is move_group running?", kSequenceAction);
    outcome.code = std::string("ERROR! No answer from ") + kSequenceAction + ".";
    return outcome;
  }
  auto handle = accepted.get();
  if (!handle)
  {
    RCLCPP_ERROR(kLog, "%s rejected the planning goal.", kSequenceAction);
    outcome.code = "ERROR! Planning goal rejected.";
    return outcome;
  }

  auto finished = sequence_client_->async_get_result(handle);
  int waited = 0;
  while (finished.wait_for(1s) != std::future_status::ready)
  {
    if (!rclcpp::ok())
    {
      outcome.code = "ERROR! Planning interrupted.";
      return outcome;
    }
    RCLCPP_INFO(kLog, "Still planning (%ds)...", ++waited);
  }

  const auto wrapped = finished.get();
  if (!wrapped.result)
  {
    RCLCPP_ERROR(kLog, "%s finished without a result.", kSequenceAction);
    outcome.code = "ERROR! Planning failed.";
    return outcome;
  }

  const auto &reply = wrapped.result->response;
  outcome.code = moveit::core::error_code_to_string(reply.error_code);
  RCLCPP_INFO_STREAM(kLog, "Planning: " << mu::make_it_cool(outcome.code, "yellow"));
  if (outcome.ok())
    outcome.trajectories = reply.planned_trajectories;
  return outcome;
}

std::string PilzPlanner::run(Trajectories trajectories)
{
  if (trajectories.empty())
  {
    RCLCPP_WARN(kLog, "Nothing to execute.");
    return "ERROR! No trajectories to execute.";
  }

  caption("Executing");
  mu::draw_traj_tool_path(trajectories, visual_tools_, tool_link_, arm_group_);

  if (const auto moved = make_time_monotonic(trajectories))
    RCLCPP_WARN(kLog, "Moved %zu point(s) so that time_from_start keeps increasing.", moved);

  std::string code = "ERROR!";
  for (std::size_t k = 0; k < trajectories.size(); ++k)
  {
    code = moveit::core::error_code_to_string(move_group_->execute(trajectories[k]));
    RCLCPP_INFO_STREAM(kLog, "Segment " << k + 1 << "/" << trajectories.size() << ": "
                                        << mu::make_it_cool(code, "yellow"));
    if (code != "SUCCESS")
    {
      // The robot is not where the next segment starts: stop here.
      RCLCPP_ERROR(kLog, "Execution stopped at segment %zu of %zu.", k + 1, trajectories.size());
      break;
    }
  }
  return code;
}

void PilzPlanner::clear_markers()
{
  visual_tools_->deleteAllMarkers();
  visual_tools_->trigger();
}

void PilzPlanner::caption(const std::string &text)
{
  if (show_goal_)
    mu::draw_title(text, visual_tools_);
}
