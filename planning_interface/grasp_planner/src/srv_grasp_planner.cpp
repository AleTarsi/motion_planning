#include "grasp_planner/srv_grasp_planner.hpp"
#include "grasp_planner/utils.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace grasp_planner {

namespace {

// "'a', 'b', 'c'"
std::string quoted_list(const std::vector<std::string> &items) {
  std::ostringstream out;
  for (size_t k = 0; k < items.size(); ++k) out << (k ? ", " : "") << "'" << items[k] << "'";
  return out.str();
}

}  // namespace

GraspPlanner::GraspPlanner(const rclcpp::NodeOptions &options)
  : Node("grasp_planner", options)
{
  // End effector: selects the grasp archives and offsets every grasp. Required and fixed for the
  // node's lifetime; the launch file reads them from the setup (config/<setup_name>/pipeline.yaml).
  rcl_interfaces::msg::ParameterDescriptor read_only;
  read_only.read_only = true;
  read_only.description = "End effector of the grasp archives: <QD_ARCHIVES_DIR>/<end_effector_id>/<label>.jsonl";
  declare_parameter("end_effector_id", rclcpp::ParameterType::PARAMETER_STRING, read_only);
  read_only.description = "Finger joint names, in the order of the finger values in the archive genome";
  declare_parameter("finger_joints", rclcpp::ParameterType::PARAMETER_STRING_ARRAY, read_only);
  read_only.description = "Offset [m] applied to every grasp along the end-effector z axis";
  declare_parameter("ee_depth", rclcpp::ParameterType::PARAMETER_DOUBLE, read_only);
  try {
    end_effector_id_ = get_parameter("end_effector_id").as_string();
    finger_joints_ = get_parameter("finger_joints").as_string_array();
    ee_depth_ = get_parameter("ee_depth").as_double();
  } catch (const std::exception &e) {
    RCLCPP_FATAL_STREAM(get_logger(), utils::make_it_cool("Missing end_effector_id / finger_joints / ee_depth", "red")
                                          << "\n  reason: " << e.what()
                                          << "\n  fix:    start the node with `ros2 launch grasp_planner grasp_planner.launch.py`"
                                             " (reads config/<SETUP_NAME>/pipeline.yaml and config/end_effectors.yaml) or pass them with"
                                             " --ros-args -p end_effector_id:=... -p finger_joints:=\"[...]\" -p ee_depth:=...");
    throw;
  }
  if (end_effector_id_.empty()) {
    throw std::invalid_argument("end_effector_id is empty");
  }
  if (finger_joints_.empty()) {
    throw std::invalid_argument("finger_joints is empty");
  }

  // Scoring and selection parameters (config/grasp_planner_parameters.yaml)
  params_listener_ = std::make_shared<ParamListener>(get_node_parameters_interface(), get_logger());
  params_ = params_listener_->get_params();

  grasp_planning_srv_ = create_service<GraspPlan>(
      "grasp_planning",
      std::bind(&GraspPlanner::grasp_planning, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(get_logger(), "Grasp Planner ready: end_effector_id = '%s', ee_depth = %.3f m, archives in %s.",
              end_effector_id_.c_str(), ee_depth_, utils::qd_archives_dir().c_str());
}

const Object *GraspPlanner::get_object_grasps(const std::string &label)
{
  auto it = archives_.find(label);
  if (it != archives_.end()) {
    return &it->second;
  }

  // Failures are not cached, so a fixed or newly added archive is picked up on the next request.
  Object obj;
  obj.label = label;
  if (!parse_qd_archive(utils::qd_archives_dir() + end_effector_id_ + "/" + label + ".jsonl", obj)) {
    return nullptr;
  }
  return &archives_.emplace(label, std::move(obj)).first->second;
}

double GraspPlanner::get_score(const Eigen::Matrix4d &w_H_ee, double qd_score) const
{
  const auto &weights = params_.grasps_metrics;
  double score = 0.0;

  // Top grasp bonus: gripper z axis pointing down
  const Eigen::Vector3d z_axis = w_H_ee.block<3, 1>(0, 2);
  score += std::max(0.0, -z_axis.dot(Eigen::Vector3d::UnitZ())) * weights.top_grasp;

  // Yaw bonus, maximal when the gripper x axis points at preferred_yaw (world frame)
  const Eigen::Vector3d x_axis = w_H_ee.block<3, 1>(0, 0);
  const double yaw_angle = std::atan2(x_axis(1), x_axis(0)) - params_.preferred_yaw;
  score += (1.0 + std::cos(yaw_angle)) / 2.0 * weights.yaw_distance;

  // Grasp confidence from the QD archive
  score += qd_score * weights.qd_confidence;

  return score;
}

void GraspPlanner::grasp_planning(const std::shared_ptr<GraspPlan::Request> request,
                                  std::shared_ptr<GraspPlan::Response> response)
{
  const auto start_time = std::chrono::steady_clock::now();
  RCLCPP_INFO(get_logger(), "Received grasp planning request with %zu objects.", request->labels.size());
  response->success = false;

  // Parameter changes apply from the next request
  if (params_listener_->is_old(params_)) {
    params_ = params_listener_->get_params();
  }

  if (request->w_h_objs.size() != request->labels.size()) {
    response->message = "malformed request: " + std::to_string(request->labels.size()) + " labels but " +
                        std::to_string(request->w_h_objs.size()) + " poses (w_h_objs); send one pose per label";
    RCLCPP_ERROR_STREAM(get_logger(), utils::make_it_cool("Rejected grasp planning request", "red")
                                          << ": " << response->message);
    return;
  }

  // Offset of every grasp along the end-effector z axis
  Eigen::Matrix4d ee_depth_H = Eigen::Matrix4d::Identity();
  ee_depth_H(2, 3) = ee_depth_;

  std::vector<Grasp> grasps;
  std::vector<std::string> skipped_objects;   // archive could not be loaded
  std::vector<std::string> no_frame_objects;  // pose without frame_id

  for (size_t i = 0; i < request->labels.size(); ++i) {
    const std::string &label = request->labels[i];
    const auto &w_H_obj_msg = request->w_h_objs[i];
    const Eigen::Matrix4d w_H_obj = utils::transformMsgToEigen(w_H_obj_msg);

    // Grasp poses are expressed in the frame of the object pose
    std::string frame_id = w_H_obj_msg.header.frame_id;
    if (frame_id.empty()) {
      frame_id = "base_link";
      no_frame_objects.push_back(label);
    }

    const Object *obj = get_object_grasps(label);
    if (obj == nullptr) {
      skipped_objects.push_back(label);
      continue;
    }

    size_t n_accepted = 0;
    for (size_t j = 0; j < obj->obj_H_ee.size(); ++j) {
      if (obj->scores[j] < params_.grasp_thresh) {
        continue;
      }
      ++n_accepted;

      const Eigen::Matrix4d w_H_ee = w_H_obj * obj->obj_H_ee[j] * ee_depth_H;

      Grasp g;
      g.w_h_ee = utils::eigenToTransformMsg(w_H_ee, frame_id, "end_effector");
      g.w_h_ee.header.stamp = w_H_obj_msg.header.stamp;
      g.info.label = label;
      g.info.object_id = static_cast<int32_t>(i);
      g.info.grasp_id = obj->grasp_id[j];
      g.score = static_cast<float>(get_score(w_H_ee, obj->scores[j]));
      g.q_fingers = obj->q_fingers[j];
      g.q_fingers_pregrasp = obj->q_fingers_pregrasp[j];
      g.grasp_mode = obj->grasp_modes[j];
      grasps.push_back(std::move(g));
    }

    if (params_.verbose) {
      RCLCPP_INFO(get_logger(), "Object '%s': %zu of %zu grasps above grasp_thresh.", label.c_str(), n_accepted,
                  obj->obj_H_ee.size());
    }
  }

  // Rank, best first, and keep the best max_grasps
  std::stable_sort(grasps.begin(), grasps.end(), [](const Grasp &a, const Grasp &b) { return a.score > b.score; });
  const size_t n_found = grasps.size();
  if (params_.max_grasps > 0 && grasps.size() > static_cast<size_t>(params_.max_grasps)) {
    grasps.resize(static_cast<size_t>(params_.max_grasps));
  }
  response->grasps = std::move(grasps);
  response->success = !response->grasps.empty();

  // Report what was left out
  std::vector<std::string> notes;
  if (!no_frame_objects.empty()) {
    notes.push_back("object poses without frame_id, assumed in base_link: " + quoted_list(no_frame_objects));
    RCLCPP_WARN_STREAM(get_logger(), utils::make_it_cool("Object poses without frame_id", "yellow")
                                         << " for " << quoted_list(no_frame_objects)
                                         << ": their grasps are returned in 'base_link'. Set header.frame_id of w_h_objs.");
  }
  if (!skipped_objects.empty()) {
    notes.push_back("skipped objects, archive not loaded: " + quoted_list(skipped_objects));
    RCLCPP_WARN_STREAM(get_logger(),
                       utils::make_it_cool("Skipped " + std::to_string(skipped_objects.size()) + " of " +
                                               std::to_string(request->labels.size()) + " objects",
                                           "yellow")
                           << " because their grasp archives could not be loaded: "
                           << quoted_list(skipped_objects) << " (see errors above)");
  }
  if (!response->success) {
    notes.push_back("no grasps found");
    RCLCPP_WARN_STREAM(get_logger(), utils::make_it_cool("No grasps returned for this request", "yellow")
                                         << " (success = false)");
  }
  for (size_t k = 0; k < notes.size(); ++k) response->message += (k ? "; " : "") + notes[k];

  const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
  RCLCPP_INFO(get_logger(), "Grasp planning completed in %.3f s: returning %zu of %zu grasps.", elapsed_s,
              response->grasps.size(), n_found);
}

}  // namespace grasp_planner

// -----------------------------------------------------------------------------------------------------------

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  const auto logger = rclcpp::get_logger("grasp_planner");

  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<grasp_planner::GraspPlanner>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(logger, "Grasp Planner stopped: %s", e.what());
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
