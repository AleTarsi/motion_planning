// Loading of the QD grasp archives (<QD_ARCHIVES_DIR>/<end_effector_id>/<label>.jsonl)
//
// One JSON object per line. The first line may be a schema header (its "id" is a string); it is skipped.
// Grasp line fields used here:
//   "genome":              [x, y, z, qw, qx, qy, qz, finger joints...]  end-effector pose in the object frame
//   "grasping_score":      QD score of the grasp
//   "behavior_descriptor": [.., .., grasp_mode, ...]
//   "pregrasp_joint_config": [arm joints..., finger joints...]  the last finger joints are the pre-grasp fingers
// The grasp id is the index of the grasp line in the file (header excluded).

#include "grasp_planner/srv_grasp_planner.hpp"
#include "grasp_planner/utils.hpp"

#include <nlohmann/json.hpp>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace grasp_planner {

bool GraspPlanner::parse_qd_archive(const std::string &archive_path, Object &obj) const
{
  constexpr size_t POSE_FIELDS = 7;       // x, y, z, qw, qx, qy, qz
  constexpr size_t GRASP_MODE_INDEX = 2;  // in behavior_descriptor
  constexpr size_t MAX_LISTED_BAD_LINES = 10;

  // Every load failure is reported the same way: what, where, how to fix, and the consequence.
  auto fail = [&](const std::string &reason, const std::string &fix) {
    RCLCPP_ERROR_STREAM(get_logger(),
        utils::make_it_cool("Cannot load grasps for object '" + obj.label + "'", "red")
        << "\n  archive: " << archive_path
        << "\n  reason:  " << reason
        << "\n  fix:     " << fix
        << "\n  effect:  object skipped, no grasps are returned for it (retried on the next request)");
    return false;
  };

  std::ifstream f(archive_path);
  if (!f.is_open()) {
      return fail("archive file does not exist or is not readable",
                  "check end_effector_id ('" + end_effector_id_ + "') (config/<SETUP_NAME>/pipeline.yaml), QD_ARCHIVES_DIR (env.sh) "
                  "and that the label matches a <label>.jsonl archive");
  }

  std::vector<size_t> bad_lines;  // 1-based line numbers of rejected grasp lines
  std::string first_bad_reason;
  int n_grasp_lines = 0;

  std::string line;
  for (size_t line_number = 1; std::getline(f, line); ++line_number) {
      if (line.find_first_not_of(" \t\r") == std::string::npos) continue;  // blank line

      try {
          const json grasp = json::parse(line);
          if (grasp.contains("id") && grasp["id"].is_string()) continue;  // schema header

          const int grasp_id = n_grasp_lines++;

          const auto genome = grasp.at("genome").get<std::vector<double>>();
          if (genome.size() < POSE_FIELDS) {
              throw std::runtime_error("genome has " + std::to_string(genome.size()) +
                                       " values, expected at least " + std::to_string(POSE_FIELDS));
          }
          const auto behavior = grasp.at("behavior_descriptor").get<std::vector<double>>();
          if (behavior.size() <= GRASP_MODE_INDEX) {
              throw std::runtime_error("behavior_descriptor has no grasp mode (index " +
                                       std::to_string(GRASP_MODE_INDEX) + ")");
          }
          const float score = grasp.at("grasping_score").get<float>();

          const Eigen::Vector3d t(genome[0], genome[1], genome[2]);
          const Eigen::Quaterniond q(genome[3], genome[4], genome[5], genome[6]);  // w, x, y, z
          if (genome.size() != POSE_FIELDS + finger_joints_.size()) {
              throw std::runtime_error("genome has " + std::to_string(genome.size() - POSE_FIELDS) +
                                       " finger values, expected " + std::to_string(finger_joints_.size()) +
                                       " (finger_joints)");
          }
          sensor_msgs::msg::JointState finger_qpos;
          finger_qpos.name = finger_joints_;
          finger_qpos.position.assign(genome.begin() + POSE_FIELDS, genome.end());

          const auto pregrasp = grasp.at("pregrasp_joint_config").get<std::vector<double>>();
          if (pregrasp.size() < finger_joints_.size()) {
              throw std::runtime_error("pregrasp_joint_config has " + std::to_string(pregrasp.size()) +
                                       " values, expected at least " + std::to_string(finger_joints_.size()) +
                                       " (finger_joints)");
          }
          sensor_msgs::msg::JointState finger_qpos_pregrasp;
          finger_qpos_pregrasp.name = finger_joints_;
          finger_qpos_pregrasp.position.assign(pregrasp.end() - finger_joints_.size(), pregrasp.end());

          obj.scores.push_back(score);
          obj.grasp_id.push_back(grasp_id);
          obj.obj_H_ee.push_back(utils::Qt_to_eigen(q.normalized(), t));
          obj.q_fingers.push_back(finger_qpos);
          obj.q_fingers_pregrasp.push_back(finger_qpos_pregrasp);
          obj.grasp_modes.push_back(static_cast<int>(behavior[GRASP_MODE_INDEX]));
      } catch (const std::exception &e) {
          if (bad_lines.empty()) first_bad_reason = e.what();
          bad_lines.push_back(line_number);
      }
  }

  // One summary warning per archive instead of one line per bad entry.
  if (!bad_lines.empty()) {
    std::ostringstream lines;
    for (size_t k = 0; k < bad_lines.size() && k < MAX_LISTED_BAD_LINES; ++k) lines << (k ? ", " : "") << bad_lines[k];
    if (bad_lines.size() > MAX_LISTED_BAD_LINES) lines << ", ... (" << bad_lines.size() - MAX_LISTED_BAD_LINES << " more)";
    RCLCPP_WARN_STREAM(get_logger(),
        utils::make_it_cool(
            "Skipped " + std::to_string(bad_lines.size()) + " grasp lines for object '" + obj.label + "'", "yellow")
        << "\n  archive: " << archive_path
        << "\n  lines:   " << lines.str()
        << "\n  first error: " << first_bad_reason
        << "\n  expected: {\"genome\": [x, y, z, qw, qx, qy, qz, fingers...], \"grasping_score\": s, "
           "\"behavior_descriptor\": [.., .., grasp_mode]}");
  }

  if (obj.obj_H_ee.empty()) {
    RCLCPP_WARN_STREAM(get_logger(),
        utils::make_it_cool("Object '" + obj.label + "' has no valid grasps", "yellow")
        << " (" << archive_path << ")");
  }
  return true;
}

}  // namespace grasp_planner
