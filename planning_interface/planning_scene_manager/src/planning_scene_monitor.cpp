#include "planning_scene_manager/planning_scene_monitor.hpp"

#include "planning_scene_manager/common.hpp"
#include "planning_scene_manager/utils.hpp"

#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rcpputils/filesystem_helper.hpp>

namespace
{
const rclcpp::Logger LOG = rclcpp::get_logger("scene_node");

const std::string DEFAULT_FRAME = "base_link";

// MoveIt keeps the last octomap it received: an update without point cloud sends an octomap whose
// only occupied cell is far below the robot, out of reach of any link.
const octomap::point3d UNREACHABLE_CELL(0.0f, 0.0f, -10.0f);

const std::string &frame_or_default(const std::string &frame_id)
{
    return frame_id.empty() ? DEFAULT_FRAME : frame_id;
}

// <OBJ_DATA_DIR>/models/<label>/<label>_collision.obj, or <label>.obj if there is no collision mesh
std::optional<std::string> mesh_path(const std::string &label)
{
    const std::string folder = planning_scene_manager::utils::cad_dir() + label + "/";
    for (const std::string &name : {label + "_collision.obj", label + ".obj"})
    {
        if (rcpputils::fs::exists(folder + name))
            return folder + name;
    }
    return std::nullopt;
}
} // namespace

PlanningSceneMonitor::PlanningSceneMonitor(const rclcpp::NodeOptions &options)
    : Node("planning_scene_monitor", options)
{
    octomap_resolution_ = planning_::load_setup_config("planning_scene.yaml")["octomap_resolution"].as<double>();

    service_ = create_service<SceneUpdate>(
        "update_planning_scene",
        [this](const std::shared_ptr<SceneUpdate::Request> request, std::shared_ptr<SceneUpdate::Response> response) {
            handle_update(request, response);
        });

    // move_group and the shared scene monitor both apply diffs published here
    diff_pub_ = create_publisher<moveit_msgs::msg::PlanningScene>("planning_scene", 10);
}

void PlanningSceneMonitor::init(std::shared_ptr<BaseMoveItPlanner> main_planner)
{
    scene_monitor_ = main_planner->get_planning_scene_monitor();
    visual_tools_ = main_planner->get_moveit_visual_tools();
    robot_model_ = main_planner->get_kinematic_model();
    motion_config_ = main_planner->get_config_params();

    scene_monitor_->addUpdateCallback([this](planning_scene_monitor::PlanningSceneMonitor::SceneUpdateType type) {
        on_scene_changed(type);
    });
    scene_monitor_->startSceneMonitor();
    scene_monitor_->startWorldGeometryMonitor(planning_scene_monitor::PlanningSceneMonitor::DEFAULT_COLLISION_OBJECT_TOPIC,
                                              planning_scene_monitor::PlanningSceneMonitor::DEFAULT_PLANNING_SCENE_WORLD_TOPIC,
                                              true /* octomap */);
    scene_monitor_->startStateMonitor();
    scene_monitor_->startPublishingPlanningScene(planning_scene_monitor::PlanningSceneMonitor::UPDATE_SCENE);

    if (!scene_monitor_->waitForCurrentRobotState(now(), 10.0))
        throw std::runtime_error("Planning scene: no robot state received within 10 s (are the joint states published?)");
    scene_monitor_->publishDebugInformation(true);

    // Static obstacles of static_objects.yaml
    auto static_scene = std::make_shared<moveit_msgs::msg::PlanningScene>();
    planning_::get_static_planning_scene(static_scene);
    send(*static_scene, "static obstacles");
    wait_for_scene();

    RCLCPP_INFO_STREAM(LOG, planning_scene_manager::utils::make_it_cool("Planning scene ready.", "green"));
}

void PlanningSceneMonitor::handle_update(const std::shared_ptr<SceneUpdate::Request> request,
                                         std::shared_ptr<SceneUpdate::Response> response)
{
    const auto started = std::chrono::steady_clock::now();

    if (request->labels.size() != request->w_h_objs.size())
    {
        response->success = false;
        response->message = std::to_string(request->labels.size()) + " labels for " +
                            std::to_string(request->w_h_objs.size()) + " poses: scene not changed.";
        RCLCPP_ERROR_STREAM(LOG, response->message);
        return;
    }

    // Group the poses by label; skip what cannot be placed
    std::map<std::string, Placement> placements;
    std::vector<std::string> skipped;
    for (size_t k = 0; k < request->labels.size(); ++k)
    {
        const std::string &label = request->labels[k];
        const auto &w_h_obj = request->w_h_objs[k];
        const std::string &frame = frame_or_default(w_h_obj.header.frame_id);

        std::string error;
        if (!mesh_for(label, error))
        {
            skipped.push_back(label + ": " + error);
            continue;
        }
        auto [entry, first_pose] = placements.try_emplace(label, Placement{frame, {}});
        if (!first_pose && entry->second.frame_id != frame)
        {
            skipped.push_back(label + " pose " + std::to_string(k) + ": frame '" + frame + "', its other poses are in '" +
                              entry->second.frame_id + "'");
            continue;
        }
        entry->second.poses.push_back(planning_scene_manager::utils::tf_stamped_to_pose_msg(w_h_obj));
    }

    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    diff.world.collision_objects = object_changes(placements);
    diff.world.octomap = octomap_from(request->pointcloud);
    send(diff, std::to_string(placements.size()) + " objects" +
                   (request->pointcloud.data.empty() ? ", octomap cleared" : " and octomap"));
    if (!wait_for_scene())
        RCLCPP_WARN(LOG, "The scene monitor did not confirm the update within 1 s.");

    response->success = skipped.empty();
    for (const auto &reason : skipped)
        response->message += (response->message.empty() ? "Skipped " : "; ") + reason;
    if (!skipped.empty())
        RCLCPP_ERROR_STREAM(LOG, response->message);

    RCLCPP_INFO(LOG, "Scene update took %.1f ms.",
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
}

std::shared_ptr<const shape_msgs::msg::Mesh> PlanningSceneMonitor::mesh_for(const std::string &label, std::string &error)
{
    if (const auto cached = mesh_cache_.find(label); cached != mesh_cache_.end())
        return cached->second;

    const std::optional<std::string> path = mesh_path(label);
    if (!path)
    {
        error = "no " + label + "_collision.obj or " + label + ".obj in " + planning_scene_manager::utils::cad_dir() + label;
        return nullptr;
    }
    try
    {
        std::shared_ptr<const shape_msgs::msg::Mesh> mesh = planning_scene_manager::utils::loadMeshFromFile(*path);
        mesh_cache_.emplace(label, mesh);
        RCLCPP_INFO(LOG, "Loaded the mesh of '%s' (%ld triangles) from %s", label.c_str(), mesh->triangles.size(),
                    path->c_str());
        return mesh;
    }
    catch (const std::exception &e)
    {
        error = e.what();
        return nullptr;
    }
}

std::vector<moveit_msgs::msg::CollisionObject>
PlanningSceneMonitor::object_changes(const std::map<std::string, Placement> &placements)
{
    std::vector<moveit_msgs::msg::CollisionObject> changes;

    // Gone since the last update
    for (const auto &label : labels_in_scene_)
    {
        if (placements.count(label) == 0)
        {
            moveit_msgs::msg::CollisionObject removal;
            removal.id = label;
            removal.operation = moveit_msgs::msg::CollisionObject::REMOVE;
            changes.push_back(removal);
        }
    }

    // ADD replaces an object that already exists
    labels_in_scene_.clear();
    for (const auto &[label, placement] : placements)
    {
        moveit_msgs::msg::CollisionObject object;
        object.id = label;
        object.header.frame_id = placement.frame_id;
        object.operation = moveit_msgs::msg::CollisionObject::ADD;
        const shape_msgs::msg::Mesh &mesh = *mesh_cache_.at(label);
        object.meshes.assign(placement.poses.size(), mesh);
        object.mesh_poses = placement.poses;
        changes.push_back(object);
        labels_in_scene_.insert(label);
    }
    return changes;
}

octomap_msgs::msg::OctomapWithPose PlanningSceneMonitor::octomap_from(const sensor_msgs::msg::PointCloud2 &cloud) const
{
    octomap::OcTree tree(octomap_resolution_);
    tree.setProbHit(0.7);
    tree.setProbMiss(0.4);
    tree.setClampingThresMin(0.12);
    tree.setClampingThresMax(0.97);

    std::string frame = DEFAULT_FRAME;
    if (cloud.data.empty())
    {
        tree.updateNode(UNREACHABLE_CELL, true);
    }
    else
    {
        frame = frame_or_default(cloud.header.frame_id);
        pcl::PointCloud<pcl::PointXYZ> points;
        pcl::fromROSMsg(cloud, points);
        // Each cell hit by at least one point is occupied (no ray casting: free space is not marked)
        octomap::KeySet hit;
        for (const auto &p : points)
        {
            octomap::OcTreeKey key;
            if (std::isfinite(p.x) && tree.coordToKeyChecked(p.x, p.y, p.z, key))
                hit.insert(key);
        }
        for (const auto &key : hit)
            tree.updateNode(key, true);
        tree.prune();
        RCLCPP_INFO(LOG, "Octomap: %ld points in %ld occupied cells of %.1f mm.", points.size(), hit.size(),
                    octomap_resolution_ * 1000.0);
    }

    octomap_msgs::msg::OctomapWithPose map;
    map.header.frame_id = frame;
    map.header.stamp = now();
    map.origin.orientation.w = 1.0;
    map.octomap.header = map.header;
    if (!octomap_msgs::binaryMapToMsg(tree, map.octomap))
        RCLCPP_ERROR(LOG, "Octomap serialization failed: the previous octomap is kept.");
    return map;
}

void PlanningSceneMonitor::send(moveit_msgs::msg::PlanningScene diff, const std::string &what)
{
    diff.is_diff = true;
    {
        std::lock_guard<std::mutex> lock(revision_mutex_);
        ++sent_revision_;
    }
    diff_pub_->publish(diff);
    RCLCPP_INFO(LOG, "Sent to the planning scene: %s.", what.c_str());
}

void PlanningSceneMonitor::on_scene_changed(planning_scene_monitor::PlanningSceneMonitor::SceneUpdateType type)
{
    if (!(type & planning_scene_monitor::PlanningSceneMonitor::UPDATE_GEOMETRY))
        return;
    {
        std::lock_guard<std::mutex> lock(revision_mutex_);
        applied_revision_ = sent_revision_;
    }
    revision_applied_.notify_all();
}

bool PlanningSceneMonitor::wait_for_scene(const std::chrono::milliseconds timeout)
{
    std::unique_lock<std::mutex> lock(revision_mutex_);
    return revision_applied_.wait_for(lock, timeout, [this] { return applied_revision_ >= sent_revision_; });
}
