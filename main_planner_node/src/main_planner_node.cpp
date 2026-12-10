// Project-Specific Headers
#include "motion_planner/base_moveit_planner.hpp"
#include "motion_planner/ompl_planner.hpp"
#include "motion_planner/pilz_planner.hpp"
#include "motion_planner/crisp_planner.hpp"
#include "planning_scene_manager/planning_scene_monitor.hpp"
#include "planning_scene_manager/collision_check.hpp"

// ROS, MoveIt, and Library Headers
#include "rclcpp/rclcpp.hpp"

// One process for the scene, collision-check and motion services: they share the
// MoveIt planning scene monitor created by BaseMoveItPlanner.
int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto const base_planner_node = std::make_shared<BaseMoveItPlanner>();
    auto const pilz_planner_node = std::make_shared<PilzPlanner>();
    auto const ompl_planner_node = std::make_shared<OMPL_Planner>();
    auto const planning_scene_node = std::make_shared<PlanningSceneMonitor>();
    auto const collision_check_node = std::make_shared<CollisionCheck>();
    auto const crisp_planner_node = std::make_shared<CrispPlanner>(); // active only if use_crisp is true

    // We spin up a MultiThreadedExecutor so MoveItVisualTools interact with ROS
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(base_planner_node);
    executor.add_node(pilz_planner_node);
    executor.add_node(ompl_planner_node);
    executor.add_node(planning_scene_node);
    executor.add_node(collision_check_node);
    executor.add_node(crisp_planner_node);

    // Initialize all nodes
    base_planner_node    ->  init();
    pilz_planner_node    ->  init(base_planner_node);
    ompl_planner_node    ->  init(base_planner_node);
    crisp_planner_node   ->  init(base_planner_node);
    planning_scene_node  ->  init(base_planner_node);
    collision_check_node ->  init(planning_scene_node);

    RCLCPP_INFO(rclcpp::get_logger("main_planner_node"), "All services ready.");
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
