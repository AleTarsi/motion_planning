# motion_planning

Motion planning module for commanding a robot through Python service calls. It abstracts different planners (MoveIt
with OMPL and Pilz, and CRISP) behind one interface, `RobotAbstract` (`motion_interface/motion_planner/`), manages the
planning scene, and generates collision-free trajectories. ROS 2 Humble workspace, managed with [pixi](https://pixi.sh).

## Build

```bash
pixi run build
```

Then, in every terminal that runs ROS commands:

```bash
pixi shell
source install/setup.bash
```

## Objects

Object models live in `$OBJ_DATA_DIR/models/<name>/` (default `assets/object_data/models/`) and their grasps in
`$QD_ARCHIVES_DIR/<end_effector_id>/<name>.jsonl` (default `assets/qd_archives/`). To add an object, put its mesh in
`assets/object_data/models/<name>/<name>.<stl|ply|obj>` and run `pixi run add_object <name>`: see
[assets/object_data/models/README.md](assets/object_data/models/README.md).

## Planning scene, collision check and motion services

These services run together in one process, `main_planner_node`: they share MoveIt's planning scene monitor.

### Launch

```bash
ros2 launch main_planner_node robot_abstract.launch.py                   # Pilz + OMPL + scene + collision check
ros2 launch main_planner_node robot_abstract.launch.py use_crisp:=true   # also CRISP (needs the ros2_control controller manager)
ros2 launch main_planner_node robot_abstract.launch.py debug:=true       # run under gdb
```

Prerequisites: `move_group` running with the Pilz sequence capability
(`pilz_industrial_motion_planner/MoveGroupSequenceAction`), and the robot's MoveIt configuration
(`robot_description`, SRDF, kinematics), which the launch file takes from `main_robot_interface`.

### Configuration

| File | Content |
|---|---|
| `motion_interface/motion_planner/config/<SETUP_NAME>/motion_planner_config.yaml` | Planning group, end-effector link, planning time, tolerances, `velocity_scaling_factor` (used by every Pilz motion) |
| `motion_interface/motion_planner/config/<SETUP_NAME>/crisp_planner.yaml` | CRISP parameters (read at build time: rebuild after a change) |
| `planning_interface/planning_scene_manager/config/<SETUP_NAME>/planning_scene.yaml` | `verbose`, `debug`, `timeout_IK`, `approach_offset` (pre-grasp distance along the end-effector z axis), `octomap_resolution` |
| `planning_interface/planning_scene_manager/config/<SETUP_NAME>/static_objects.yaml` | Fixed obstacles (boxes), added at startup |
| `planning_interface/planning_scene_manager/config/<SETUP_NAME>/workspace.yaml` | `base_H_workspace`: pose of the frame of `static_objects.yaml` in `base_link` |

### Services

| Service | Type | What it does |
|---|---|---|
| `/update_planning_scene` | `planning_interfaces/srv/SceneUpdate` | Replaces the objects and the octomap of the planning scene |
| `/grasp_collision_check_service` | `planning_interfaces/srv/GraspCollisionCheck` | Finds collision-free grasps and plans their approach |
| `/motion_planning/pilz/plan_to_poses` | `motion_interfaces/srv/PilzPlanToPoses` | Plans (and optionally executes) a Pilz motion through target poses |
| `/motion_planning/pilz/execute` | `motion_interfaces/srv/PilzExecutePlan` | Executes trajectories, stops at the first failure |
| `/motion_planning/ompl/plan_to_pose` | `motion_interfaces/srv/PlanToPose` | OMPL plan to a pose |
| `/motion_planning/ompl/plan_to_poses_cart_approach` | `motion_interfaces/srv/PlanToPoses` | OMPL plan to the first reachable pose, with a Cartesian approach |
| `/motion_planning/ompl/plan_to_joint_target` | `motion_interfaces/srv/PlanToJointTarget` | OMPL plan to joint values |
| `/motion_planning/ompl/plan_jog_along_axis` | `motion_interfaces/srv/PlanJogAlongAxis` | Move along an axis by a distance |
| `/motion_planning/ompl/plan_to_trans_cartesian` | `motion_interfaces/srv/PlanToTransCartesian` | Cartesian translation |
| `/motion_planning/ompl/execute` | `motion_interfaces/srv/ExecuteTraj` | Executes trajectories |
| `/motion_planning/ompl/stop_execution` | `std_srvs/srv/Trigger` | Stops the running execution |
| `/motion_planning/crisp/execute` | `motion_interfaces/srv/ExecuteTraj` | Executes trajectories with the CRISP controller (only with `use_crisp:=true`) |

#### `/update_planning_scene`

Each call replaces the previous objects and octomap. Each object is the collision mesh
`<OBJ_DATA_DIR>/models/<label>/<label>_collision.obj` (or `<label>.obj`) at its pose. Poses and the point cloud
are in their `header.frame_id` (`base_link` if empty). No point cloud: no octomap. No labels: an empty scene.
A label without mesh is skipped and reported in `message` (`success` is then false).

```bash
ros2 service call /update_planning_scene planning_interfaces/srv/SceneUpdate "{
  labels: [mug],
  w_h_objs: [{header: {frame_id: base_link}, transform: {translation: {x: 0.5, y: 0.0, z: 0.05}, rotation: {w: 1.0}}}]
}"
```

#### `/grasp_collision_check_service`

Takes grasp poses (e.g. `Grasp.w_h_ee` from `/grasp_planning`, best first) and their pre-grasp finger states
(`Grasp.q_fingers_pregrasp`). For each pose, in order: IK, collision check with the fingers at the pre-grasp
opening, then a PTP plan to the pre-grasp pose (`approach_offset` back along the end-effector z axis) and a LIN plan
to the grasp. Stops at `max_grasp_poses` valid poses (0 or negative: no limit) or after `time_budget` seconds
(negative: no limit).

| Field | Meaning |
|---|---|
| `w_h_ee` | Candidate end-effector poses |
| `q_fingers_pregrasp` | One finger `JointState` (names + positions) per pose |
| `time_budget`, `max_grasp_poses` | Search limits |
| `success`, `message` | At least one valid pose; summary, e.g. `2 valid of 15 evaluated (rejected: no IK solution: 9, in collision: 4).` |
| `idxs` | Indexes of the valid poses in `w_h_ee` |
| `trajectories` | Per valid pose, 2 trajectories: to the pre-grasp pose, then to the grasp |

To clear the octomap after a grasp, call `/update_planning_scene` without a point cloud.

RViz topics: `collision_check/robot_state` (last checked state), `collision_check/contacts` (contact points, with
`verbose` or `debug`), `collision_check/valid_grasps` (gripper at each valid grasp, with `verbose`).

#### `/motion_planning/pilz/plan_to_poses`

```bash
ros2 service call /motion_planning/pilz/plan_to_poses motion_interfaces/srv/PilzPlanToPoses "{
  target_poses: [{header: {frame_id: base_link}, transform: {translation: {x: 0.4, y: 0.0, z: 0.4}, rotation: {x: 1.0, w: 0.0}}}],
  planner_id: PTP,
  execute: false
}"
```

`planner_id` is `PTP`, `LIN` or `CIRC`. An empty `start_state` plans from the current state.
`return_code` is `SUCCESS` or the MoveIt error; `trajectories` can be sent to `/motion_planning/pilz/execute`.

## ROS 2 network settings

`env.sh` sets `ROS_DOMAIN_ID=42` and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` unless they are already set. To use
other values, set them before running, in every terminal (e.g. `ROS_DOMAIN_ID=7 pixi shell`), or export them in your
shell. These nodes and the robot's nodes (robot_interface) must use the same domain.

## License

Licensed under the [European Union Public Licence v1.2](LICENSE) (EUPL-1.2).
