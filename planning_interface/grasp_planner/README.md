
## Grasp planner

The `/grasp_planning` service (package `grasp_planner`) takes the labels and poses of objects and returns
their grasps from the QD grasp archives (`assets/qd_archives/<end_effector_id>/<label>.jsonl`), ranked best
first.

### Configuration

- **End effector**: `end_effector_id` (which archives to use), `finger_joints` (order of the finger values in
  the archive genome) and `ee_depth` (offset in meters along the end-effector z axis), read by the launch file
  from the grasping_pipeline configuration (`config/<SETUP_NAME>/pipeline.yaml` + `config/end_effectors.yaml`)
  or, when this repository is used on its own, from this repository's `config/<SETUP_NAME>/pipeline.yaml` +
  `config/end_effectors.yaml` (same structure; setups `Default`, `Setup_00`, `Setup_01`, `Setup_02`).
- **Scoring and selection**: the node's own parameters, defined with their defaults in
  `planning_interface/grasp_planner/config/grasp_planner_parameters.yaml`:

  | Parameter | Default | Meaning |
  |---|---|---|
  | `grasps_metrics.top_grasp` | 10.0 | Weight of the bonus for approaching from above |
  | `grasps_metrics.yaw_distance` | 5.0 | Weight of the bonus for a gripper yaw close to `preferred_yaw` |
  | `grasps_metrics.qd_confidence` | 25.0 | Weight of the grasp's QD archive score |
  | `preferred_yaw` | π/4 | Gripper yaw [rad] in the object pose frame that gets the full yaw bonus |
  | `grasp_thresh` | 0.0 | Minimum QD archive score of a grasp, in [0, 1] |
  | `max_grasps` | 0 | Number of grasps returned, best first (0 = all) |
  | `verbose` | false | Log the number of grasps per object |

  Override them in a parameters file passed to the launch file (`params_file:=...`), or change them while
  the node runs: `ros2 param set /grasp_planner max_grasps 20`. Changes apply from the next request.

### Launch

```bash
ros2 launch grasp_planner grasp_planner.launch.py                          # setup = $SETUP_NAME
ros2 launch grasp_planner grasp_planner.launch.py setup_name:=<name>       # config/<name>/ (copy of config/Default/)
ros2 launch grasp_planner grasp_planner.launch.py params_file:=overrides.yaml
```

An overrides file uses the usual ROS 2 format:

```yaml
/**:
  ros__parameters:
    max_grasps: 20
    grasp_thresh: 0.5
```

### Call the service

With the example client: `--object LABEL X Y Z [QX QY QZ QW]` gives an object and its pose (identity
rotation if omitted), and can be repeated.

```bash
ros2 run grasp_planner grasp_plan_client.py --object mug 0.5 0 0.1
ros2 run grasp_planner grasp_plan_client.py --object mug 0.5 0 0.1 --object earmuffs 0.4 0.2 0.1 0 0 0.707 0.707 --top 10
```

Options: `--frame` (frame of the poses, default `base_link`), `--top` (grasps printed, default 5, 0 = all),
`--timeout` (seconds to wait for the service, default 10).

With the ROS 2 CLI:

```bash
ros2 service call /grasp_planning planning_interfaces/srv/GraspPlan "{
  labels: [mug],
  w_h_objs: [{header: {frame_id: base_link}, transform: {translation: {x: 0.5, y: 0.0, z: 0.1}, rotation: {w: 1.0}}}]
}"
```

From your own code, see `planning_interface/grasp_planner/scripts/grasp_plan_client.py`.

### Request and response

`planning_interfaces/srv/GraspPlan`:

| Field | Type | Meaning |
|---|---|---|
| `labels` | `string[]` | Object labels, one `<label>.jsonl` archive each |
| `w_h_objs` | `geometry_msgs/TransformStamped[]` | Object poses, one per label, in the same order |
| `success` | `bool` | True if at least one grasp is returned |
| `message` | `string` | Objects skipped (no archive), poses without `frame_id`, or why no grasp was found |
| `grasps` | `planning_interfaces/Grasp[]` | Grasps of all objects, best first |

Each `Grasp` has:
- `w_h_ee`: the end-effector pose, in the frame of the object pose it was computed from (`base_link` if that
  pose has no `frame_id`);
- `info`: `label`, `grasp_id` (index of the grasp in the archive) and `object_id` (index of the object in
  the request);
- `score`, `q_fingers` (finger joint positions) and `grasp_mode`.
