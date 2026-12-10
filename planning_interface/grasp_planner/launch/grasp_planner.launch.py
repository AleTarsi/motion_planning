"""Launch the grasp planning service (srv_grasp_planner).

The end effector (end_effector_id, finger_joints, ee_depth) is passed to the node as parameters, read from
- the grasping_pipeline configuration when this repository is part of it (GRASPING_PIPELINE_PATH set):
  config/<setup_name>/pipeline.yaml and config/end_effectors.yaml (main_robot_interface.utils.load_pipeline_config);
- otherwise this repository's config/<setup_name>/pipeline.yaml (config/Default/ if the setup has none) and
  config/end_effectors.yaml: the same structure as the grasping_pipeline files.
Scoring and selection parameters keep their defaults (config/grasp_planner_parameters.yaml) unless given in params_file.

    ros2 launch grasp_planner grasp_planner.launch.py
    ros2 launch grasp_planner grasp_planner.launch.py setup_name:=<name>
    ros2 launch grasp_planner grasp_planner.launch.py params_file:=/path/to/overrides.yaml
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

APP_CONFIG_KEYS = ("end_effector_id", "finger_joints", "ee_depth")

def read_config(setup_name: str) -> tuple[dict, str]:
    """The configuration giving the end effector, and where it was read."""
    if os.environ.get("GRASPING_PIPELINE_PATH"):
        from main_robot_interface.utils import load_pipeline_config, pipeline_config_path
        os.environ["SETUP_NAME"] = setup_name  # this launch process only
        return load_pipeline_config(), pipeline_config_path()

    root = os.environ.get("MOTION_PLANNING_PATH")
    if not root:
        raise RuntimeError("MOTION_PLANNING_PATH is not set: run through pixi or source env.sh")
    path = os.path.join(root, "config", setup_name, "pipeline.yaml")
    if not os.path.isfile(path):
        path = os.path.join(root, "config", "Default", "pipeline.yaml")
    with open(path, "r") as f:
        config = yaml.safe_load(f) or {}

    # The end effector's details, as in grasping_pipeline (main_robot_interface.utils.load_pipeline_config)
    end_effectors_path = os.path.join(root, "config", "end_effectors.yaml")
    with open(end_effectors_path, "r") as f:
        end_effectors = yaml.safe_load(f) or {}
    end_effector_id = config.get("end_effector_id")
    if end_effector_id not in end_effectors:
        raise RuntimeError(f"{path}: end_effector_id '{end_effector_id}' is not in {end_effectors_path} "
                           f"({', '.join(end_effectors)})")
    end_effector = end_effectors[end_effector_id]
    config["finger_joints"] = [name.format(robot_id=config.get("robot_id", "fer"))
                               for name in end_effector["finger_joints"]]
    config["ee_depth"] = end_effector.get("ee_depth", 0.0)
    return config, path


def load_app_config(setup_name: str) -> dict:
    """end_effector_id, finger_joints and ee_depth of the setup."""
    config, path = read_config(setup_name)
    missing = [key for key in APP_CONFIG_KEYS if key not in config]
    if missing:
        raise RuntimeError(f"{path} does not define {', '.join(missing)}")
    return {"end_effector_id": str(config["end_effector_id"]),
            "finger_joints": [str(name) for name in config["finger_joints"]],
            "ee_depth": float(config["ee_depth"])}


def launch_setup(context, *args, **kwargs):
    setup_name = LaunchConfiguration("setup_name").perform(context)
    params_file = LaunchConfiguration("params_file").perform(context)

    parameters = [load_app_config(setup_name)]
    if params_file:
        parameters.append(params_file)

    grasp_planner_node = Node(
        package="grasp_planner",
        executable="srv_grasp_planner",
        name="grasp_planner",
        output="screen",
        parameters=parameters,
    )
    return [grasp_planner_node]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "setup_name",
            default_value=os.environ.get("SETUP_NAME", "Default"),
            description="Setup giving end_effector_id, finger_joints and ee_depth (default: SETUP_NAME)",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value="",
            description="Optional ROS parameters file overriding the grasp planner parameters "
                        "(grasps_metrics.*, preferred_yaw, grasp_thresh, max_grasps, verbose)",
        ),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
