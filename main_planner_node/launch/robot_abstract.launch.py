import os

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


from main_robot_interface.utils import get_moveit_config, load_pipeline_config
from motion_planner.utils import get_motion_planner_config

def launch_setup(context, *args, **kwargs):
    
    # Get robot and end-effector IDs
    robot_id = LaunchConfiguration("robot_id").perform(context)
    camera_id = LaunchConfiguration("camera_id").perform(context)
    end_effector_id = LaunchConfiguration("end_effector_id").perform(context)
    base_frame = LaunchConfiguration("base_frame").perform(context)
    default_planner = LaunchConfiguration("default_planner").perform(context)
    use_fake_hardware = LaunchConfiguration("use_fake_hardware").perform(context)
    use_crisp = LaunchConfiguration("use_crisp").perform(context).lower() == "true"
    debug = LaunchConfiguration("debug").perform(context).lower() == "true"
    
    moveit_config = get_moveit_config(robot_id, 
                                      camera_id, 
                                      end_effector_id, 
                                      base_frame, 
                                      default_planner, 
                                      use_fake_hardware)
    
    motion_planner_config = get_motion_planner_config()
    # Collision check: direction of the end effector toward the object (config/end_effectors.yaml), +z if not given
    pipeline_config = load_pipeline_config()
    approach_axis = [0.0, 0.0, 1.0]
    if pipeline_config.get("end_effector_id") == end_effector_id:
        approach_axis = pipeline_config.get("approach_axis", approach_axis)
    # Names of the robot SRDF (robot.srdf.xacro of robot_interface): derived from the launched robot, so they
    # always match move_group instead of being repeated in motion_planner_config.yaml
    motion_planner_config.update({
        "planning_group": f"{robot_id}_arm",
        "hand_planning_group": f"{robot_id}_hand",
        "end_effector_link": end_effector_id,
        "base_frame": base_frame,
    })
    
    main_planner_node = Node(
        package="main_planner_node",
        executable="main_planner_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            motion_planner_config,
            {"use_crisp": use_crisp, "approach_axis": [float(v) for v in approach_axis]},
        ],
        prefix="gdb -ex run --args" if debug else None,
    )

    nodes_to_start = [main_planner_node]

    return nodes_to_start


def generate_launch_description():
    # Defaults from the pipeline configuration (config/<SETUP_NAME>/pipeline.yaml): every module launches with the same robot
    pipeline_config = load_pipeline_config()
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_id",
            default_value=str(pipeline_config["robot_id"]),
            description="ID of the robot to control",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "camera_id",
            default_value=str(pipeline_config["camera_id"]),
            description="ID of the camera to use",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "end_effector_id",
            default_value=str(pipeline_config["end_effector_id"]),
            description="ID of the end effector to control",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "base_frame",
            default_value=str(pipeline_config["base_frame"]),
            description="Base frame of the robot",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "default_planner",
            default_value=str(pipeline_config["default_planner"]),
            description="Default motion planner to use: ompl or pilz_industrial_motion_planner",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="False",
            description="Whether to use fake hardware for the robot",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_crisp",
            default_value="False",
            description="Start the CRISP planner (/motion_planning/crisp/execute): needs the ros2_control controller manager",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "debug",
            default_value="False",
            description="Run the node under gdb",
        )
    )
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])