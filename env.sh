#!/usr/bin/env bash
# Environment variables for this repository.
# Sourced automatically by pixi on activation (`pixi run ...`, `pixi shell`), see [activation] in pixi.toml.
# You can also source it manually: `source env.sh`.

# Repository root: the folder of this file. Not PIXI_PROJECT_ROOT, which may belong to another active pixi project.
# A MOTION_PLANNING_PATH already in your shell is ignored.
export MOTION_PLANNING_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Configuration setup to load from config/<SETUP_NAME>/ of every package (config/Default/ for the files a setup does
# not define), and the setup config/<SETUP_NAME>/pipeline.yaml + config/end_effectors.yaml of this repo (read by
# grasp_planner.launch.py when this repo is used on its own; in grasping_pipeline, its own files of the same names).
# Needed at build time by motion_planner, so rebuild it after changing it.
# Choose it with SETUP_NAME (e.g. `SETUP_NAME=<name> pixi run ...`).
export SETUP_NAME="${SETUP_NAME:-Default}"

# Package folders: each package reads its config/<SETUP_NAME>/*.yaml from here.
# Always this repository; values already in your shell are ignored.
export MOTION_PLANNER_DIR="$MOTION_PLANNING_PATH/motion_interface/motion_planner"
export PLANNING_SCENE_MANAGER_DIR="$MOTION_PLANNING_PATH/planning_interface/planning_scene_manager"

# Object data folder: models/<name>/ (meshes, <name>_info.yaml, <name>.urdf).
# Defaults to this repo's assets/object_data. To use another one, set OBJ_DATA_DIR before running,
# e.g. `OBJ_DATA_DIR=~/data/object_data pixi run ...`.
export OBJ_DATA_DIR="${OBJ_DATA_DIR:-$MOTION_PLANNING_PATH/assets/object_data}"

# QD grasp archives folder: <end_effector_id>/<name>.jsonl.
# Defaults to this repo's assets/qd_archives. To use another one, set QD_ARCHIVES_DIR before running.
export QD_ARCHIVES_DIR="${QD_ARCHIVES_DIR:-$MOTION_PLANNING_PATH/assets/qd_archives}"

# Robot model folder: <name>/<name>.stl meshes of robot parts (e.g. panda_hand), used for RViz markers.
# Defaults to this repo's assets/robot_model. To use another one, set ROBOT_MODEL_DIR before running.
export ROBOT_MODEL_DIR="${ROBOT_MODEL_DIR:-$MOTION_PLANNING_PATH/assets/robot_model}"

# ROS 2 communication. Override them like the variables above.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

