import yaml
import os

from motion_planner.paths import config_path

def get_motion_planner_config():   
    path = config_path('motion_planner_config.yaml')
    if not os.path.exists(path):
        raise FileNotFoundError(f"Error: Motion planner configuration file not found at {path}")
     
    with open(path, 'r') as file:
        config = yaml.safe_load(file)
        
    return {"planning_group": config["planning_group"],
            "hand_planning_group": config["hand_planning_group"],
            "base_frame": config["base_frame"],
            "end_effector_link": config["end_effector_link"],
            "num_planning_attempts": config["num_planning_attempts"],
            "planning_time": config["planning_time"],
            "xyz_tolerance": config["xyz_tolerance"],
            "rpy_tolerance": config["rpy_tolerance"],
            "velocity_scaling_factor": config["velocity_scaling_factor"],
            "acceleration_scaling_factor": config["acceleration_scaling_factor"],
            }
    