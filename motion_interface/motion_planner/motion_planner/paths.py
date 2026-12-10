"""Paths used by the motion_planner Python code, from environment variables set in env.sh."""
import os


def _require_env(name: str) -> str:
    """Return the environment variable `name`, or raise if it is missing or empty (see env.sh)."""
    value = os.environ.get(name)
    if not value:
        raise EnvironmentError(f"{name} is not set: run through pixi or source env.sh")
    return value


# ROOT OF THE PACKAGE
ROOT_DIR = _require_env("MOTION_PLANNER_DIR")

# CONFIGURATION: config/<SETUP_NAME>/, or config/Default/ for the files a setup does not define (see config_path)
SETUP_NAME = _require_env("SETUP_NAME")
DEFAULT_CONFIG_DIR = os.path.join(ROOT_DIR, "config", "Default")
CONFIG_DIR = os.path.join(ROOT_DIR, "config", SETUP_NAME)


def config_path(filename: str) -> str:
    """Path of `filename` in config/<SETUP_NAME>/, or in config/Default/ if the setup has no own copy of it."""
    path = os.path.join(CONFIG_DIR, filename)
    return path if os.path.isfile(path) else os.path.join(DEFAULT_CONFIG_DIR, filename)
