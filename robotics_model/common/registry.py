"""Public robot names and policy registration independent of physics SDKs."""

from importlib import import_module

from robotics_model.franka_panda.robot_config import SPEC as PANDA
from robotics_model.ur5.robot_config import SPEC as UR5

ROBOTS = {spec.robot_id: spec for spec in (PANDA, UR5)}
DEFAULT_ROBOT = PANDA.robot_id


def policy_for(robot_id: str, task: str):
    spec = ROBOTS[robot_id]
    group = "single_arm" if task in ("pick", "pick_place") else "dual_arm"
    module = import_module(f"robotics_model.{spec.robot_id}.control_algorithm.{group}")
    return module.POLICIES[task]
