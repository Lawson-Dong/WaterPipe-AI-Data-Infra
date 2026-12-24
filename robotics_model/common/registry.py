"""Public robot names and policy registration independent of physics SDKs."""

from importlib import import_module

from configs.runtime import DEFAULT_ROBOT
from robotics_model.franka_panda.robot_config import SPEC as PANDA
from robotics_model.ur5.robot_config import SPEC as UR5
from tasks import get_task_spec

ROBOTS = {spec.robot_id: spec for spec in (PANDA, UR5)}


def policy_for(robot_id: str, task: str):
    if robot_id not in ROBOTS:
        raise ValueError(f"Unknown robot {robot_id!r}. Choose from {tuple(ROBOTS)}")
    spec = get_task_spec(task)
    spec.check_robot(ROBOTS[robot_id])
    group = "single_arm" if spec.num_arms == 1 else "dual_arm"
    module = import_module(f"robotics_model.{robot_id}.control_algorithm.{group}")
    if spec.task_id not in module.POLICIES:
        raise ValueError(f"{robot_id} has no {group} policy for task {spec.task_id!r}")
    return module.POLICIES[spec.task_id]
