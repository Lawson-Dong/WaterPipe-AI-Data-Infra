"""Recording structure, numeric validity and bounded RGB sample checks."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from typing import TYPE_CHECKING

import numpy as np

from configs import dataset

if TYPE_CHECKING:
    from robotics_model.common.spec import RobotSpec


def check_header(attrs: Mapping, fields: Mapping[str, tuple[int, ...]]) -> None:
    """Check required names before parsing version-specific parameters."""
    schema = attrs.get("schema_version", 1)
    if schema not in (1, 2, dataset.SCHEMA_VERSION):
        raise ValueError(f"Unsupported schema {schema}")
    if (schema < 3 and ("cube_stationary" in fields or "placement_tolerance" in attrs)
            or schema == 1 and "raw_state" in fields):
        raise ValueError("Inconsistent schema_version")
    required = {"env_id", "seed", "obs_dim"}
    if schema >= 2:
        required.update(("backend", "backend_version", "robot_model", "task_name", "control_hz",
                         "simulation_frequency", "control_frequency", "control_mode", "camera_config",
                         "raw_state_format", "reward_mode", "max_episode_steps", "stop_on_success"))
    if schema >= 3:
        required.update(("robot_id", "placement_tolerance", "final_position_error", "joint_names"))
    missing = required.difference(attrs)
    if missing:
        raise ValueError(f"Incomplete episode metadata: {sorted(missing)}")


def check_layout(shapes: Mapping[str, tuple[int, ...]], attrs: Mapping, robot: RobotSpec,
                 arms: int, schema: int, *, joint_names: str) -> dict[str, int]:
    """Check the per-sample dimensions and return lengths for the alignment check."""
    widths = {
        "obs": attrs["obs_dim"], "qpos": robot.state_dim * arms, "qvel": robot.state_dim * arms,
        "tcp_pose": 7 * arms, "cube_pose": 7, "goal_pos": 3, "is_grasped": 0, "success": 0,
        "actions": robot.action_dim * arms, "rewards": 0, "terminated": 0, "truncated": 0,
    }
    if arms == 2:
        widths["arm_grasped"] = arms
    if schema >= 2:
        raw = shapes.get("raw_state")
        if not raw or len(raw) != 2 or raw[1] == 0:
            raise ValueError("Missing native state")
        widths.update(raw_state=raw[1], timestamps=0, stage=0, on_table=0)
        if widths["obs"] != robot.observation_dim(arms):
            raise ValueError("Inconsistent observation width")
    if schema >= 3:
        widths["cube_stationary"] = 0
        expected = dict(robot_id=robot.robot_id, robot_model=robot.model, joint_names=joint_names,
                        arm_dof=robot.dof, action_dim=robot.action_dim*arms,
                        observation_dim=robot.observation_dim(arms), gripper_type=robot.gripper_type)
        for key, value in expected.items():
            if attrs.get(key) != value:
                raise ValueError(f"Invalid v3 metadata: {key}")
    lengths = {}
    for key, width in widths.items():
        shape = shapes.get(key)
        if not shape or shape[1:] != ((width,) if width else ()):
            raise ValueError(f"Invalid dataset: {key}")
        lengths[key] = shape[0]
    if not lengths["actions"]:
        raise ValueError("Empty episode")
    return lengths


def check_numeric(name: str, values: np.ndarray) -> None:
    if values.dtype.kind not in "biuf" or not np.isfinite(values).all():
        raise ValueError(f"Invalid dataset: {name}")


def check_rgb_layout(shape: tuple[int, ...], dtype: np.dtype, frame_shape: tuple[int, int, int]) -> None:
    if not shape or shape[1:] != frame_shape or dtype != np.uint8:
        raise ValueError("Invalid RGB layout")


def check_rgb_samples(first: np.ndarray, later: Iterable[np.ndarray], steps: int) -> None:
    """Stop at the first changed sample. Only the caller selects and reads frames."""
    if first.std() < dataset.RGB_MIN_STD or (
            steps >= dataset.RGB_MOTION_MIN_ACTIONS and all(np.array_equal(first, x) for x in later)):
        raise ValueError("Empty or static RGB output")
