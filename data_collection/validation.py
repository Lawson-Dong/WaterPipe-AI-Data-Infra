"""Select only physical and task fields for offline validation."""

import numpy as np

from data_collection.metadata import recorded_tolerance
from robotics_model.common.spec import RobotSpec
from tasks import TaskAssessment, create_task, recorded_task

# Compatibility exports for callers that used the individual checks.
from tasks.dual_arm.air_handoff import check_handoff
from tasks.dual_arm.tabletop_relay import check_table_relay

__all__ = ["validate_task", "check_handoff", "check_table_relay"]


def read_task_fields(h5, schema: int, arms: int) -> dict[str, np.ndarray]:
    """Read the evidence once for both field checks and physical reconstruction."""
    keys = ["qpos", "qvel", "tcp_pose", "cube_pose", "goal_pos", "is_grasped", "success"]
    if arms == 2:
        keys.append("arm_grasped")
    if schema >= 2:
        keys.extend(("stage", "on_table"))
    if schema >= 3:
        keys.append("cube_stationary")
    return {key: h5[key][:] for key in keys}


def validate_task(h5, robot: RobotSpec, *, states: dict[str, np.ndarray] | None = None) -> TaskAssessment:
    """Reconstruct a recording with an isolated task and the recorded precision."""
    schema = int(h5.attrs.get("schema_version", 1))
    task = create_task(recorded_task(h5.attrs), robot, schema,
                       placement_tolerance_m=recorded_tolerance(h5.attrs))
    if int(h5.attrs.get("num_arms", 1)) != task.spec.num_arms:
        raise ValueError(f"Arm count does not match task {task.spec.task_id}")
    states = read_task_fields(h5, schema, task.spec.num_arms) if states is None else states.copy()
    # v3 stores native float32 positions in float64 arrays. Recover the native
    # precision for intermediate gates only when the cast is exactly lossless.
    if schema >= 2 and h5["raw_state"].dtype == np.float32:
        for key in ("cube_pose", "goal_pos"):
            native = states[key].astype(np.float32)
            if np.array_equal(native, states[key]):
                states[key] = native
    return task.validate_trajectory(states)
