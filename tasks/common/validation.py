"""Reconstruct a task from recorded physical evidence without any simulator or file I/O."""

from collections.abc import Iterator, Mapping

import numpy as np

from evaluation.dataset.consistency import check_labels
from tasks.task_interface import BaseTask, TaskAssessment, TaskFrame

from . import CLEARANCE_M, HALF_SIZE, OPEN_MARGIN_M


def _frames(task: BaseTask, data: Mapping[str, np.ndarray]) -> Iterator[TaskFrame]:
    count = len(data["cube_pose"])
    arms, k = task.spec.num_arms, task.robot.dof
    grips = data["arm_grasped"] if arms == 2 else data["is_grasped"][:, None]
    qpos = data["qpos"].reshape(count, arms, -1)
    qvel = data["qvel"].reshape(count, arms, -1)
    speeds = np.abs(qvel[:, :, :k]).max(axis=2)
    openings = qpos[:, :, k:].min(axis=(1, 2))
    heights = data["tcp_pose"][:, 2::7].min(axis=1)
    for i in range(count):
        yield TaskFrame(
            data["cube_pose"][i, :3], data["goal_pos"][i], tuple(grips[i]),
            tuple(speeds[i]), openings[i], heights[i], data["on_table"][i],
            data["cube_stationary"][i] if "cube_stationary" in data else None,
            task.stage_tolerance_m,
        )


def _check_native(task: BaseTask, data: Mapping[str, np.ndarray]) -> None:
    # v1 used native Gym rewards and success. Support and object speed were not recorded.
    claimed = data["success"].astype(bool)
    errors = np.linalg.norm(data["cube_pose"][:, :3] - data["goal_pos"], axis=1)
    if (errors[claimed] > task.stage_tolerance_m).any():
        raise ValueError("Native success outside the historical goal radius")
    if task.spec.requires_release and claimed.any():
        fingers = data["qpos"][claimed].reshape(-1, task.spec.num_arms, task.robot.state_dim)
        if (data["is_grasped"][claimed].any()
                or (fingers[:, :, task.robot.dof:] <= task.robot.open_slide - OPEN_MARGIN_M).any()
                or (data["tcp_pose"][claimed, 2::7] <= HALF_SIZE + CLEARANCE_M).any()):
            raise ValueError("Native placement without release and retreat")


def validate_trajectory(task: BaseTask, data: Mapping[str, np.ndarray]) -> TaskAssessment:
    # Even callers of this function directly must never advance a live task.
    check = type(task)(task.robot, task.schema)
    check.tolerance_m = task.tolerance_m
    flags = data["success"]
    if not len(flags):
        raise ValueError("Empty task trajectory")
    if task.schema >= 3 and "cube_stationary" not in data:
        raise ValueError("Missing v3 cube_stationary evidence")
    detail = check.check_history(data)
    success = bool(flags[-1])
    reason = ""
    if task.schema == 1:
        _check_native(check, data)
    else:
        observable = check.schema >= 3 or not check.spec.requires_release
        for i, frame in enumerate(_frames(check, data)):
            expected = check.update(frame, final=i == len(flags) - 1)
            # A v2 placement failure can reflect motion that was never logged.
            check_labels(check.spec.task_id, i, recorded_stage=data["stage"][i],
                         reconstructed_stage=check.stage, recorded_success=flags[i],
                         reconstructed_success=expected,
                         failure_observable=observable)
        if task.schema >= 3:
            success = check.success
            if not success and task.spec.requires_release:
                reason = ", ".join(check.placement_issues(frame))
    if not success and not reason:
        reason = "grasp lost" if not data["is_grasped"][-1] else "hold conditions not met"
    error = np.linalg.norm(data["cube_pose"][-1, :3].astype(np.float64) - data["goal_pos"][-1])
    return TaskAssessment(success, float(error), reason, detail)
