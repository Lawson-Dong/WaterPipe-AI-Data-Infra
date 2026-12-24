"""Arm A sets down at the center. B lifts and places at the final goal."""

import numpy as np

from tasks.common import (HALF_SIZE, LIFT_HEIGHT_M, RELAY_CENTER_M, STAGE_TOLERANCE_M,
                          TABLE_HEIGHT_TOLERANCE_M)
from tasks.dual_arm import TWO_ROBOT_ID, RelayTask
from tasks.task_interface import TaskFrame, TaskSpec


class TabletopRelay(RelayTask):
    spec = TaskSpec("dual_arm", "Tabletop relay and final release by arm B", 2, TWO_ROBOT_ID,
                    "dual_place", requires_release=True, handoff="table", via_env=False)

    def _advance(self, frame: TaskFrame) -> bool:
        self.advance_relay(frame)
        return self._placed(frame)

    def check_history(self, states) -> str:
        check_table_relay(states, self.stage_tolerance_m)
        return ""


def check_table_relay(states, radius_m: float = STAGE_TOLERANCE_M) -> None:
    """Require supported release at the center, a second lift and a supported landing."""
    success = states["success"][:]
    if not success.any():
        return
    left, right = states["arm_grasped"][:].T
    cube = states["cube_pose"][:, :3]
    high = cube[:, 2] >= HALF_SIZE + LIFT_HEIGHT_M - 1e-6
    near = np.linalg.norm(cube - states["goal_pos"][:], axis=1) <= radius_m
    supported = states["on_table"][:] & (np.abs(cube[:, 2] - HALF_SIZE) < TABLE_HEIGHT_TOLERANCE_M)
    released = supported & ~left & ~right
    if not (near & released)[success].all():
        raise ValueError("Expected supported, released cube on target")
    start = 0
    end = int(np.flatnonzero(success)[0])
    for condition in (left & high, released & (np.abs(cube[:, 1]) < RELAY_CENTER_M),
                      right & high, right & supported & near):
        frames = np.flatnonzero(condition[start:end])
        if not len(frames):
            raise ValueError("Missing tabletop relay contact or lift")
        start += int(frames[0]) + 1
