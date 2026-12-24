"""A alone, shared airborne grip, B alone, and a supported landing."""

import numpy as np

from configs.runtime import RANDOMIZE_AIR_SEED
from tasks.common import (HALF_SIZE, HANDOFF_HEIGHT_M, SHARED_FRAMES, STAGE_TOLERANCE_M,
                          TABLE_HEIGHT_TOLERANCE_M)
from tasks.dual_arm import TWO_ROBOT_ID
from tasks.task_interface import BaseTask, TaskFrame, TaskSpec


class AirHandoff(BaseTask):
    spec = TaskSpec("air_handoff", "Transfer in the air and place with arm B", 2, TWO_ROBOT_ID,
                    "two_robot_pickcube", requires_release=True, handoff="air",
                    random_seed=RANDOMIZE_AIR_SEED)

    def _advance(self, frame: TaskFrame) -> bool:
        a, b = frame.held
        high = frame.height > HANDOFF_HEIGHT_M
        if self.stage == 0:
            if a and not b and high:
                self.shared_frames = 0
                self.stage = 1
        elif self.stage == 1:
            self.shared_frames = self.shared_frames + 1 if a and b and high else 0
            if not a or frame.resting:
                self.stage = 0
            elif self.shared_frames >= SHARED_FRAMES:
                self.stage = 2
        elif self.stage == 2:
            if not b or not high:
                self.stage = 0
            elif not a:
                self.stage = 3
        elif self.stage == 3:
            if b and frame.resting and frame.near:
                self.stage = 4
            elif not b or frame.resting:
                self.stage = 0
        return self._placed(frame)

    def check_history(self, states) -> str:
        return check_handoff(states, self.stage_tolerance_m)


def check_handoff(states, radius_m: float = STAGE_TOLERANCE_M):
    """Cross-check a successful transfer from the saved contact and pose history."""
    left, right = states["arm_grasped"][:].T
    cube, goal = states["cube_pose"][:, :3], states["goal_pos"][:]
    if not np.allclose(goal[:, 2], HALF_SIZE):
        raise ValueError("Air handoff requires a tabletop goal")
    high = cube[:, 2] > HALF_SIZE + HANDOFF_HEIGHT_M
    shared = np.flatnonzero(left & right & high)
    success = states["success"][:]
    if success.any():
        runs = np.split(shared, np.flatnonzero(np.diff(shared) != 1) + 1)
        if max(map(len, runs)) < SHARED_FRAMES:
            raise ValueError("No sustained airborne handoff")
        lift = np.flatnonzero(left & ~right & high)
        carry = np.flatnonzero(right & ~left & high)
        if not len(lift) or not len(carry) or not lift[0] < shared[0] <= shared[-1] < carry[-1]:
            raise ValueError("Expected A, then both, then B to hold the cube")
        flight = slice(lift[0], carry[-1] + 1)
        if not high[flight].all() or not (left | right)[flight].all():
            raise ValueError("Interrupted airborne transfer")
        placed = np.linalg.norm(cube - goal, axis=1) <= radius_m
        released = ~(left | right) & (np.abs(cube[:, 2] - goal[:, 2]) < TABLE_HEIGHT_TOLERANCE_M)
        if not (released & placed)[success].all():
            raise ValueError("Successful handoff must end with a released cube on target")
    if not len(shared):
        return " | no shared grasp"
    return (f" | shared grip: {len(shared)} frames, "
            f"mean cube center height={cube[shared, 2].mean() * 100:.1f} cm")
