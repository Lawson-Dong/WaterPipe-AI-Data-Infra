"""Verify physical transfers without loading the simulator."""

import numpy as np

from simulation_backend.types import STAGE_TOLERANCE_M


def check_handoff(h5):
    """Cross-check a successful transfer from the saved contact and pose history."""
    left, right = h5["arm_grasped"][:].T
    cube, goal = h5["cube_pose"][:, :3], h5["goal_pos"][:]
    if not np.allclose(goal[:, 2], 0.02):
        raise ValueError("Air handoff requires a tabletop goal")
    high = cube[:, 2] > 0.10
    shared = np.flatnonzero(left & right & high)
    success = h5["success"][:]
    if success.any():
        if len(shared) < 2 or not np.any(np.diff(shared) == 1):
            raise ValueError("No sustained airborne handoff")
        lift = np.flatnonzero(left & ~right & high)
        carry = np.flatnonzero(right & ~left & high)
        if not len(lift) or not len(carry) or not lift[0] < shared[0] < shared[-1] < carry[-1]:
            raise ValueError("Expected A, then both, then B to hold the cube")
        flight = slice(lift[0], carry[-1] + 1)
        if not high[flight].all() or not (left | right)[flight].all():
            raise ValueError("Interrupted airborne transfer")
        placed = np.linalg.norm(cube - goal, axis=1) <= STAGE_TOLERANCE_M
        released = ~(left | right) & (np.abs(cube[:, 2] - goal[:, 2]) < 0.002)
        if not (released & placed)[success].all():
            raise ValueError("Successful handoff must end with a released cube on target")
    if not len(shared):
        return " | no shared grasp"
    return (f" | shared grip: {len(shared)} frames, "
            f"mean cube center height={cube[shared, 2].mean() * 100:.1f} cm")


def check_table_relay(h5) -> None:
    """Require supported release at the center, a second lift and a supported landing."""
    success = h5["success"][:]
    if not success.any():
        return
    left, right = h5["arm_grasped"][:].T
    cube = h5["cube_pose"][:, :3]
    high = cube[:, 2] >= 0.08 - 1e-6
    near = np.linalg.norm(cube - h5["goal_pos"][:], axis=1) <= STAGE_TOLERANCE_M
    supported = h5["on_table"][:] & (np.abs(cube[:, 2] - .02) < .002)
    released = supported & ~left & ~right
    if not (near & released)[success].all():
        raise ValueError("Expected supported, released cube on target")
    start = 0
    end = int(np.flatnonzero(success)[0])
    for condition in (left & high, released & (np.abs(cube[:, 1]) < .04),
                      right & high, right & supported & near):
        frames = np.flatnonzero(condition[start:end])
        if not len(frames):
            raise ValueError("Missing tabletop relay contact or lift")
        start += int(frames[0]) + 1
