"""Verify airborne handoffs without loading the simulator."""

import numpy as np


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
        placed = np.linalg.norm(cube - goal, axis=1) <= 0.025
        released = ~(left | right) & (np.abs(cube[:, 2] - goal[:, 2]) < 0.002)
        if not (released & placed)[success].all():
            raise ValueError("Successful handoff must end with a released cube on target")
    if not len(shared):
        return " | no shared grasp"
    return (f" | shared grip: {len(shared)} frames, "
            f"mean cube center height={cube[shared, 2].mean() * 100:.1f} cm")
