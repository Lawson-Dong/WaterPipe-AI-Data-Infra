"""UR5 single-arm approach and transfer profile."""

import numpy as np

from robotics_model.common.policy import PickPolicy, smooth_progress
from robotics_model.common.pick_place import PickPlacePolicy


class Pick(PickPolicy):
    clearance = .09
    align_fraction = .19


class Place(PickPlacePolicy):
    lift_height = .11
    release_after = .805
    opening = ()
    align_fraction = .19

    def landing(self, t: float, offset: np.ndarray) -> tuple[np.ndarray, float]:
        # The narrow UR5 pads stay loaded until support, then clear in one command.
        u = smooth_progress((t - .66) / .145)
        target = self.above_goal + u * (self.goal - self.above_goal + offset)
        target[2] -= .00025 * u
        return target, -1.


POLICIES = {"pick": Pick, "pick_place": Place}
