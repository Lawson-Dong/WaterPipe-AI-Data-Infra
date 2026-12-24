"""UR5 single-arm approach and transfer profile."""

import numpy as np

from configs.robots import ur5 as cfg
from robotics_model.common.policy import PickPolicy, smooth_progress
from robotics_model.common.pick_place import PickPlacePolicy


class Pick(PickPolicy):
    clearance = cfg.PICK_CLEARANCE_M
    align_fraction = cfg.ALIGN_FRACTION


class Place(PickPlacePolicy):
    lift_height = cfg.LIFT_M
    release_after = cfg.RELEASE_AFTER
    opening = cfg.OPENING
    align_fraction = cfg.ALIGN_FRACTION

    def landing(self, t: float, offset: np.ndarray) -> tuple[np.ndarray, float]:
        # The narrow UR5 pads stay loaded until support, then clear in one command.
        u = smooth_progress((t - .66) / .145)
        target = self.above_goal + u * (self.goal - self.above_goal + offset)
        target[2] -= cfg.LANDING_PRESS_M * u
        return target, -1.


POLICIES = {"pick": Pick, "pick_place": Place}
