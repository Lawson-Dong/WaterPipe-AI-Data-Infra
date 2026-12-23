"""UR5 wrist clearance and staging positions for airborne and tabletop relays."""

import numpy as np

from robotics_model.common.policy import smooth_progress
from robotics_model.common.two_robot import AirHandoffPolicy, TwoRobotPolicy
from ..single_arm import Pick, Place


class Handoff(AirHandoffPolicy):
    wait_y = .095
    clear_y = .18

    def landing(self, t: float, offset: np.ndarray) -> tuple[np.ndarray, float]:
        # Keep wrist clearance while rolling back to vertical.
        d = self.task.spec.handoff_offset
        target = self.goal + [0., d, d]
        if self.task.get_state().stage == 3 and t >= 158:
            target = self.goal + offset - [0., 0., .00025]
        return self.above + smooth_progress((t - 153)/19)*(target - self.above), -1.

    def opening(self, t: float) -> float:
        return 1.


class Relay(TwoRobotPolicy):
    pick, place = Pick, Place
    parking_y = .19


POLICIES = {"air_handoff": Handoff, "dual_arm": Relay, "table": Relay}
