"""Panda wrist clearance and staging positions for airborne and tabletop relays."""

from robotics_model.common.two_robot import AirHandoffPolicy, TwoRobotPolicy
from ..single_arm import Pick, Place


class Handoff(AirHandoffPolicy):
    wait_y = .085
    clear_y = .16


class Relay(TwoRobotPolicy):
    pick, place = Pick, Place
    parking_y = .23


POLICIES = {"air_handoff": Handoff, "dual_arm": Relay, "table": Relay}
