"""Panda wrist clearance and staging positions for airborne and tabletop relays."""

from configs.robots import franka_panda as cfg
from robotics_model.common.two_robot import AirHandoffPolicy, TwoRobotPolicy
from ..single_arm import Pick, Place


class Handoff(AirHandoffPolicy):
    wait_y = cfg.WAIT_Y_M
    clear_y = cfg.CLEAR_Y_M


class Relay(TwoRobotPolicy):
    pick, place = Pick, Place
    parking_y = cfg.PARKING_Y_M


POLICIES = {"air_handoff": Handoff, "dual_arm": Relay, "table": Relay}
